import base64
import collections
import os
import tempfile
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import cv2
import numpy as np
import torch
import torchvision
from fastapi import HTTPException
from httpx import ASGITransport, AsyncClient
from starlette.requests import Request

from app.backend import BackendError
from app.main import InspectRequest, RegisterRequest, TrackRequest, app, follow_register, follow_track, inspect
from app.strawberry.strawberry_pipeline import _Classifier, _Session, crop_box


class FakePipeline:
    def __init__(self):
        self.calls = []
        self.detections = []
        self.counts = {"fruits": 1, "unripe": 0, "ripe": 1, "fruits_sick": 0, "frames": 1}

    def inspect(self, frame, **kwargs):
        self.calls.append((frame.shape, kwargs))
        return {"detections": self.detections, "counts": self.counts}


class ApiTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.pipeline = FakePipeline()
        app.state.pipeline = self.pipeline
        app.state.inference_lock = threading.Lock()
        self.request = Request({"type": "http", "app": app})

    def tearDown(self):
        app.state.pipeline = None

    def test_inspect_returns_counts_even_without_detections(self):
        _, encoded = cv2.imencode(".jpg", np.zeros((8, 8, 3), dtype=np.uint8))
        data = {"robot_id": 4, "task_id": 1031, "camera": "side", "location_id": "P_07",
                "image": base64.b64encode(encoded.tobytes()).decode()}
        result = inspect(InspectRequest(**data), self.request)
        self.assertEqual(result.model_dump(exclude_unset=True), {
            "detections": [],
            "counts": {"fruits": 1, "unripe": 0, "half_ripe": None, "ripe": 1},
        })
        self.assertEqual(self.pipeline.calls[0][0], (8, 8, 3))
        self.assertEqual(self.pipeline.calls[0][1], {"robot_id": 4, "task_id": 1031, "camera": "side"})

    def test_inspect_returns_3stage_ripeness_and_undetermined_counts(self):
        self.pipeline.counts = {
            "fruits": 5, "ripe": 2, "half_ripe": 1, "unripe": 1, "undetermined": 1,
            "yolo_ripe": 3, "yolo_unripe": 2, "fruits_sick": 0, "frames": 4,
        }
        _, encoded = cv2.imencode(".jpg", np.zeros((8, 8, 3), dtype=np.uint8))
        result = inspect(
            InspectRequest(robot_id=2, task_id="p1", camera="side", image=base64.b64encode(encoded).decode()),
            self.request,
        )
        self.assertEqual(result.model_dump(exclude_unset=True)["counts"], {
            "fruits": 5, "unripe": 1, "half_ripe": 1, "ripe": 2,
            "undetermined": 1, "yolo_ripe": 3, "yolo_unripe": 2,
        })

    def test_inspect_returns_disease_and_fruit_location_without_score(self):
        self.pipeline.detections = [
            {"target": "crop", "kind": "disease", "disease": "흰가루병", "on_fruit": False,
             "score": 0.91, "box": [0, 0, 4, 4]},
            {"target": "facility", "kind": "door_open", "track": "L1"},
        ]
        _, encoded = cv2.imencode(".jpg", np.zeros((8, 8, 3), dtype=np.uint8))
        request = InspectRequest(
            robot_id=4, task_id=1031, camera="side", image=base64.b64encode(encoded.tobytes()).decode(),
        )
        result = inspect(request, self.request)
        self.assertEqual(result.model_dump(exclude_unset=True)["detections"], [
            {"target": "crop", "kind": "disease", "disease": "흰가루병", "on_fruit": False},
            {"target": "facility", "kind": "door_open"},
        ])

    def test_invalid_image_is_rejected(self):
        with self.assertRaises(HTTPException) as caught:
            inspect(InspectRequest(robot_id=1, task_id=3, camera="front", image="not-jpeg"), self.request)
        self.assertEqual(caught.exception.status_code, 400)

    def test_busy_model_returns_429(self):
        _, encoded = cv2.imencode(".jpg", np.zeros((8, 8, 3), dtype=np.uint8))
        app.state.inference_lock.acquire()
        try:
            with self.assertRaises(HTTPException) as caught:
                inspect(
                    InspectRequest(robot_id=1, task_id=3, camera="front", image=base64.b64encode(encoded).decode()),
                    self.request,
                )
        finally:
            app.state.inference_lock.release()
        self.assertEqual(caught.exception.status_code, 429)

    async def test_health_stays_available(self):
        async with AsyncClient(transport=ASGITransport(app=app), base_url="http://test") as client:
            response = await client.get("/health")
        self.assertEqual(response.status_code, 200)
        self.assertTrue(response.json()["strawberry_ready"])

    @patch.dict(os.environ, {"FOLLOW_AI_URL": "http://127.0.0.1:9000"})
    @patch("app.main.call_backend", return_value={"found": False, "theta_deg": 0, "distance_m": 0})
    async def test_follow_track_routes_to_follow_backend(self, backend):
        request = {"robot_id": 1, "person_id": "p3", "image": "abc"}
        await follow_track(TrackRequest(**request))
        self.assertEqual(backend.call_args.args[:3], ("http://127.0.0.1:9000", "/follow/track", request))

    async def test_unconfigured_follow_is_unavailable(self):
        with patch.dict(os.environ, {}, clear=True):
            with self.assertRaises(HTTPException) as caught:
                await follow_register(RegisterRequest(robot_id=1, task_id=3, image="abc"))
        self.assertEqual(caught.exception.status_code, 503)

    @patch("app.main.call_backend", side_effect=BackendError(429, "Model service is busy"))
    async def test_follow_backend_busy_is_preserved(self, _backend):
        with patch.dict(os.environ, {"FOLLOW_AI_URL": "http://127.0.0.1:9000"}):
            with self.assertRaises(HTTPException) as caught:
                await follow_track(TrackRequest(robot_id=1, person_id="p3", image="abc"))
        self.assertEqual(caught.exception.status_code, 429)

    async def test_post_inspect_via_async_client_with_multiline_base64(self):
        _, encoded = cv2.imencode(".jpg", np.zeros((8, 8, 3), dtype=np.uint8))
        b64 = base64.b64encode(encoded.tobytes()).decode()
        multiline = f"data:image/jpeg;base64,\n{b64[:12]} \n {b64[12:]}\n"
        async with AsyncClient(transport=ASGITransport(app=app), base_url="http://test") as client:
            response = await client.post(
                "/inspect",
                json={"robot_id": 2, "task_id": "t1", "camera": "side", "image": multiline},
            )
        self.assertEqual(response.status_code, 200)
        self.assertEqual(response.json(), {
            "detections": [],
            "counts": {"fruits": 1, "unripe": 0, "half_ripe": None, "ripe": 1},
        })

    def test_alarm_clamps_out_of_bounds_box_and_crop_box_guards_tiny_box(self):
        frame = np.zeros((100, 120, 3), dtype=np.uint8)
        tiny = crop_box(frame, [10.0, 10.0, 10.0, 10.0])
        self.assertGreaterEqual(tiny.shape[0], 1)
        self.assertGreaterEqual(tiny.shape[1], 1)

        p = SimpleNamespace(track_window=4, track_confirm=2, track_promote=4, track_min_frames=2, vel_hold_max=10, vel_decay=1.0)
        s = _Session("t1", p, 0.4)
        t_out = {"hist": collections.deque(maxlen=4), "alarm": None}
        s._alarm(t_out, "L1", "흰가루병", "test", frame, [200, 200, 260, 260])
        self.assertIsNone(t_out["alarm"]["thumb"])
        t_part = {"hist": collections.deque(maxlen=4), "alarm": None}
        s._alarm(t_part, "L2", "흰가루병", "test", frame, [-10, -10, 20, 20])
        self.assertIsNotNone(t_part["alarm"]["thumb"])

    def test_classifier_builds_effv2s_and_mbv3s_without_external_scripts(self):
        with tempfile.TemporaryDirectory() as d:
            for arch, model, attr in (
                ("effv2s", torchvision.models.efficientnet_v2_s(weights=None), ("classifier", 1)),
                ("mbv3s", torchvision.models.mobilenet_v3_small(weights=None), ("classifier", 3)),
            ):
                head = getattr(model, attr[0])
                head[attr[1]] = torch.nn.Linear(head[attr[1]].in_features, 3)
                path = os.path.join(d, f"{arch}.pt")
                torch.save({"arch": arch, "classes": ["정상", "잿빛곰팡이병", "흰가루병"], "model_state_dict": model.state_dict()}, path)
                clf = _Classifier(path, "cpu")
                out = clf.logits(np.zeros((1, 3, 64, 64), dtype=np.float32))
                self.assertEqual(out.shape, (1, 3))


if __name__ == "__main__":
    unittest.main()
