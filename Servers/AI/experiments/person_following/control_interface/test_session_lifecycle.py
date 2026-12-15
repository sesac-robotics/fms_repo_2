"""Session regressions using fake sources, with no camera or inference."""
from collections import deque
from threading import Condition, Lock
from time import monotonic
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from person_following.session import Session


def fake_session(mode="offline"):
    session = object.__new__(Session)
    session.condition, session.pipeline_lock = Condition(), Lock()
    session.source = {"mode": mode}
    session.cfg = {"stream_max_age_s": .5}
    session.stopped, session.play, session.end = False, True, False
    session.error, session.steps, session.seek = None, 0, None
    session.revision = 0
    session.source_frames = session.source_fps = session.rate = None
    session.jpeg = session.raw_jpeg = session.video = None
    session.awaiting_live_frame = False
    session.timeline, session.event_log = [], deque()
    session.distance_coverage = deque()
    session.stop_since = session.last_ready_deadline = None
    session.fusion_max_camera_age_s, session.fusion_max_scan_age_s = .5, .25
    session.desired_distance_m = 1.
    session.last_capture = monotonic() - 1
    session.data = {
        "frame_index": 0, "target_state": "TRACKING", "identity_state": "TRACKING",
        "locked_track_id": 7, "track_id": 7, "target_visible": True,
        "last_seen": {"timestamp": 0}, "time_since_last_seen_s": 0.,
        "control_input_valid": False, "control_status": "STOP",
    }
    return session


class SessionLifecycleTests(unittest.TestCase):
    def test_target_selection_rejects_expired_live_observations(self):
        session = fake_session("mjpeg_lidar")
        session.play = False
        session.video = SimpleNamespace(video=SimpleNamespace(ended=False, connection_epoch=2))
        session.pipeline = Mock()
        for label, arrival, capture_age_ms, epoch in (
            ("expired receipt", 9., 0., 2),
            ("expired capture", 10., 501., 2),
            ("previous epoch", 10., 0., 1),
        ):
            with self.subTest(label=label), patch("person_following.session.monotonic", return_value=10.):
                session.last_capture = arrival
                session.data.update(camera_capture_ns=1, camera_capture_age_ms=capture_age_ms,
                                    observation_evaluated_at=10., camera_stream_epoch=epoch)
                self.assertTrue(session.snapshot()[0]["telemetry"]["stale"])
                with self.assertRaisesRegex(ValueError, "Preview expired"):
                    session.initialize(0, 0)
        session.pipeline.initialize.assert_not_called()

    def test_target_selection_allows_fresh_live_and_paused_offline_previews(self):
        for mode in ("mjpeg_lidar", "offline"):
            with self.subTest(mode=mode), patch("person_following.session.monotonic", return_value=10.):
                session = fake_session(mode)
                session.play = False
                session.last_capture = 9.9 if mode == "mjpeg_lidar" else 1.
                preview = object()
                session.pipeline = Mock(sample=(preview,))
                session.pipeline.initialize.return_value = {"bbox": [1, 1, 2, 2]}
                session.store = Mock()
                session.initialize(0, 0)
                session.pipeline.initialize.assert_called_once_with(0, 0)
                self.assertEqual(session.seed, {"frame": 0, "bbox": [1, 1, 2, 2]})
                session.store.assert_called_once_with(preview, {"bbox": [1, 1, 2, 2]})

    def test_stale_fused_snapshot_reports_lost_without_resetting_lock(self):
        session = fake_session("mjpeg_lidar")
        session.cfg["spatial"] = {
            "max_data_age_s": .5, "lidar": {"max_sensor_age_s": .25},
            "alignment_deadband_deg": 5., "distance_deadband_m": .1,
        }
        telemetry = session.snapshot()[0]["telemetry"]
        self.assertTrue(telemetry["stale"])
        self.assertEqual(telemetry["target_state"], "LOST")
        self.assertEqual(telemetry["identity_state"], "LOST")
        self.assertFalse(telemetry["target_visible"])
        self.assertIsNone(telemetry["track_id"])
        self.assertEqual(telemetry["locked_track_id"], 7)
        self.assertEqual(telemetry["control_status"], "STOP")
        self.assertEqual(session.data["identity_state"], "TRACKING")

    def test_unexpected_worker_error_invalidates_offline_snapshot(self):
        session = fake_session()
        closed = []
        session.open = lambda: SimpleNamespace(
            read=lambda: object(), close=lambda: closed.append(True)
        )

        def process(_frame):
            raise KeyError("injected failure")

        session.pipeline = SimpleNamespace(process=process)
        session.run()
        self.assertEqual(closed, [True])
        snapshot = session.snapshot()[0]
        self.assertIn("KeyError", snapshot["error"])
        self.assertFalse(snapshot["playing"])
        self.assertTrue(snapshot["eof"])
        self.assertTrue(snapshot["telemetry"]["stale"])
        self.assertFalse(snapshot["telemetry"]["target_visible"])
        with self.assertRaisesRegex(ValueError, "new session"):
            session.command("seek", 0)

    def test_failed_reopen_does_not_close_previous_source_twice(self):
        session = fake_session()
        closed = []

        def read():
            session.seek = 1
            return None

        initial = SimpleNamespace(read=read, close=lambda: closed.append(True))

        def open_source():
            if closed:
                raise ValueError("injected reopen failure")
            return initial

        session.open = open_source
        session.run()
        self.assertEqual(closed, [True])
        self.assertIn("ValueError", session.error)
