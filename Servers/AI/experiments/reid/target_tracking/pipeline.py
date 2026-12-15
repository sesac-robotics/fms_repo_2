"""Replay fixed detections through real Deep OC-SORT and a causal target lock."""
from collections import deque
from time import perf_counter
from types import SimpleNamespace

import numpy as np
import ultralytics
from ultralytics.engine.results import Boxes
from ultralytics.trackers.deep_oc_sort import DeepOCSORT

from io_data import settings, tracker_settings, valid_detections


class ExternalDeepOCSORT(DeepOCSORT):
    """Feed a masked frame-local array to the installed appearance-fusion code."""
    def __init__(self, appearance):
        if ultralytics.__version__ != settings()["ultralytics"]:
            raise RuntimeError(f"Unverified tracker API: {ultralytics.__version__}")
        args = tracker_settings()
        super().__init__(SimpleNamespace(**args))
        self.args.with_reid = appearance
        self.args.model = "experiment-external" if appearance else None
        if appearance:
            self.encoder = lambda features, boxes: [
                None if not np.isfinite(row).all() else row for row in features]

    def _input_for(self, img, feats, mask):
        return feats[mask] if self.encoder is not None and feats is not None else None

    def frame(self, detections, image, features):
        array = np.asarray([(*d["bbox"], d["confidence"], 0) for d in detections], dtype=np.float32).reshape(-1, 6)
        if features is not None and len(features) != len(array):
            raise ValueError("Embedding and detection rows are not aligned")
        results = np.asarray(self.update(Boxes(array, orig_shape=image.shape[:2]), img=image, feats=features)).reshape(-1, 8)
        tracks = [dict(track_id=int(row[4]), detection_index=detections[int(row[-1])]["index"],
                       bbox=[float(x) for x in row[:4]]) for row in results]
        private_ids = {detections[int(t.idx)]["index"]: int(t.track_id)
                       for t in self.tracked_stracks if t.frame_id == self.frame_id}
        return tracks, private_ids


class Encoder:
    def __init__(self, name, device):
        import torch
        from models.adapters import load_model

        self.torch = torch
        self.device = torch.device(device)
        self.name = name
        torch.backends.cuda.matmul.allow_tf32 = False
        torch.backends.cudnn.allow_tf32 = False
        self.model, _ = load_model(name, self.device)
        from models.adapters import MODELS
        self.dimension = MODELS[name]["embedding_dim"]

    def sync(self):
        if self.device.type == "cuda":
            self.torch.cuda.synchronize(self.device)

    def __call__(self, image, detections):
        from PIL import Image
        from models.adapters import preprocess

        if not detections:
            return np.empty((0, self.dimension), dtype=np.float32), 0., 0.
        before = perf_counter()
        crops = [Image.fromarray(image[y1:y2, x1:x2, ::-1]) for x1,y1,x2,y2 in (d["bbox"] for d in detections)]
        batches = [preprocess(crops[i:i+32], self.name).to(self.device) for i in range(0, len(crops), 32)]
        self.sync()
        start = perf_counter()
        with self.torch.inference_mode():
            features = [self.model(batch) for batch in batches]
        self.sync()
        inference_ms = (perf_counter()-start)*1000
        result = self.torch.cat(features).cpu().numpy()
        if not np.isfinite(result).all() or not np.allclose(np.linalg.norm(result, axis=1), 1, atol=1e-4):
            raise ValueError("External embeddings must be finite unit vectors")
        return result, inference_ms, (start-before)*1000


class Target:
    def __init__(self, initial, policy, appearance):
        self.initial, self.policy, self.appearance = initial, policy, appearance
        self.state = "UNINITIALIZED"
        # lock_id is the tracker ID currently associated with the target and changes when Re-ID
        # recovery confirms the person under a new tracker ID. target_id is the logical target:
        # the tracker ID at the time of the lock, fixed until the lock is reset (PF-14).
        self.lock_id = None
        self.target_id = None
        self.anchor = None
        self.adaptive = deque(maxlen=policy["adaptive_size"])
        self.candidate_id, self.confirmations = None, 0
        self.recovered_at = -1

    def step(self, frame, detections, tracks, private_ids, vectors):
        before = self.state
        selected, candidate, event, similarity, margin = None, None, "", None, None
        by_det = {d["index"]: d for d in detections}
        by_track = {t["track_id"]: t for t in tracks}
        by_vector = {d["index"]: v for d, v in zip(detections, vectors)} if vectors is not None else {}
        if self.initial is None or frame < self.initial[0]:
            return self.result(before, selected, candidate, event, similarity, margin)
        if before == "UNINITIALIZED":
            if frame != self.initial[0]:
                return self.result(before, selected, candidate, event, similarity, margin)
            index = self.initial[1]
            if index not in by_det or (self.appearance and index not in by_vector):
                raise ValueError("The confirmed initialization crop is invalid")
            track_id = private_ids.get(index)
            if track_id is None:
                self.initial = None
                return self.result(before, selected, candidate, event, similarity, margin)
            self.lock_id = self.target_id = track_id
            self.anchor = by_vector.get(index)
            self.state = "TRACKING"
            selected = dict(track_id=self.lock_id, detection_index=index, bbox=by_det[index]["bbox"])
            return self.result(before, selected, candidate, "initialized", similarity, margin)

        current = by_track.get(self.lock_id)
        scores = {}
        if self.appearance:
            for d in detections:
                index = d["index"]
                if index not in by_vector:
                    continue
                vector = by_vector[index]
                anchor_score = float(np.dot(self.anchor, vector))
                score = max([anchor_score] + [float(np.dot(saved, vector)) for saved in self.adaptive])
                scores[index] = (float(np.clip(score, -1, 1)), anchor_score)
        def gap(index):
            return scores[index][0] - max((score[0] for other, score in scores.items() if other != index), default=-1.)

        if before == "TRACKING":
            if current and vectors is None:
                selected = current
            elif current:
                index = current["detection_index"]
                similarity, anchor_score = scores[index]
                margin = gap(index)
                if similarity >= self.policy["retention_threshold"] and anchor_score >= self.policy["anchor_floor"]:
                    selected = current
                    if (similarity >= self.policy["update_threshold"] and anchor_score >= self.policy["update_threshold"]
                            and margin >= self.policy["similarity_margin"] and frame % self.policy["update_interval"] == 0
                            and frame-self.recovered_at >= self.policy["confirmation_frames"]
                            and by_det[index]["confidence"] >= self.policy["update_confidence"]):
                        self.adaptive.append(by_vector[index].copy())
            if selected is None:
                self.state, event = "LOST", "lost"
            return self.result(before, selected, candidate, event, similarity, margin)

        if self.appearance and vectors is None and self.policy["inference_interval"] > 1:
            if self.candidate_id not in by_track:
                self.candidate_id, self.confirmations, self.state = None, 0, "LOST"
            return self.result(before, selected, candidate, event, similarity, margin)
        if not self.appearance:
            candidate = current
        elif scores:
            best = max(scores, key=lambda index: (scores[index][0], -index))
            similarity, anchor_score = scores[best]
            margin = gap(best)
            if (similarity >= self.policy["recovery_threshold"] and anchor_score >= self.policy["anchor_floor"]
                    and margin >= self.policy["similarity_margin"]):
                candidate = next((t for t in tracks if t["detection_index"] == best), None)
        if candidate is None:
            self.candidate_id, self.confirmations, self.state = None, 0, "LOST"
        else:
            track_id = candidate["track_id"]
            if self.candidate_id != track_id:
                self.candidate_id, self.confirmations, event = track_id, 0, "recovery_attempt"
            self.confirmations += 1
            self.state = "RECOVERY_CANDIDATE"
            if self.confirmations >= self.policy["confirmation_frames"]:
                self.state, event, selected = "TRACKING", "recovered", candidate
                self.lock_id, self.recovered_at = track_id, frame
                self.candidate_id, self.confirmations = None, 0
        return self.result(before, selected, candidate, event, similarity, margin)

    def result(self, before, selected, candidate, event, similarity, margin):
        return dict(state=self.state, event=event, transition=before != self.state,
                    target=selected, candidate=candidate, similarity=similarity, margin=margin,
                    adaptive_size=len(self.adaptive))
