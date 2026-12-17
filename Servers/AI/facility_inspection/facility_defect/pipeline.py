"""Detector-independent, per-stream tracking. No strawberry project imports."""
from dataclasses import replace
from math import isfinite
from types import SimpleNamespace
from uuid import uuid4
import time
import numpy as np

TRACKERS = ("none", "botsort", "bytetrack")

class DefectPipeline:
    def __init__(self, detector, tracker="botsort", *, hold_seconds=None):
        if tracker not in TRACKERS:
            raise ValueError(f"Unsupported tracker: {tracker}")
        self.detector = detector
        self.kind = tracker
        if hold_seconds is not None and (tracker != "botsort" or not isfinite(hold_seconds) or hold_seconds <= 0):
            raise ValueError("A positive finite hold time requires BoT-SORT")
        self.hold_seconds = hold_seconds
        self.reset()

    def reset(self):
        self.session_id = uuid4().hex
        self.backends = {}
        self.last_index = -1
        self.last_timestamp = -1.0

    def _backend(self):
        from ultralytics.trackers.byte_tracker import BYTETracker
        from ultralytics.trackers.bot_sort import BOTSORT
        args = SimpleNamespace(tracker_type=self.kind, track_high_thresh=.10,
            track_low_thresh=.05, new_track_thresh=.10, track_buffer=8,
            match_thresh=.80, fuse_score=True, gmc_method="sparseOptFlow",
            with_reid=False, proximity_thresh=.50, appearance_thresh=.80, model="auto")
        if self.hold_seconds is not None:
            from .timed_tracker import TimedBoTSORT
            return TimedBoTSORT(args, self.hold_seconds)
        # Buffer is 8 processed updates, independent of source FPS. No ReID model.
        return {"botsort": BOTSORT, "bytetrack": BYTETracker}[self.kind](args)

    def process(self, frame, index, timestamp_s=None):
        if index <= self.last_index:
            raise ValueError("Frame index must increase; reset for a new stream")
        if self.hold_seconds is not None:
            if timestamp_s is None or not isfinite(timestamp_s) or timestamp_s < max(0.0, self.last_timestamp):
                raise ValueError("Timed tracking requires finite, nondecreasing source timestamps")
            self.last_timestamp = timestamp_s
        self.last_index = index
        start = time.perf_counter()
        detections = self.detector.predict(frame)
        self.inference_ms = (time.perf_counter()-start)*1000
        start = time.perf_counter()
        if self.kind != "none":
            from ultralytics.engine.results import Boxes
            # Separate associations prevent a crack becoming mold under the same ID.
            groups = set(self.backends) | {d.defect_type for d in detections}
            for label in sorted(groups):
                if label not in self.backends:
                    self.backends[label] = self._backend()
                indices = [i for i,d in enumerate(detections) if d.defect_type == label]
                rows = np.array([(*detections[i].bbox_xyxy, detections[i].confidence, 0)
                                 for i in indices], dtype=np.float32).reshape(-1,6)
                backend = self.backends[label]
                boxes = Boxes(rows, frame.shape[:2])
                if self.hold_seconds is None:
                    tracks = backend.update(boxes, frame)
                else:
                    tracks = backend.update_at(boxes, frame, timestamp_s)
                for row in tracks:
                    local = int(row[7])
                    if not 0 <= local < len(indices):
                        raise RuntimeError("Tracker returned a row without a current detection")
                    i = indices[local]
                    # Keep the detector's original box/confidence, attach association only.
                    detections[i] = replace(detections[i], track_id=f"{label}:{int(row[4])}")
        self.tracking_ms = (time.perf_counter()-start)*1000
        return detections

    def metadata(self):
        return dict(tracker=self.kind, session_id=self.session_id,
                    association="per_defect_type", track_buffer_updates=8 if self.hold_seconds is None else None,
                    track_hold_seconds=self.hold_seconds,
                    track_high_thresh=.10, track_low_thresh=.05, new_track_thresh=.10,
                    match_thresh=.80, fuse_score=True,
                    gmc_method="sparseOptFlow" if self.kind == "botsort" else None,
                    with_reid=False, id_scope="session_id + track_id")
