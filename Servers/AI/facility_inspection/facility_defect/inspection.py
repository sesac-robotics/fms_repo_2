"""Independent building-defect inspection with a caller-supplied frame stream."""
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import time
from uuid import uuid4

import cv2
import numpy as np

from .backends import create_detector
from .contracts import Detection
from .media import annotate
from .pipeline import DefectPipeline
from .runner import ROOT, models


@dataclass(frozen=True)
class InspectionSettings:
    fps: float = 4.0
    confidence: float | None = None
    min_observations: int = 2
    imgsz: int = 640
    device: str = "cpu"
    track_hold_seconds: float | None = None
    min_observation_seconds: float = 0.0
    warmup_frames: int = 0

    def __post_init__(self):
        if not math.isfinite(self.fps) or self.fps < 0:
            raise ValueError("FPS must be finite and nonnegative")
        if self.confidence is not None and not 0 <= self.confidence <= 1:
            raise ValueError("Confidence must be between 0 and 1")
        if self.min_observations < 1 or self.imgsz < 1:
            raise ValueError("Minimum observations and image size must be positive")
        if self.track_hold_seconds is not None and (
                not math.isfinite(self.track_hold_seconds) or self.track_hold_seconds <= 0):
            raise ValueError("Track hold time must be finite and positive")
        if not math.isfinite(self.min_observation_seconds) or self.min_observation_seconds < 0:
            raise ValueError("Minimum observation duration must be finite and nonnegative")
        if self.warmup_frames < 0:
            raise ValueError("Warm-up frames must be nonnegative")


@dataclass(frozen=True)
class Observation:
    frame_index: int
    timestamp_s: float
    detection: Detection
    quality: float


@dataclass
class Track:
    first: Observation
    last: Observation
    observations: int = 0
    last_update: int = 0
    defect_id: str | None = None
    best: Observation | None = None
    best_frame: np.ndarray | None = None
    photos: dict | None = None


def _utc_now():
    return datetime.now(timezone.utc).isoformat()


def _atomic_write(path, data):
    temp = path.with_name(path.name + ".tmp")
    with temp.open("wb") as stream:
        stream.write(data)
        stream.flush()
        os.fsync(stream.fileno())
    temp.replace(path)
    directory = os.open(path.parent, os.O_RDONLY)
    try:
        os.fsync(directory)
    finally:
        os.close(directory)


def _quality(frame, detection):
    height, width = frame.shape[:2]
    left, top, right, bottom = map(round, detection.bbox_xyxy)
    x1, x2 = sorted((max(0, min(width, left)), max(0, min(width, right))))
    y1, y2 = sorted((max(0, min(height, top)), max(0, min(height, bottom))))
    if x1 == x2 or y1 == y2:
        return -1.0
    roi = cv2.cvtColor(frame[y1:y2, x1:x2], cv2.COLOR_BGR2GRAY)
    scale = 320 / max(roi.shape)
    if scale < 1:
        roi = cv2.resize(roi, tuple(max(1, round(size * scale)) for size in roi.shape[::-1]),
                         interpolation=cv2.INTER_AREA)
    sharpness = min(1.0, cv2.Laplacian(roi, cv2.CV_64F).var() / 300)
    relative_area = (x2 - x1) * (y2 - y1) / (width * height)
    area = min(1.0, math.sqrt(relative_area / 0.06))
    clipped = min(x1, y1, width - x2, height - y2) <= 2
    return float(0.55 * detection.confidence + 0.25 * area + 0.20 * sharpness - 0.20 * clipped)


class InspectionSession:
    """Process ordered BGR frames. The caller owns capture, pacing and lifecycle."""

    def __init__(self, output_root, settings=None, *, source="external",
                 timestamp_basis="caller_elapsed_seconds", detector=None, warmup_frame=None):
        self.settings = settings if settings is not None else InspectionSettings()
        if self.settings.warmup_frames and warmup_frame is None:
            raise ValueError("A source frame is required for detector warm-up")
        config = models()["building"]
        confidence = self.settings.confidence
        if confidence is None:
            confidence = config["confidence"]
        self.detector = detector if detector is not None else create_detector(
            config, ROOT, confidence, self.settings.device, self.settings.imgsz)
        warmup_ms = None
        if self.settings.warmup_frames:
            start = time.perf_counter()
            for _ in range(self.settings.warmup_frames):
                self.detector.predict(warmup_frame)
            warmup_ms = round(1000 * (time.perf_counter() - start), 3)
        self.pipeline = DefectPipeline(self.detector, "botsort", hold_seconds=self.settings.track_hold_seconds)
        self.session_id = uuid4().hex
        self.path = Path(output_root).resolve() / self.session_id
        self.path.mkdir(parents=True)
        (self.path / "evidence").mkdir()
        self.results_path = self.path / "results.json"
        self.info = dict(session_id=self.session_id, started_at=_utc_now(), ended_at=None,
                         schema_version="1.0", status="running", source=source,
                         timestamp_basis=timestamp_basis, bbox_format="xyxy",
                         bbox_coordinate_space="original_pixels", model="building",
                         model_revision=config["revision"], model_sha256=config["sha256"],
                         model_classes=self.detector.names, tracker=self.pipeline.metadata(),
                         settings={**asdict(self.settings), "confidence": confidence}, warmup_ms=warmup_ms)
        self._tracks = {}
        self._results = {}
        self._frames = 0
        self._detection_count = 0
        self._inference_ms = 0.0
        self._max_inference_ms = 0.0
        self._started = time.monotonic()
        self._last_write = self._started
        self._last_timestamp = -1.0
        self._publish()

    def snapshot(self):
        """Read the latest committed results, including during inspection."""
        return json.loads(self.results_path.read_text(encoding="utf-8"))

    def _publish(self):
        elapsed = time.monotonic() - self._started
        metrics = dict(frames_processed=self._frames, detections_total=self._detection_count,
                       defects_saved=len(self._results), elapsed_s=round(elapsed, 3),
                       processing_fps=round(self._frames / elapsed, 3) if elapsed else 0.0,
                       mean_inference_ms=round(self._inference_ms / self._frames, 3)
                       if self._frames else None,
                       max_inference_ms=round(self._max_inference_ms, 3) if self._frames else None)
        result = dict(self.info, metrics=metrics, defects=list(self._results.values()))
        data = (json.dumps(result, ensure_ascii=False, allow_nan=False, indent=2) + "\n").encode()
        _atomic_write(self.results_path, data)
        self._last_write = time.monotonic()

    def _record(self, track, observation, frame):
        if track.best is None or observation.quality > track.best.quality + 0.02:
            track.best = observation
            # Keep the best unconfirmed frame in memory; an active frame can be reused immediately.
            track.best_frame = frame.copy() if track.defect_id is None else frame
        if (track.observations < self.settings.min_observations
                or track.last.timestamp_s - track.first.timestamp_s + 1e-9 < self.settings.min_observation_seconds):
            return None
        newly_confirmed = track.defect_id is None
        defect_id = uuid4().hex if newly_confirmed else track.defect_id
        best = track.best
        if track.best_frame is not None:
            stem = f"evidence/{defect_id}_{best.frame_index}"
            photos = dict(original=f"{stem}_original.jpg", annotated=f"{stem}_annotated.jpg")
            overlay = annotate(track.best_frame, [best.detection], "building", best.frame_index)
            for name, image in (("original", track.best_frame), ("annotated", overlay)):
                ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 92])
                if not ok:
                    raise RuntimeError(f"Cannot encode {name} evidence image")
                _atomic_write(self.path / photos[name], encoded.tobytes())
            # Prior versions stay valid for readers of an earlier JSON snapshot.
            track.photos = photos
            track.best_frame = None
        track.defect_id = defect_id
        result = dict(
            session_id=self.session_id, defect_id=track.defect_id,
            track_id=best.detection.track_id, class_id=best.detection.class_id,
            defect_class=best.detection.defect_type, confidence=best.detection.confidence,
            first_observed_s=track.first.timestamp_s, last_observed_s=track.last.timestamp_s,
            observation_count=track.observations, representative_photos=track.photos,
            bbox_xyxy=best.detection.bbox_xyxy, frame_index=best.frame_index,
            timestamp_s=best.timestamp_s, quality_score=round(best.quality, 4))
        self._results[track.defect_id] = result
        return result if newly_confirmed else None

    def process_frame(self, frame, frame_index, timestamp_s):
        """Return (detections, newly confirmed records) after publishing evidence."""
        if self.info["status"] != "running":
            raise RuntimeError("Inspection is closed")
        if frame_index < 0 or not math.isfinite(timestamp_s) or timestamp_s < 0:
            raise ValueError("Frame index and timestamp must be nonnegative and finite")
        if timestamp_s < self._last_timestamp:
            raise ValueError("Frame timestamps must be nondecreasing")
        detections = self.pipeline.process(frame, frame_index, timestamp_s)
        self._last_timestamp = timestamp_s
        self._frames += 1
        self._detection_count += len(detections)
        self._inference_ms += self.pipeline.inference_ms
        self._max_inference_ms = max(self._max_inference_ms, self.pipeline.inference_ms)
        hold = self.settings.track_hold_seconds
        if hold is None:
            buffer = self.info["tracker"]["track_buffer_updates"]
            self._tracks = {
                key: track for key, track in self._tracks.items()
                if track.defect_id is not None or self._frames - track.last_update <= buffer + 1}
        else:
            self._tracks = {
                key: track for key, track in self._tracks.items()
                if track.defect_id is not None or timestamp_s - track.last.timestamp_s <= hold + 1e-9}
        tracked = {}
        for detection in detections:
            key = detection.track_id
            if key is not None and (key not in tracked or detection.confidence > tracked[key].confidence):
                tracked[key] = detection
        newly_confirmed = []
        updated = False
        for key, detection in tracked.items():
            observation = Observation(frame_index, timestamp_s, detection, _quality(frame, detection))
            track = self._tracks.setdefault(key, Track(first=observation, last=observation))
            track.last = observation
            track.last_update = self._frames
            track.observations += 1
            result = self._record(track, observation, frame)
            if result is not None:
                newly_confirmed.append(result)
            updated |= track.defect_id is not None
        if updated or time.monotonic() - self._last_write >= 1:
            self._publish()
        return detections, newly_confirmed

    def finish(self, status="completed", error=None):
        if status not in {"completed", "interrupted", "failed"}:
            raise ValueError(f"Invalid final inspection status: {status}")
        if self.info["status"] == "running":
            self.info.update(status=status, ended_at=_utc_now())
            if error is not None:
                self.info["error"] = str(error)
            try:
                self._publish()
            except OSError:
                self.info.update(status="running", ended_at=None)
                self.info.pop("error", None)
                raise
        return self.snapshot()
