"""Associate a timestamped 2D LiDAR scan with a tracked person's camera box."""
from dataclasses import dataclass
from math import isfinite

import cv2
import numpy as np

from .geometry import Distance


@dataclass(frozen=True)
class LidarSample:
    camera: object
    ranges: tuple
    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float
    scan_start_s: float
    scan_end_s: float
    image_stamp_s: float
    optical_from_scan: np.ndarray
    base_from_scan: np.ndarray


def transform(points, matrix):
    return points @ matrix[:3, :3].T + matrix[:3, 3]


class CameraLidarEstimator:
    def __init__(self, settings):
        self.cfg = settings
        self.reset()

    def reset(self):
        self.history = None
        self.count = 0
        self.cached = None

    def estimate(self, sample, box, shape, rivals, track_id):
        if sample is None or track_id is None:
            self.reset()
            return Distance(reason="lidar_or_tracked_target_unavailable")
        skew = max(abs(sample.image_stamp_s-stamp) for stamp in (sample.scan_start_s, sample.scan_end_s))
        if not isfinite(skew) or skew > self.cfg["max_sync_s"] or sample.scan_end_s < sample.scan_start_s:
            self.reset()
            return Distance(reason="sensor_timestamp_mismatch")
        previous = self.history
        if previous and sample.image_stamp_s < previous[1]:
            self.reset()
            return Distance(reason="nonmonotonic_sensor_timestamp")
        candidates = self.candidates(sample, box, shape, rivals)
        if len(candidates) != 1:
            self.reset()
            return Distance(reason="ambiguous_lidar_clusters" if candidates else "no_exclusive_lidar_cluster")
        value = candidates[0]
        continuous = False
        if previous and previous[0] == track_id:
            elapsed = sample.scan_start_s - previous[2]
            delta = abs(value-previous[3])
            if elapsed == 0:
                if delta <= self.cfg["max_jump_m"]:
                    return self.cached
                self.reset()
                return Distance(reason="reused_scan_association_changed")
            if 0 < elapsed <= self.cfg["max_continuity_gap_s"]:
                if delta > min(self.cfg["max_jump_m"], 0.08 + self.cfg["max_speed_m_s"] * elapsed):
                    self.reset()
                    return Distance(reason="lidar_distance_discontinuity")
                continuous = True
        self.count = self.count + 1 if continuous else 1
        self.history = (track_id, sample.image_stamp_s, sample.scan_start_s, value)
        self.cached = (Distance(value, "camera_lidar_fusion") if self.count >= self.cfg["confirmation_count"]
                       else Distance(reason="lidar_confirmation_pending"))
        return self.cached

    def candidates(self, sample, box, shape, rivals):
        if not sample.camera.calibration or sample.camera.calibration["size"] != list(shape[:2][::-1]):
            return []
        ranges = np.asarray(sample.ranges, dtype=float)
        if (ranges.ndim != 1 or not all(isfinite(v) for v in (sample.angle_min, sample.angle_increment,
                                                              sample.range_min, sample.range_max)) or
                sample.angle_increment == 0 or not 0 <= sample.range_min < sample.range_max):
            return []
        valid = np.flatnonzero(np.isfinite(ranges) & (ranges >= sample.range_min) & (ranges <= sample.range_max))
        if not valid.size:
            return []
        angles = sample.angle_min + valid * sample.angle_increment
        points = np.column_stack((ranges[valid]*np.cos(angles), ranges[valid]*np.sin(angles), np.zeros(len(valid))))
        splits = np.flatnonzero((np.diff(valid) != 1) |
                                 (np.linalg.norm(np.diff(points, axis=0), axis=1) > self.cfg["cluster_gap_m"])) + 1
        x, top, right, bottom = box
        width, height = right-x, bottom-top
        inner = (x+.18*width, top+.38*height, right-.18*width, bottom)
        matching = []
        for cluster in np.split(points, splits):
            optical = transform(cluster, sample.optical_from_scan)
            in_front = optical[:, 2] > 1e-4
            if not in_front.all():
                continue
            pixels = sample.camera.project(optical)
            u, v = pixels.T
            intersects = (x<=u) & (u<=right) & (top<=v) & (v<=bottom)
            if not intersects.any():
                continue
            if len(cluster) < self.cfg["min_points"] or any(
                ((a<=u) & (u<=c) & (b<=v) & (v<=d)).any() for a,b,c,d in rivals
            ):
                return []
            chord = float(np.linalg.norm(cluster[-1]-cluster[0]))
            inside = (inner[0]<=u) & (u<=inner[2]) & (inner[1]<=v) & (v<=inner[3])
            if not self.cfg["min_width_m"] <= chord <= self.cfg["max_width_m"] or inside.mean() < .6 or inside.sum() < self.cfg["min_points"]:
                return []
            base = transform(cluster[inside], sample.base_from_scan)
            if not (base[:,0] > 0).all():
                return []
            matching.append(float(np.median(np.linalg.norm(base[:, :2], axis=1))))
        return matching
