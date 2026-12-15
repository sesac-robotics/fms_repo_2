"""Experimental horizontal association for diagnostic sessions only."""
from math import atan2, degrees, hypot
from time import monotonic

import cv2
import numpy as np

from ..lidar import transform
from .fusion import AssociationObservation, Projection, clusters
from .scan import OPTICAL_FROM_CAMERA


class BearingAssociation:
    def __init__(self, calibration, cfg, buffer):
        self.calibration = calibration
        self.cfg = cfg
        self.buffer = buffer
        self.previous = None
        self.bearing_deg = None

    def angular_roi(self, box):
        left, top, right, bottom = box
        pixels = np.array([left, (left+right)/2, right])
        samples = np.column_stack((pixels, np.full(3, (top+bottom)/2)))
        rays = cv2.undistortPoints(samples[:, None, :], self.calibration.k, self.calibration.d)
        return np.arctan(rays[:, 0, 0])

    def observe(self, frame, box, matched, rivals=(), track_id=1):
        self.bearing_deg = None
        scan, _, reason, _ = matched
        if scan is None or reason:
            return None, reason or "lidar_unavailable"
        if box is None:
            self.previous = None
            return None, "target_unavailable"
        now = monotonic()
        cfg = self.buffer.cfg
        for stamp, received, limit, failure in (
            (frame.metadata["capture_ns"], frame.arrival, cfg["max_camera_age_ms"], "stale_camera"),
            (scan.stamp_ns, scan.received, cfg["max_scan_age_ms"], "stale_lidar"),
        ):
            age = self.buffer.ages(stamp, now)
            if age is None or not 0 <= age[1] <= limit or not 0 <= (now-received)*1000 <= limit:
                return None, failure
        if frame.image.shape[:2] != (self.calibration.height, self.calibration.width):
            return None, "calibrated_image_size_mismatch"
        if scan.camera_from_scan is None or scan.base_from_scan is None:
            return None, "sensor_transform_unavailable"
        position, failure = self.choose(scan, self.angular_roi(box), [self.angular_roi(r) for r in rivals],
                                        track_id)
        if position is None:
            return None, failure
        self.bearing_deg = degrees(atan2(position[1], position[0]))
        return hypot(*position), None

    def choose(self, scan, roi, rivals, track_id):
        ranges = np.asarray(scan.ranges)
        indices = np.flatnonzero(np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max))
        angle = scan.angle_min+indices*scan.angle_increment
        points = np.column_stack((ranges[indices]*np.cos(angle), ranges[indices]*np.sin(angle),
                                  np.zeros(len(indices))))
        optical = transform(points, OPTICAL_FROM_CAMERA@scan.camera_from_scan)
        base = transform(points, scan.base_from_scan)
        left, center, right = roi
        if not left < center < right:
            return None, "invalid_angular_roi"
        bearing = np.arctan2(optical[:, 0], optical[:, 2])
        projection = Projection(indices, optical, base, ranges[indices])
        previous = self.previous
        if previous is not None and previous.track_id != track_id:
            self.previous = previous = None
        elapsed = (scan.stamp_ns-previous.stamp_ns)/1e9 if previous else None
        if elapsed is not None and elapsed < 0:
            return None, "lidar_position_discontinuity"
        recent = previous is not None and elapsed <= self.cfg["max_continuity_gap_s"]
        groups, obstacles = [], []
        if not len(indices):
            return None, "insufficient_lidar_points"
        for group in clusters(projection, np.arange(len(indices)), scan, self.cfg):
            visible = (optical[group,2] > 0) & (base[group,0] > 0)
            covered = visible & (left <= bearing[group]) & (bearing[group] <= right)
            if covered.sum() < 2:
                continue
            xy = base[group,:2]
            center_xy = np.median(xy, axis=0)
            theta = float(np.median(bearing[group]))
            width = float(np.linalg.norm(np.ptp(xy,axis=0)))
            depth = float(np.ptp(np.linalg.norm(xy,axis=1)))
            ambiguous_person = any(np.any(covered & (a <= bearing[group]) & (bearing[group] <= b))
                                   for a, _, b in rivals)
            if ambiguous_person:
                return None, "overlapping_person_bearings"
            if covered.mean() < .60 or not left <= theta <= right or width > .60 or depth > .32:
                obstacles.append(float(np.min(np.linalg.norm(xy[covered],axis=1))))
                continue
            groups.append((group, center_xy, theta, width))

        pairs = [(i,j) for i,(_,a,ta,_) in enumerate(groups) for j,(_,b,tb,_) in enumerate(groups[i+1:],i+1)
                 if min(ta,tb) <= center <= max(ta,tb)
                 and .09 <= np.linalg.norm(a-b) <= .42
                 and abs(hypot(*a)-hypot(*b)) <= .12
                 and abs(a[1]-b[1]) >= abs(a[0]-b[0])]
        paired = {i for pair in pairs for i in pair}
        options = pairs + [(i,) for i,(g,_,_,w) in enumerate(groups)
                           if i not in paired and len(g) >= self.cfg["min_points"] and .06 <= w <= .60]
        candidates = []
        for ids in options:
            xy = np.mean([groups[i][1] for i in ids],axis=0)
            theta = np.mean([groups[i][2] for i in ids])
            if abs(theta-center) > .70*max(center-left,right-center):
                continue
            clearance = [*obstacles, *(hypot(*other[1]) for i,other in enumerate(groups) if i not in ids)]
            if any(value <= hypot(*xy)+.12 for value in clearance):
                continue
            rays = tuple(sorted(int(indices[row]) for i in ids for row in groups[i][0]))
            if recent and np.linalg.norm(xy-previous.position) > min(self.cfg["max_jump_m"],
                     .08+self.cfg["max_speed_m_s"]*elapsed):
                continue
            candidates.append((xy,rays))
        if len(candidates) != 1:
            if not recent or previous.confirmations < self.cfg["confirmation_count"]:
                self.previous = None
            return None, "bearing_ambiguous_or_blocked" if groups or obstacles else "no_bearing_cluster"
        xy, rays = candidates[0]
        if recent and elapsed == 0:
            if rays != previous.rays:
                return None, "lidar_position_discontinuity"
            confirmations = previous.confirmations
        else:
            confirmations = previous.confirmations+1 if recent else 1
            self.previous = AssociationObservation(track_id, scan.stamp_ns, xy, confirmations, rays, 0.)
        return (xy, None) if confirmations >= self.cfg["confirmation_count"] else (None, "lidar_confirmation_pending")
