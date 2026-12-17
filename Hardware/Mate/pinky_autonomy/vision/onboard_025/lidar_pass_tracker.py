"""Track one stationary obstacle through the side and rear of a 2D LiDAR scan."""

from dataclasses import dataclass
import math

import numpy as np

from scan_geom import fit_line, scan_to_points, split_clusters, split_lines


@dataclass(frozen=True)
class ScanSample:
    received_at: float
    ranges: tuple
    angle_min: float
    angle_step: float
    range_min: float
    range_max: float
    pose: tuple[float, float, float]


CLUSTER_GAP_M = 0.035
# 2026-12-11 mate2 19:08: the parked robot's LiDAR head (5 cm, the only part above 12 cm) at 51 cm
# gave 3-6 returns spanning ~1.8 cm and was dropped by the old 4-point / 2.5 cm limits.
MIN_CLUSTER_POINTS = 3
MIN_TARGET_SPAN_M = 0.015
# First acquisition only takes compact returns: a head (5 cm) or a 14x11 cm robot corner (18 cm), not a wall piece
# (the same run acquired a 25 cm wall fragment, which fusion then rejected as wall).
ACQUIRE_MAX_SPAN_M = 0.20
HEAD_RADIUS_M = 0.025      # mate LiDAR head (RPLIDAR C1), the only part above 12 cm on a head-only robot
HEAD_MAX_SPAN_M = 0.07     # returns no wider than the head: report current_center
MAX_TARGET_SPAN_M = 0.26
MATCH_GAP_M = 0.06
SCAN_OFFSET_X_M = -0.017
ALONGSIDE_WINDOW_M = 0.06
MAX_REAR_SCAN_GAP_S = 0.4
# Own body seen by the LiDAR (posts, basket). Measured on a real run: returns
# 2-12 cm behind the LiDAR within +-7 cm sideways were taken as the target.
SELF_FRONT_M = 0.07
SELF_SIDE_MARGIN_M = 0.015
# Before the target is alongside, forget a lost target after this long so a
# wrong first acquisition cannot block tracking for the whole run.
LOST_RESET_S = 1.5
# A target is acquired only when its centre is at least this far ahead of the
# LiDAR. On a mate2 run (2026-12-11) a small return 5-7 cm ahead and 14 cm to the
# side (wall end or post at the start point) was acquired before the robot moved.
ACQUIRE_MIN_AHEAD_M = 0.15
# The robot must travel this far after acquisition before the target can count
# as alongside. Without it the same run reached SIDE while standing still, which
# also disabled the LOST reset and let the camera alone grant PASS.
MIN_TRAVEL_FOR_SIDE_M = 0.05


def obstacle_clusters(sample, front_deg, self_box=None):
    points, ranges, _, step = scan_to_points(
        sample.ranges, sample.angle_min, sample.angle_step, -front_deg,
        180.0, max(0.02, sample.range_min), min(0.85, sample.range_max),
    )
    if self_box is not None:
        rear, front, side = self_box
        own = (points[:, 0] >= rear) & (points[:, 0] <= front) & (np.abs(points[:, 1]) <= side)
        points, ranges = points[~own], ranges[~own]
    groups = split_clusters(points, ranges, step, CLUSTER_GAP_M, 3.0, 1)
    # The angle sort cuts a cluster behind the robot at -pi/pi.
    if len(groups) > 1 and np.linalg.norm(points[groups[0][0]] - points[groups[-1][-1]]) <= CLUSTER_GAP_M:
        groups = [np.r_[groups[-1], groups[0]], *groups[1:-1]]
    for group in groups:
        hits = points[group]
        pieces = [hits]
        if np.linalg.norm(np.ptp(hits, axis=0)) > MAX_TARGET_SPAN_M:
            # A parked object can touch a wall in the scan. Remove long straight
            # wall runs and retain compact returns at the protrusion.
            lines = []
            split_lines(hits, np.arange(len(hits)), 0.014, lines)
            wall = np.zeros(len(hits), dtype=bool)
            for indices in lines:
                line = hits[indices]
                if len(line) < MIN_CLUSTER_POINTS or np.linalg.norm(line[-1] - line[0]) < 0.24:
                    continue
                _, direction, residual = fit_line(line)
                if abs(direction[0]) >= 0.8 and residual < 0.012:
                    wall[indices] = True
            remaining = np.flatnonzero(~wall)
            pieces = [hits[part] for part in np.split(remaining, np.flatnonzero(np.diff(remaining) > 1) + 1)]
        for piece in pieces:
            if len(piece) >= MIN_CLUSTER_POINTS and MIN_TARGET_SPAN_M <= np.linalg.norm(np.ptp(piece, axis=0)) <= MAX_TARGET_SPAN_M:
                yield piece


class LidarPassTracker:
    def __init__(self, front_deg, rear_overhang_m, rear_margin_m, half_width_m):
        self.front_deg = front_deg
        self.rear_limit = -(rear_overhang_m + rear_margin_m)
        self.half_width_m = half_width_m
        self.self_box = (-rear_overhang_m, SELF_FRONT_M, half_width_m + SELF_SIDE_MARGIN_M)
        self.lost_since = None
        self.bounds = None
        self.alongside_hits = 0
        self.rear_hits = 0
        self.last_scan = None
        self.phase = 'SEARCH'
        self.rear_x = None
        self.side_y = None
        self.acquired_at = None
        self.current_center = None   # world centre of the returns matched in the latest scan

    @property
    def seen(self):
        return self.bounds is not None

    @property
    def cleared(self):
        return self.phase == 'CLEAR'

    def missing_scan(self):
        if not self.cleared:
            self.rear_hits = 0
            if self.seen:
                self.phase = 'LOST'
            self.rear_x = None
            self.side_y = None
            self.current_center = None

    def update(self, sample, preferred_side=0, allow_acquire=True):
        if self.cleared or sample.received_at == self.last_scan:
            return
        if self.last_scan is not None and sample.received_at - self.last_scan > MAX_REAR_SCAN_GAP_S:
            self.rear_hits = 0
        self.last_scan = sample.received_at
        if self.phase == 'LOST' and self.alongside_hits < 2:
            if self.lost_since is None:
                self.lost_since = sample.received_at
            elif sample.received_at - self.lost_since >= LOST_RESET_S:
                self.bounds = None
                self.phase = 'SEARCH'
                self.lost_since = None
                self.acquired_at = None
        else:
            self.lost_since = None
        if not self.seen and not allow_acquire:
            return

        x, y, yaw = sample.pose
        forward = np.array([math.cos(yaw), math.sin(yaw)])
        origin = np.array([x, y]) + SCAN_OFFSET_X_M * forward
        rotation = np.array([forward, [-forward[1], forward[0]]])
        candidates = []
        for hits in obstacle_clusters(sample, self.front_deg, self.self_box):
            center = hits.mean(axis=0)
            world = hits @ rotation + origin
            low, high = world.min(axis=0), world.max(axis=0)
            if not self.seen:
                # Acquisition is limited to the expected side, ahead or alongside.
                if (ACQUIRE_MIN_AHEAD_M <= center[0] <= 0.65 and 0.02 < abs(center[1]) <= 0.32
                        and np.linalg.norm(np.ptp(hits, axis=0)) <= ACQUIRE_MAX_SPAN_M):
                    if not preferred_side or preferred_side * center[1] > 0:
                        candidates.append((0.0, hits, low, high))
                continue
            old_low, old_high = self.bounds
            separation = np.maximum(0.0, np.maximum(old_low - high, low - old_high))
            distance = np.linalg.norm(separation)
            total_low, total_high = np.minimum(old_low, low), np.maximum(old_high, high)
            if distance <= MATCH_GAP_M and np.linalg.norm(total_high - total_low) <= MAX_TARGET_SPAN_M:
                candidates.append((distance, hits, total_low, total_high))

        candidates.sort(key=lambda candidate: candidate[0])
        if not candidates or (len(candidates) > 1 and candidates[1][0] - candidates[0][0] < 0.025):
            self.missing_scan()
            return
        _, hits, low, high = candidates[0]
        if not self.seen:
            self.acquired_at = np.array([x, y])
        self.bounds = (low, high)
        # Head-only robot (only the 5 cm LiDAR head above 12 cm): centre of the head from this scan.
        # The returns lie on the near half of the cylinder; their mean is 2r/pi short of the axis.
        self.current_center = None
        if np.linalg.norm(np.ptp(hits, axis=0)) <= HEAD_MAX_SPAN_M:
            seen = (hits @ rotation + origin).mean(axis=0)
            ray = seen - origin
            self.current_center = seen + (2.0 * HEAD_RADIUS_M / math.pi) * ray / max(np.linalg.norm(ray), 1e-6)
        # Use the accumulated obstacle bounds for the rear edge, and current
        # observed returns for its lateral diagnostic position.
        foremost_corner = np.where(forward >= 0, high, low)
        self.rear_x = float((foremost_corner - origin) @ forward)
        self.side_y = float(np.median(hits[:, 1]))

        closest, farthest = hits[:, 0].min(), hits[:, 0].max()
        travelled = float(np.linalg.norm(np.array([x, y]) - self.acquired_at))
        if (closest <= ALONGSIDE_WINDOW_M and farthest >= -ALONGSIDE_WINDOW_M
                and travelled >= MIN_TRAVEL_FOR_SIDE_M):
            if np.median(np.abs(hits[:, 1])) >= self.half_width_m:
                self.alongside_hits += 1
        if self.alongside_hits < 2:
            self.phase = 'TRACK'
            return

        if farthest <= self.rear_limit and self.rear_x <= self.rear_limit:
            self.rear_hits += 1
            self.phase = 'CLEAR' if self.rear_hits >= 3 else 'REAR'
        else:
            self.rear_hits = 0
            self.phase = 'SIDE'

    def status(self):
        nearest = '--' if self.rear_x is None else f'{100 * self.rear_x:+.1f}cm'
        lateral = '--' if self.side_y is None else f'{100 * self.side_y:+.1f}cm'
        return f'lidar_pass={self.phase} object_x={nearest} object_y={lateral}'
