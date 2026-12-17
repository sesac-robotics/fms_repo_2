"""LiDAR veto for the camera command (008): the camera decides where to go, the LiDAR only says no.

The camera command (linear, angular) is rolled forward GUARD_HORIZON_S with the robot outline,
rear basket included, against the points of the latest scan. No obstacle shape is assumed for
points the LiDAR sees. A small isolated return (the 5 cm LiDAR head of a mate, the only part above
12 cm) stands for an unseen body: it is replaced by a parked-robot box (11 cm wide, 18 cm each way
along the aisle), because its wheels and basket are below the scan plane.

No reversing: when every candidate fails, the robot stops and waits.
"""
import math

import numpy as np

from lidar_pass_tracker import obstacle_clusters
from scan_geom import scan_to_points

GUARD_HORIZON_S = 0.6
GUARD_DT = 0.1
GUARD_MARGIN_M = 0.01          # keep at least 1 cm between the outline and any LiDAR point
HEAD_MAX_SPAN_M = 0.060        # a 5 cm head shows at most its diameter (19:08 at 51 cm: 2-2.6 cm) + noise; 021: was 0.055, flickered at 3 cm; box face 7 cm
HEAD_MAX_POINTS = 60           # 021: was 24, but a 5 cm head 20 cm away returns ~26 points; the span limit above is the real size check
HEAD_RADIUS_M = 0.025
HEAD_ISOLATION_M = 0.07         # no other return this close (19:08 head: 13 cm; a wall end piece: 4.7 cm)
PARKED_HALF_WIDTH_M = 0.055    # 11 cm across the wheels
PARKED_HALF_LENGTH_M = 0.18    # head to basket end, orientation unknown -> both ways
HEAD_FROM_WALL_M = 0.02        # real heads were >= 3.4 cm inside the wall line, wall pieces within 0.5 cm of it
HEAD_IN_AISLE_M = 0.045        # 021: a robot is 11 cm wide, so its head is >= 5.5 cm from the wall; this far inside, wall returns
WALL_LINE_M = 0.015            #      (within 1.5 cm of the wall line) next to it do not mean 'a piece of the wall'
HEAD_ROUND_M = 0.002           # 022: what 021 newly lets through must lie on a 5 cm circle this well (rms); a small box is flat
HEAD_MIN_HITS = 3              # 020: seen this often before it counts. 02:13 mate3: a piece seen once or twice closed the aisle 1.5 s
HEAD_AHEAD_M = 0.05            # a parked robot is first seen ahead; one that first shows up beside us needs HEAD_SURE_HITS
HEAD_SURE_HITS = 10            # a head seen in this many scans is a parked robot ...
HEAD_SURE_MEMORY_S = 6.0       # ... and stays known while our own body hides it as we pass
HEAD_MEMORY_S = 1.5            # a head lost for a few scans is kept this long (odometry frame)
LIDAR_X_M = -0.017             # LiDAR behind base_link


def _box_points(cx, cy, heading, half_len, half_wid, step=0.01):
    """Outline points of a box centred at (cx, cy), long axis along heading."""
    xs = np.arange(-half_len, half_len + 1e-9, step)
    ys = np.arange(-half_wid, half_wid + 1e-9, step)
    local = np.vstack([np.c_[xs, np.full_like(xs, -half_wid)], np.c_[xs, np.full_like(xs, half_wid)],
                       np.c_[np.full_like(ys, -half_len), ys], np.c_[np.full_like(ys, half_len), ys]])
    c, s = math.cos(heading), math.sin(heading)
    return local @ np.array([[c, s], [-s, c]]) + (cx, cy)


def _is_round(hits):
    """True when the points fit the near side of a 5 cm circle, and better than a straight line."""
    middle = hits.mean(axis=0)
    line = np.linalg.svd(hits - middle, compute_uv=False)[1] / math.sqrt(len(hits))
    centre = middle + HEAD_RADIUS_M * 0.6 * middle / max(np.linalg.norm(middle), 1e-6)
    for _ in range(8):
        away = hits - centre
        far = np.maximum(np.linalg.norm(away, axis=1), 1e-6)
        step = np.linalg.lstsq(-away / far[:, None], HEAD_RADIUS_M - far, rcond=None)[0]
        centre = centre + step
    error = math.sqrt(np.mean((np.linalg.norm(hits - centre, axis=1) - HEAD_RADIUS_M) ** 2))
    return error < HEAD_ROUND_M and error < 0.7 * line and np.linalg.norm(centre) > np.linalg.norm(middle)


def _outline_distance(points, bx, by, bth, front, rear, half):
    """Smallest distance from points (base frame at start) to the robot rectangle at pose (bx, by, bth)."""
    c, s = math.cos(bth), math.sin(bth)
    rel = points - (bx, by)
    lx = rel[:, 0] * c + rel[:, 1] * s
    ly = -rel[:, 0] * s + rel[:, 1] * c
    dx = np.maximum(np.maximum(-rear - lx, lx - front), 0.0)
    dy = np.maximum(np.abs(ly) - half, 0.0)
    inside = (dx == 0.0) & (dy == 0.0)
    d = np.hypot(dx, dy)
    d[inside] = -np.minimum(np.minimum(lx + rear, front - lx), half - np.abs(ly))[inside]
    return float(d.min()) if len(d) else math.inf


class LidarGuard:
    def __init__(self, front_deg, rear_overhang_m, half_width_m, front_m=0.055):
        self.front_deg = front_deg
        self.front = front_m                         # base_link to front bumper
        self.rear = rear_overhang_m - LIDAR_X_M      # base_link to basket end: LiDAR to rear plus 1.7 cm
        self.half = half_width_m
        # Only returns inside our own outline are taken as own body. The tracker's wider box (+-7 cm)
        # would hide a wall or a parked robot 1.5 cm from the wheel; mate2 scans showed no own returns.
        self.self_box = (-rear_overhang_m, 0.05, half_width_m - 0.005)
        self.heads = []          # [(time, odom x, odom y, scans seen, first seen ahead of us)]
        self.last = None         # (clearance now, worst) of the last check, for the status line
        self.points = None
        # 015: aisle in the odometry frame (x, y on the centre line, direction) and its width; None = not known
        self.aisle = self.aisle_width = None

    def update(self, sample):
        """Points of the scan in the base frame, with each head replaced by a parked-robot box."""
        x, y, yaw = sample.pose
        c, s = math.cos(yaw), math.sin(yaw)
        # every return all around (walls included: the basket swings toward them), own body removed
        raw, _, _, _ = scan_to_points(sample.ranges, sample.angle_min, sample.angle_step, -self.front_deg, 180.0,
                                      max(0.02, sample.range_min), min(0.85, sample.range_max))
        rear_box, front_box, side_box = self.self_box
        own = (raw[:, 0] >= rear_box) & (raw[:, 0] <= front_box) & (np.abs(raw[:, 1]) <= side_box)
        pts, heads_now = [raw[~own] + (LIDAR_X_M, 0.0)], []     # LiDAR frame -> base frame
        for hits in obstacle_clusters(sample, self.front_deg, self.self_box):
            if len(hits) <= HEAD_MAX_POINTS and np.linalg.norm(np.ptp(hits, axis=0)) <= HEAD_MAX_SPAN_M:
                centre = hits.mean(axis=0)
                if not (-0.30 <= centre[0] <= 0.80 and abs(centre[1]) <= 0.35):
                    continue   # only in our aisle
                # a head stands alone; a corner or a piece cut from a wall or a box has returns next to it
                around = np.hypot(raw[:, 0] - centre[0], raw[:, 1] - centre[1])
                strict = (len(hits) <= 24 and np.linalg.norm(np.ptp(hits, axis=0)) <= 0.055      # the rules up to 020
                          and not np.count_nonzero((around > 0.045) & (around < HEAD_ISOLATION_M)))
                if not strict and not _is_round(hits):
                    continue     # 022: a 3-5 cm deep box 5 cm off the wall was taken for a robot (simulation)
                if self.aisle is not None:       # 021: a robot hugging the wall, 6.5 cm from head to wall, was taken for a loose piece
                    if self._beside_centre(sample.pose, centre[None])[0] < self.aisle_width / 2.0 - HEAD_IN_AISLE_M:
                        around = around[self._beside_centre(sample.pose, raw) < self.aisle_width / 2.0 - WALL_LINE_M]
                if np.count_nonzero((around > 0.045) & (around < HEAD_ISOLATION_M)):
                    continue
                centre = centre + 2.0 * HEAD_RADIUS_M / math.pi * centre / max(np.linalg.norm(centre), 1e-6)
                centre = centre + (LIDAR_X_M, 0.0)
                heads_now.append((x + c * centre[0] - s * centre[1], y + s * centre[0] + c * centre[1], centre[0] > HEAD_AHEAD_M))
        now = sample.received_at
        for hx, hy, ahead in heads_now:
            same = [h for h in self.heads if math.hypot(h[1] - hx, h[2] - hy) <= 0.06]
            self.heads = [h for h in self.heads if h not in same]
            self.heads.append((now, hx, hy, 1 + max((h[3] for h in same), default=0), any(h[4] for h in same) if same else ahead))
        self.heads = [h for h in self.heads
                      if now - h[0] <= (HEAD_SURE_MEMORY_S if h[3] >= HEAD_SURE_HITS else HEAD_MEMORY_S)]
        for _, hx, hy, hits, ahead in self.heads:
            if hits < (HEAD_MIN_HITS if ahead else HEAD_SURE_HITS):
                continue         # its own returns are still in the points; only the assumed body waits
            dx, dy = hx - x, hy - y
            if self.aisle is not None:
                # the head sits mid-robot, so it cannot be at a wall: turned 15 deg, a loose piece of the tall
                # wall (12-09, 12-11 runs) looked like a second robot and closed the gap for 1.5 s
                ax, ay, ayaw = self.aisle
                side = -math.sin(ayaw) * (hx - ax) + math.cos(ayaw) * (hy - ay)
                if abs(side) > self.aisle_width / 2.0 - HEAD_FROM_WALL_M:
                    continue
            # 015: parked along the aisle, not along our heading. Turning 15 deg to avoid it used to swing the
            # assumed 36 cm body with us and closed a 15 cm gap.
            along = 0.0 if self.aisle is None else self.aisle[2] - yaw
            pts.append(_box_points(c * dx + s * dy, -s * dx + c * dy, along, PARKED_HALF_LENGTH_M, PARKED_HALF_WIDTH_M))
        self.points = np.vstack(pts) if pts else np.zeros((0, 2))
        return self.points

    def _beside_centre(self, pose, points):
        """Distance of LiDAR-frame points from the aisle centre line."""
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        px, py = points[:, 0] + LIDAR_X_M, points[:, 1]
        ax, ay, ayaw = self.aisle
        return np.abs(-math.sin(ayaw) * (x + c * px - s * py - ax) + math.cos(ayaw) * (y + s * px + c * py - ay))

    def free_channel(self, ahead_m=0.70):
        """Widest empty lateral band (width, centre y) among the points 0..ahead_m in front, base frame.

        For the camera's 'full aisle width not measured' case: when the floor runs out of the image on
        one side, the LiDAR can still say how wide the free band beside the obstacle is.
        """
        if self.points is None or not len(self.points):
            return None
        p = self.points
        ys = np.sort(p[(p[:, 0] >= 0.0) & (p[:, 0] <= ahead_m) & (np.abs(p[:, 1]) <= 0.45), 1])
        if len(ys) < 2:
            return None
        gaps = np.diff(ys)
        i = int(np.argmax(gaps))
        return float(gaps[i]), float((ys[i] + ys[i + 1]) / 2.0)

    def clearance(self, linear, angular, horizon=GUARD_HORIZON_S):
        """(now, worst over the horizon) outline clearance for a constant command."""
        if self.points is None or not len(self.points):
            return math.inf, math.inf
        near = self.points[np.hypot(self.points[:, 0], self.points[:, 1]) < 0.6]
        if not len(near):
            return math.inf, math.inf
        bx = by = bth = 0.0
        now = worst = _outline_distance(near, 0.0, 0.0, 0.0, self.front, self.rear, self.half)
        for _ in range(int(round(horizon / GUARD_DT))):
            bth_mid = bth + angular * GUARD_DT / 2.0
            bx += linear * GUARD_DT * math.cos(bth_mid)
            by += linear * GUARD_DT * math.sin(bth_mid)
            bth += angular * GUARD_DT
            worst = min(worst, _outline_distance(near, bx, by, bth, self.front, self.rear, self.half))
        return now, worst

    def check(self, linear, angular):
        """The camera command if safe, else a gentler turn of it, else None (stop and wait)."""
        if linear <= 0.0:
            return linear, angular
        candidates = [(linear, angular), (linear, angular * 0.5), (linear * 0.5, angular),
                      (linear * 0.5, angular * 1.5), (linear * 0.5, 0.0)]
        now = None
        for lin, ang in candidates:
            now, worst = self.clearance(lin, ang)
            self.last = (now, worst)
            if worst >= GUARD_MARGIN_M or (worst >= now - 1e-4 and worst > 0.0):
                return lin, ang
        return None
