"""Fuse odometry, LiDAR and camera into one estimate of the robot pose in the aisle.

State (Kalman filter):
    e  - distance from the right wall to the robot centre (base_link), metres
    th - heading relative to the aisle direction, radians (+ = turned left)

Odometry predicts, the LiDAR wall line and the camera floor boundary correct.
Both walls are vertical, so the LiDAR (12.5 cm scan plane) and the camera floor
boundary measure the same line. The left block wall is lower than the scan
plane and is seen by the camera only.

The parked robot comes from LidarPassTracker. It is stored in odometry
coordinates and kept after the tracker loses it, because it does not move.
"""

import math
import time
from types import SimpleNamespace

import numpy as np

from scan_geom import scan_to_points

LIDAR_X_M = -0.017          # LiDAR behind base_link (URDF)
CAMERA_X_M = 0.035          # camera ahead of base_link (URDF)
CAMERA_LATERAL_SCALE = 0.686  # camera/LiDAR ratio fitted on 109 rows of 2026-12-09 stop frames (resid 0.57 cm)
CAMERA_MAX_RANGE_M = 0.50
LIDAR_SIGMA_E = 0.004
LIDAR_SIGMA_TH = math.radians(1.5)
CAMERA_SIGMA_FRAME = 0.006  # one frame of floor boundary, all rows together
CAMERA_GATE_M = 0.02
WALL_INLIER_M = 0.008
WALL_MIN_POINTS = 25
WALL_MIN_SPAN_M = 0.15
OBSTACLE_CONFIRM_SCANS = 3


def _wrap(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def fit_wall(points, rng):
    """RANSAC line roughly parallel to the robot. Returns (centre, direction) or None."""
    if len(points) < WALL_MIN_POINTS:
        return None
    best = None
    for _ in range(120):
        i, k = rng.choice(len(points), 2, replace=False)
        d = points[k] - points[i]
        n = np.linalg.norm(d)
        if n < 0.05 or abs(d[0]) / n < 0.9:
            continue
        normal = np.array([-d[1], d[0]]) / n
        inliers = np.abs((points - points[i]) @ normal) < WALL_INLIER_M
        if best is None or inliers.sum() > best.sum():
            best = inliers
    if best is None or best.sum() < WALL_MIN_POINTS:
        return None
    wall = points[best]
    if np.ptp(wall[:, 0]) < WALL_MIN_SPAN_M:
        return None
    centre = wall.mean(axis=0)
    _, _, vt = np.linalg.svd(wall - centre)
    direction = vt[0] if vt[0][0] > 0 else -vt[0]
    return centre, direction


class AisleFusion:
    def __init__(self, aisle_width_m, front_deg, rear_overhang_m, robot_half_width_m=0.055,
                 obstacle_half_width_m=0.055):
        self.width = aisle_width_m
        self.front_deg = front_deg
        self.self_box = (-rear_overhang_m, 0.07, robot_half_width_m + 0.015)
        self.robot_half = robot_half_width_m
        self.obstacle_half = obstacle_half_width_m
        self.x = None            # [e, th]
        self.P = None
        self.pose = None         # last odometry pose used for prediction
        self.obstacle = None     # parked robot LiDAR head, odometry frame (confirmed)
        self.candidate = None
        self.candidate_hits = 0
        self.sources = ''
        self.rng = np.random.default_rng(0)
        self.lidar_walls_m = {}  # last scan: 'R'/'L' -> wall distance from base_link (for the map width check)
        self.recovery = None  # {'origin': odometry (x, y), 'need': reverse distance or None, 'th_ref'}
        self.no_plan = None
        self.feasible = None   # (monotonic time, forward pass possible)

    @property
    def ready(self):
        return self.x is not None

    # ---- prediction --------------------------------------------------------
    def predict(self, pose):
        if self.pose is None or self.x is None:
            self.pose = pose
            return
        x0, y0, yaw0 = self.pose
        x1, y1, yaw1 = pose
        forward = math.cos(yaw0) * (x1 - x0) + math.sin(yaw0) * (y1 - y0)
        turn = _wrap(yaw1 - yaw0)
        e, th = self.x
        self.x = np.array([e + forward * math.sin(th + turn / 2.0), th + turn])
        F = np.array([[1.0, forward * math.cos(th)], [0.0, 1.0]])
        q = np.diag([(0.003 + 0.05 * abs(forward)) ** 2 * 0.1, (0.002 + 0.05 * abs(turn)) ** 2])
        self.P = F @ self.P @ F.T + q
        self.pose = pose

    # ---- corrections -------------------------------------------------------
    def _update(self, z, h, H, R):
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ (z - h)
        self.P = (np.eye(2) - K @ H) @ self.P

    def update_lidar(self, sample):
        """Wall lines from one scan (robot frame: +x front, +y left)."""
        points, _, _, _ = scan_to_points(sample.ranges, sample.angle_min, sample.angle_step, -self.front_deg,
                                         180.0, max(0.02, sample.range_min), min(1.0, sample.range_max))
        rear, front, side = self.self_box
        own = (points[:, 0] >= rear) & (points[:, 0] <= front) & (np.abs(points[:, 1]) <= side)
        points = points[~own]
        points = points + np.array([LIDAR_X_M, 0.0])
        near = (points[:, 0] > -0.12) & (points[:, 0] < 0.45)
        used = []
        self.lidar_walls_m = {}
        for sign in (-1, 1):   # right wall, then left wall
            lateral = sign * points[:, 1]
            wall = fit_wall(points[near & (lateral > 0.04) & (lateral < 0.40)], self.rng)
            if wall is None:
                continue
            centre, direction = wall
            th = -math.atan2(direction[1], direction[0])
            distance = abs(centre[0] * direction[1] - centre[1] * direction[0])
            e = distance if sign < 0 else self.width - distance
            self.lidar_walls_m['R' if sign < 0 else 'L'] = distance
            if self.x is None:
                self.x = np.array([e, th])
                self.P = np.diag([LIDAR_SIGMA_E ** 2, LIDAR_SIGMA_TH ** 2])
                self.pose = sample.pose
            else:
                self._update(np.array([e, th]), self.x, np.eye(2),
                             np.diag([LIDAR_SIGMA_E ** 2, LIDAR_SIGMA_TH ** 2]))
            used.append('R' if sign < 0 else 'L')
        return used

    def update_camera(self, rows, width, height, px_per_cm, focal_px, edge_px):
        """Floor boundary rows [(y, left, right, centre, saturated)] -> wall points near the prediction."""
        if self.x is None:
            return []
        candidates = []
        for y, left, right, _, _ in rows:
            ppc = px_per_cm(y, height, width)
            if ppc <= 0:
                continue
            ahead = focal_px * (width / 640.0) / ppc / 100.0 + CAMERA_X_M
            if ahead > CAMERA_MAX_RANGE_M:
                continue
            scale = CAMERA_LATERAL_SCALE / ppc / 100.0
            if right < width - 1 - edge_px:
                candidates.append(('R', ahead, -(right - width / 2.0) * scale))
            if left > edge_px:
                candidates.append(('L', ahead, (width / 2.0 - left) * scale))
        e, th = self.x
        kept = []
        for side, ahead, lateral in candidates:
            # y of the wall seen from the robot at distance `ahead` (small angle)
            predicted = (-(e) if side == 'R' else self.width - e) - ahead * math.sin(th)
            if abs(lateral - predicted) < CAMERA_GATE_M:
                kept.append((side, ahead, lateral))
        if not kept:
            return []
        sigma2 = CAMERA_SIGMA_FRAME ** 2 * len(kept)   # rows of one frame share the same scale error
        for side, ahead, lateral in kept:
            e, th = self.x
            offset = -e if side == 'R' else self.width - e
            self._update(np.array([lateral]), np.array([offset - ahead * math.sin(th)]),
                         np.array([[-1.0, -ahead * math.cos(th)]]), np.array([[sigma2]]))
        return sorted({side for side, _, _ in kept})

    def update_obstacle(self, tracker):
        """Accept the tracked object after 3 consistent scans at a position a robot can occupy."""
        if tracker.bounds is None or tracker.phase not in ('TRACK', 'SIDE', 'REAR') or self.x is None:
            return
        current = getattr(tracker, 'current_center', None)
        if self.obstacle is not None and current is not None and np.linalg.norm(current - self.obstacle) < 0.08:
            # 2026-12-11 19:08: the stored centre (accumulated bounds, early odometry) drifted 4.5 cm
            # away from where the head was seen at 14 cm; follow the latest returns once confirmed.
            self.obstacle = 0.5 * self.obstacle + 0.5 * current
            return
        low, high = tracker.bounds
        centre = (low + high) / 2.0
        u, _ = self._to_aisle(centre)
        if not (self.obstacle_half - 0.01 <= u <= self.width - self.obstacle_half + 0.01):
            return   # inside a wall: a wall fragment, not a parked robot
        if self.obstacle is not None and np.linalg.norm(centre - self.obstacle) < 0.04:
            self.obstacle = 0.8 * self.obstacle + 0.2 * centre
            return
        if self.candidate is not None and np.linalg.norm(centre - self.candidate) < 0.03:
            self.candidate_hits += 1
        else:
            self.candidate, self.candidate_hits = centre, 1
        if self.candidate_hits >= OBSTACLE_CONFIRM_SCANS:
            self.obstacle = self.candidate

    # ---- outputs -------------------------------------------------------------
    def obstacle_in_aisle(self):
        """(u, along): obstacle head distance from the right wall, and how far ahead of the robot."""
        if self.obstacle is None or self.x is None or self.pose is None:
            return None
        return self._to_aisle(self.obstacle)

    def _to_aisle(self, point):
        x, y, yaw = self.pose
        dx, dy = point[0] - x, point[1] - y
        rel_x = math.cos(yaw) * dx + math.sin(yaw) * dy
        rel_y = -math.sin(yaw) * dx + math.cos(yaw) * dy
        e, th = self.x
        lateral = rel_y * math.cos(th) + rel_x * math.sin(th)
        along = rel_x * math.cos(th) - rel_y * math.sin(th)
        return e + lateral, along

    def status(self):
        if self.x is None:
            return 'fuse=--'
        e, th = self.x
        text = f'fuse e={100 * e:.1f}cm th={math.degrees(th):+.1f}deg'
        obstacle = self.obstacle_in_aisle()
        if obstacle is not None:
            text += f' obs_u={100 * obstacle[0]:.1f}cm obs_ahead={100 * obstacle[1]:+.1f}cm'
        return text


ROBOT_FRONT_M = 0.05            # base_link to front bumper
OBSTACLE_HALF_LENGTH_M = 0.18   # parked robot: LiDAR head to basket end; orientation unknown -> both ways
LOOKAHEAD_S = 0.5
# Return to the aisle centre after CLEAR. Sim (15 cm gap): 7 deg never re-joined within 90 cm,
# 25 deg / 12 cm / 0.5 rad/s re-joined within 45 cm; sharper settings gained little.
RECENTER_MAX_RAD = math.radians(25)
RECENTER_LOOKAHEAD_M = 0.12
RECENTER_MAX_ANG = 0.5
MIN_CLEARANCE_M = 0.005


def body_outline(e, th, front_m, rear_m, half_width_m, step_m=0.01):
    """Points on the robot outline in aisle coordinates: (u from right wall, along from base_link)."""
    xs = np.arange(-rear_m, front_m + 1e-9, step_m)
    ys = np.arange(-half_width_m, half_width_m + 1e-9, step_m)
    outline = np.r_[np.c_[xs, np.full_like(xs, half_width_m)], np.c_[xs, np.full_like(xs, -half_width_m)],
                    np.c_[np.full_like(ys, front_m), ys], np.c_[np.full_like(ys, -rear_m), ys]]
    c, s = math.cos(th), math.sin(th)
    u = e + outline[:, 1] * c + outline[:, 0] * s
    along = outline[:, 0] * c - outline[:, 1] * s
    return u, along


def clearances(fusion, e, th, obstacle, rear_m, cleared):
    """Smallest gap from the outline to each wall and, when overlapping along the aisle, to the parked robot."""
    u, along = body_outline(e, th, ROBOT_FRONT_M, rear_m, fusion.robot_half)
    result = [(float(u.min()), -1), (float(fusion.width - u.max()), 1)]
    if obstacle is not None and not cleared:
        u_obs, a_obs = obstacle
        beside = (along >= a_obs - OBSTACLE_HALF_LENGTH_M) & (along <= a_obs + OBSTACLE_HALF_LENGTH_M)
        if beside.any():
            if u_obs >= fusion.width / 2.0:
                result.append((float((u_obs - fusion.obstacle_half) - u[beside].max()), 1))
            else:
                result.append((float(u[beside].min() - (u_obs + fusion.obstacle_half)), -1))
    return min(result)


# Reverse recovery (2026-12-11 mate2 run 18:23): 13.7 cm in, heading -14 deg, the parked robot's
# 18 cm box 1.5 cm ahead; every forward command swept the front corner into it -> BLOCKED forever.
# Forward, the heading limit (0.25 rad) allows only ~0.25 cm sideways per cm, and backing straight at
# -14 deg moves toward the parked robot. So: reverse while steering the heading to a reference
# (straighten first), keep reversing to gain approach distance, then let the forward policy shift
# sideways. Plans are simulated with the forward policy to the end of the parked robot, no contact.
# A plan is executed to its end before going forward again. Basket robots do not turn in place.
REVERSE_SPEED_M_S = 0.02
REVERSE_BUDGET_M = 0.30          # per recovery; driving 3 cm past the start of the reverse resets it
# 2026-12-11 19:39 mate2: parked head 24 cm ahead, 7.7 cm to shift right. The forward policy crept straight
# (already 'beside' the assumed 18 cm body, heading held within 3 deg) into a dead end; the needed reverse
# was 14 cm. Check the whole forward pass first when the parked robot is this close.
FEASIBILITY_RANGE_M = 0.15       # check when the assumed body end is this close ahead of the front
REVERSE_HEADINGS = (0.0, math.radians(5), math.radians(-5), math.radians(10))
REVERSE_TURN_GAIN = 2.0
REVERSE_MAX_ANG = 0.3
SIM_DT = 0.1


def _reverse_turn(th, th_ref):
    return float(np.clip(REVERSE_TURN_GAIN * (th_ref - th), -REVERSE_MAX_ANG, REVERSE_MAX_ANG))


def _forward(geo, e, th, obstacle, cleared, speed, max_ang, rear_m, robot_width_m,
             recenter_max_rad, recenter_lookahead_m, recenter_max_ang):
    """The forward policy: (state, linear, angular, info, current_clearance)."""
    width = geo.width
    u_obs, a_obs = obstacle
    if cleared:
        target, info = width / 2.0, 'recenter'
    else:
        low, high = ((0.0, u_obs - geo.obstacle_half) if u_obs >= width / 2.0
                     else (u_obs + geo.obstacle_half, width))
        gap = high - low
        if gap < robot_width_m + 0.005:
            return 'BLOCKED', 0.0, 0.0, f'fusion gap={100 * gap:.1f}cm', None
        target, info = (low + high) / 2.0, f'gap={100 * gap:.1f}cm'

    # Align laterally before the parked robot, keep the heading nearly straight beside it
    # (a turn swings the rear basket sideways).
    beside = not cleared and a_obs - OBSTACLE_HALF_LENGTH_M - ROBOT_FRONT_M < 0.0
    distance = (max(0.08, a_obs - OBSTACLE_HALF_LENGTH_M - ROBOT_FRONT_M) if not cleared
                else recenter_lookahead_m)
    limit = 0.05 if beside else (recenter_max_rad if cleared else 0.25)
    desired = float(np.clip(math.atan2(target - e, min(distance, 0.30)), -limit, limit))
    turn_limit = max(max_ang, recenter_max_ang) if cleared else max_ang
    angular = float(np.clip(1.5 * (desired - th), -turn_limit, turn_limit))
    linear = speed * (0.7 if abs(target - e) > 0.02 else 1.0)

    current, _ = clearances(geo, e, th, obstacle, rear_m, cleared)
    # Largest turn first, then gentler ones: near a wall a sharp turn swings the rear basket into it,
    # a gentle one moves the body away first and allows a sharper turn a moment later.
    candidates = [(linear, angular * k) for k in (1.0, 0.6, 0.35, 0.2, 0.1)] + [(linear, 0.0), (linear * 0.5, 0.0)]
    for lin, ang in candidates:
        t_e, t_th, t_obs = _roll(e, th, obstacle, lin, ang, LOOKAHEAD_S)
        after, _ = clearances(geo, t_e, t_th, t_obs, rear_m, cleared)
        if after >= MIN_CLEARANCE_M or (after >= current - 1e-4 and after > -0.003):
            return 'FUSE', lin, ang, f'fusion target={100 * target:.1f}cm clearance={100 * current:.1f}->{100 * after:.1f}cm {info}', current
    return 'BLOCKED', 0.0, 0.0, f'fusion clearance={100 * current:.1f}cm {info}', current


def _roll(e, th, obstacle, lin, ang, seconds):
    t_th = th + ang * seconds
    moved = lin * seconds
    t_e = e + moved * math.sin((th + t_th) / 2.0)
    u_obs, a_obs = obstacle
    return t_e, t_th, (u_obs, a_obs - moved * math.cos((th + t_th) / 2.0))


def _passes_forward(geo, e, th, obstacle, rear_m, policy, min_speed=0.01):
    """Run the forward policy until the parked robot is behind the rear basket, with no contact."""
    steps = int(math.ceil((obstacle[1] + OBSTACLE_HALF_LENGTH_M + rear_m) / (min_speed * SIM_DT))) + 10
    for _ in range(min(steps, 1500)):
        state, lin, ang, _, _ = policy(geo, e, th, obstacle)
        if state != 'FUSE':
            return False
        e, th, obstacle = _roll(e, th, obstacle, lin, ang, SIM_DT)
        if clearances(geo, e, th, obstacle, rear_m, False)[0] < 0.0:
            return False
        if obstacle[1] + OBSTACLE_HALF_LENGTH_M < -rear_m:
            return True
    return False


def _reverse_plan(geo, e, th, obstacle, rear_m, budget_m, policy):
    """(heading reference, reverse distance) of the shortest reverse that lets the forward policy pass."""
    best = None
    step = REVERSE_SPEED_M_S * SIM_DT
    for th_ref in REVERSE_HEADINGS:
        r_e, r_th, r_obs = e, th, obstacle
        reversed_m = 0.0
        last = clearances(geo, r_e, r_th, r_obs, rear_m, False)[0]
        while reversed_m + step <= budget_m + 1e-9:
            r_e, r_th, r_obs = _roll(r_e, r_th, r_obs, -REVERSE_SPEED_M_S, _reverse_turn(r_th, th_ref), SIM_DT)
            reversed_m += step
            now = clearances(geo, r_e, r_th, r_obs, rear_m, False)[0]
            if now < MIN_CLEARANCE_M and now < last - 1e-4:   # tight and getting tighter
                break
            last = now
            if round(reversed_m / step) % 5 == 0 and _passes_forward(geo, r_e, r_th, r_obs, rear_m, policy):
                if best is None or reversed_m < best[1]:
                    best = (th_ref, reversed_m)
                break
    return best


def fusion_command(fusion, tracker, speed, max_ang, rear_m=0.177, robot_width_m=0.11,
                   recenter_max_rad=RECENTER_MAX_RAD, recenter_lookahead_m=RECENTER_LOOKAHEAD_M,
                   recenter_max_ang=RECENTER_MAX_ANG, recover=True):
    """Steer to the middle of the free gap beside the parked robot, then back to the aisle centre.

    Each candidate command is rolled forward LOOKAHEAD_S with the outline (including the rear basket),
    and the first one that keeps or improves the tightest clearance is used. When none does before the
    parked robot, a short reverse with a turn is planned (see REVERSE_*).
    Returns (state, linear, angular, info) or None when the camera controller should drive.
    """
    if not fusion.ready:
        return None
    obstacle = fusion.obstacle_in_aisle()
    if obstacle is None:
        return None
    e, th = fusion.x
    geo = SimpleNamespace(width=fusion.width, robot_half=fusion.robot_half, obstacle_half=fusion.obstacle_half)

    def policy(g, pe, pth, pobs):
        return _forward(g, pe, pth, pobs, False, speed, max_ang, rear_m, robot_width_m,
                        recenter_max_rad, recenter_lookahead_m, recenter_max_ang)

    recovery = fusion.recovery
    if recovery is not None and fusion.pose is not None:
        x, y, yaw = fusion.pose
        ox, oy = recovery['origin']
        used = math.dist((x, y), (ox, oy))
        if recovery['need'] is not None and not tracker.cleared:
            if used < recovery['need']:
                turn = _reverse_turn(th, recovery['th_ref'])
                return ('FUSE', -REVERSE_SPEED_M_S, turn,
                        f'fusion recover reverse {100 * used:.1f}/{100 * recovery["need"]:.1f}cm '
                        f'th_ref={math.degrees(recovery["th_ref"]):+.0f}deg')
            recovery['need'] = None          # reverse done: forward policy from here
            fusion.feasible = None           # judge the forward pass again from the new pose
        ahead = (x - ox) * math.cos(yaw) + (y - oy) * math.sin(yaw)
        if ahead > 0.03 or tracker.cleared:  # past where the reverse started: a new recovery gets a full budget
            fusion.recovery = recovery = None

    state, lin, ang, info, current = _forward(geo, e, th, obstacle, tracker.cleared, speed, max_ang, rear_m,
                                              robot_width_m, recenter_max_rad, recenter_lookahead_m, recenter_max_ang)
    if (state == 'FUSE' and recover and not tracker.cleared and fusion.pose is not None
            and (recovery is None or recovery['need'] is None)
            and obstacle[1] - OBSTACLE_HALF_LENGTH_M - ROBOT_FRONT_M < FEASIBILITY_RANGE_M):
        cached = fusion.feasible   # the check simulates the whole pass (tens of ms): at most every 0.5 s
        if cached is None or time.monotonic() - cached[0] >= 0.5:
            fusion.feasible = cached = (time.monotonic(), _passes_forward(geo, e, th, obstacle, rear_m, policy))
        if not cached[1]:
            state, lin, ang, info = 'BLOCKED', 0.0, 0.0, f'{info} / forward pass not possible'
    if state == 'FUSE' or not recover or tracker.cleared or current is None or fusion.pose is None:
        return state, lin, ang, info
    origin = fusion.pose[:2] if recovery is None else recovery['origin']
    used = math.dist(fusion.pose[:2], origin)
    key = (round(e, 3), round(th, 2), round(obstacle[0], 3), round(obstacle[1], 3))
    if fusion.no_plan is not None and fusion.no_plan[1] == key and time.monotonic() - fusion.no_plan[0] < 1.0:
        return 'BLOCKED', 0.0, 0.0, f'{info} / no reverse plan (reversed {100 * used:.1f}cm)'
    plan = _reverse_plan(geo, e, th, obstacle, rear_m, REVERSE_BUDGET_M - used, policy)
    if plan is None:
        fusion.no_plan = (time.monotonic(), key)   # planning takes ~0.25 s: do not repeat it every frame
        return 'BLOCKED', 0.0, 0.0, f'{info} / no reverse plan (reversed {100 * used:.1f}cm)'
    th_ref, need = plan
    fusion.recovery = {'origin': origin, 'need': used + need, 'th_ref': th_ref}
    return ('FUSE', -REVERSE_SPEED_M_S, _reverse_turn(th, th_ref),
            f'fusion recover reverse plan={100 * need:.1f}cm th_ref={math.degrees(th_ref):+.0f}deg {info}')
