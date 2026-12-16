"""1cm 정적 지도 점유 격자 검사 및 Nav2 Jazzy RPP + SimpleGoalChecker + ProgressChecker 운동학 재생기."""
from __future__ import annotations

from dataclasses import dataclass, field
import hashlib
import math
from pathlib import Path
import numpy as np
from PIL import Image
import yaml


DEFAULT_CARRIER_CFG = {
    "v": 0.10,
    "look_scaled": True,
    "look_dist": 0.14,
    "look_time": 1.4,
    "look_min": 0.10,
    "look_max": 0.22,
    "reverse": True,
    "rotate": False,
    "collision_check": True,
    "rotate_angle": 0.785,
    "rotate_speed": 0.6,
    "regulated": True,
    "reg_radius": 0.25,
    "reg_min": 0.035,
    "approach": 0.20,
    "approach_min": 0.035,
    "search": 0.45,
    "xy_tol": 0.05,
    "yaw_tol": math.radians(6.9),
    "progress_time": 12.0,
    "progress_radius": 0.04,
    "max_lin_accel": 0.5,
    "max_ang_accel": 0.8,
    "w_max": 1.8,                    # velocity_smoother 의 회전 속도 상한 (로봇 YAML 값이 있으면 그 값)
    "footprint": [(-0.155, -0.055), (-0.155, 0.055), (0.055, 0.055), (0.055, -0.055)],
    "footprint_padding": 0.005,
}

DEFAULT_BASIC_CFG = {
    **DEFAULT_CARRIER_CFG,
    "v": 0.12,
    "reverse": False,
    "rotate": True,
    "yaw_tol": math.radians(8.0),
    "footprint": [(0.055, 0.055), (0.055, -0.055), (-0.055, -0.055), (-0.055, 0.055)],
    "footprint_padding": 0.005,
}

# 로봇 설정에서 후진 전용 제어기 값을 아직 읽지 못했을 때의 가정. 읽은 뒤에는 cfg["rev"] 가 대신한다.
REVERSE_MODE_OVERRIDES = {
    "v": 0.04,
    "look_min": 0.05,
    "yaw_tol": math.radians(15.0),
    "reverse": True,
    "rotate": False,
}


def pad_footprint(footprint: list[tuple[float, float]], padding: float) -> list[tuple[float, float]]:
    if not padding or padding <= 0.0:
        return [tuple(map(float, p)) for p in footprint]
    return [(float(x) + math.copysign(padding, x), float(y) + math.copysign(padding, y)) for x, y in footprint]


def inside_polygon_points(cx: np.ndarray, cy: np.ndarray, polygon: list[tuple[float, float]]) -> np.ndarray:
    inside = np.zeros(cx.shape, dtype=bool)
    lx, ly = polygon[-1]
    for qx, qy in polygon:
        cond = (qy > cy) != (ly > cy)
        if np.any(cond):
            denom = ly - qy
            x_at_y = (lx - qx) * (cy[cond] - qy) / denom + qx
            inside[cond] ^= cx[cond] < x_at_y
        lx, ly = qx, qy
    return inside


class OccupancyMap1cm:
    """016 farm.pgm/farm.yaml 과 동일한 규칙의 1cm 정적 점유 격자 및 외형 충돌 검사기."""

    def __init__(self, pgm_path: Path, yaml_path: Path):
        self.pgm_path = Path(pgm_path)
        self.yaml_path = Path(yaml_path)
        settings = yaml.safe_load(self.yaml_path.read_text(encoding="utf-8"))
        self.resolution = float(settings["resolution"])
        self.origin_x, self.origin_y = float(settings["origin"][0]), float(settings["origin"][1])
        occ_thresh = float(settings.get("occupied_thresh", 0.65))
        free_thresh = float(settings.get("free_thresh", 0.196))

        img = Image.open(self.pgm_path).convert("L")
        self.width, self.height = img.size
        arr = np.asarray(img, dtype=np.float32)
        occ = (255.0 - arr) / 255.0
        # ROS OccupancyGrid 행 순서: 아래(origin_y)가 row 0
        occ_bottom_up = occ[::-1, :]
        self.grid = np.where(occ_bottom_up > occ_thresh, 100, np.where(occ_bottom_up < free_thresh, 0, 255)).astype(np.uint8)
        self.free_top_down = arr >= 250.0
        self.sha256 = hashlib.sha256(self.grid.tobytes()).hexdigest()

        # 벽까지의 유클리드 거리 계산용 점유 셀 중심 좌표
        occ_rows, occ_cols = np.nonzero(self.grid != 0)
        self._occ_xy = np.column_stack((
            self.origin_x + (occ_cols + 0.5) * self.resolution,
            self.origin_y + (occ_rows + 0.5) * self.resolution,
        ))

    @classmethod
    def from_map_dir(cls, map_dir: str | Path, map_meta: dict | None = None) -> OccupancyMap1cm | None:
        d = Path(map_dir)
        img_name = (map_meta or {}).get("image", "farm.pgm")
        yml_name = (map_meta or {}).get("yaml", "farm.yaml")
        for pgm, yml in ((d / img_name, d / yml_name), (d / "farm_map.pgm", d / "farm_map.yaml")):
            if pgm.is_file() and yml.is_file():
                return cls(pgm, yml)
        return None

    def verify_ros_grid(self, width: int, height: int, resolution: float, origin_xy: tuple[float, float], data) -> tuple[bool, str]:
        if (width, height) != (self.width, self.height):
            return False, f"로봇 지도 크기 {width}×{height} != 기준 지도 {self.width}×{self.height}"
        if abs(resolution - self.resolution) > 1e-5:
            return False, f"로봇 지도 해상도 {resolution} != 기준 지도 {self.resolution}"
        if abs(origin_xy[0] - self.origin_x) > 1e-4 or abs(origin_xy[1] - self.origin_y) > 1e-4:
            return False, f"로봇 지도 원점 {origin_xy} != 기준 지도 {(self.origin_x, self.origin_y)}"
        digest = hashlib.sha256(bytes(255 if v < 0 else int(v) for v in data)).hexdigest()
        if digest != self.sha256:
            return False, f"로봇 지도 해시 불일치 ({digest[:12]} != {self.sha256[:12]})"
        return True, "일치"

    def line_is_free(self, p: tuple[float, float], q: tuple[float, float], step: float = 0.005) -> bool:
        n = max(1, int(math.dist(p, q) / step))
        for i in range(n + 1):
            x = p[0] + (q[0] - p[0]) * i / n
            y = p[1] + (q[1] - p[1]) * i / n
            col = int((x - self.origin_x) / self.resolution)
            row_td = int(self.height - 1 - (y - self.origin_y) / self.resolution)
            if not (0 <= col < self.width and 0 <= row_td < self.height) or not self.free_top_down[row_td, col]:
                return False
        return True

    def pose_is_free(self, x: float, y: float, yaw: float, footprint: list[tuple[float, float]]) -> tuple[bool, str]:
        c, s = math.cos(yaw), math.sin(yaw)
        poly = [(x + c * u - s * v, y + s * u + c * v) for u, v in footprint]
        max_x = self.origin_x + self.width * self.resolution
        max_y = self.origin_y + self.height * self.resolution
        for px, py in poly:
            if not (self.origin_x <= px < max_x and self.origin_y <= py < max_y):
                return False, f"({x:.3f}, {y:.3f}) 로봇 외형이 지도 밖입니다."
        min_col = max(0, math.floor((min(px for px, _ in poly) - self.origin_x) / self.resolution))
        max_col = min(self.width - 1, math.floor((max(px for px, _ in poly) - self.origin_x) / self.resolution))
        min_row = max(0, math.floor((min(py for _, py in poly) - self.origin_y) / self.resolution))
        max_row = min(self.height - 1, math.floor((max(py for _, py in poly) - self.origin_y) / self.resolution))
        sub = self.grid[min_row:max_row + 1, min_col:max_col + 1]
        if not np.any(sub != 0):
            return True, ""
        rr, cc = np.nonzero(sub != 0)
        cx = self.origin_x + (cc + min_col + 0.5) * self.resolution
        cy = self.origin_y + (rr + min_row + 0.5) * self.resolution
        if np.any(inside_polygon_points(cx, cy, poly)):
            return False, f"({x:.3f}, {y:.3f}) 로봇 외형이 점유/미확인 셀과 겹칩니다."
        return True, ""

    def check_static_poses(
        self,
        poses: list[tuple[float, float, float]],
        footprint: list[tuple[float, float]],
        padding: float = 0.0,
        *,
        sample_step: float | None = None,
    ) -> None:
        fp = pad_footprint(footprint, padding)
        if sample_step is not None and poses:
            radius = max(math.hypot(*point) for point in fp)
            samples = [poses[0]]
            for (x, y, yaw), (nx, ny, nyaw) in zip(poses, poses[1:]):
                turn = math.remainder(nyaw - yaw, math.tau)
                travel = math.hypot(nx - x, ny - y) + radius * abs(turn)
                count = max(1, math.ceil(travel / sample_step))
                for i in range(1, count + 1):
                    t = i / count
                    samples.append((x + (nx - x) * t, y + (ny - y) * t, yaw + turn * t))
            poses = samples
        for idx, (x, y, yaw) in enumerate(poses):
            ok, msg = self.pose_is_free(x, y, yaw, fp)
            if not ok:
                raise ValueError(f"경로점 {idx}: {msg}")

    def rotation_is_clear(
        self,
        x: float,
        y: float,
        footprint: list[tuple[float, float]],
        *,
        start: float = 0.0,
        end: float | None = None,
        padding: float = 0.0,
    ) -> bool:
        fp = pad_footprint(footprint, padding)
        angle = math.tau if end is None else math.remainder(end - start, math.tau)
        count = max(1, math.ceil(abs(angle) / math.radians(5.0)))
        for i in range(count + 1):
            ok, _ = self.pose_is_free(x, y, start + angle * i / count, fp)
            if not ok:
                return False
        return True

    def pocket_has_room(
        self,
        pose_xy_yaw: tuple[float, float, float],
        footprint: list[tuple[float, float]],
        margin: float = 0.03,
    ) -> bool:
        fp = pad_footprint(footprint, margin)
        ok, _ = self.pose_is_free(pose_xy_yaw[0], pose_xy_yaw[1], pose_xy_yaw[2], fp)
        return ok


@dataclass
class ReplayResult:
    ok: bool
    code: int                       # 0=성공, 104=충돌감지, 105=진행실패, 106=속도부호진동, 107=시간초과
    reason: str
    final_pose: tuple[float, float, float]
    pos_error_m: float
    yaw_error_rad: float
    sign_flips: int
    steps: int
    last_speed: float = 0.0
    trajectory: list[tuple[float, float, float]] = field(default_factory=list)


def replay_rpp(
    poses: list[tuple[float, float, float]],
    start_pose: tuple[float, float, float] | None = None,
    cfg: dict | None = None,
    occ_map: OccupancyMap1cm | None = None,
    *,
    reverse_mode: bool = False,
    dt: float = 0.05,
    max_time_s: float = 90.0,
) -> ReplayResult:
    """Nav2 Jazzy RegulatedPurePursuit + SimpleGoalChecker(stateful) + ProgressChecker 운동학 시뮬레이션."""
    base_cfg = dict(DEFAULT_CARRIER_CFG)
    if cfg:
        base_cfg.update(cfg)
    if reverse_mode:
        if cfg and "rev" in cfg:
            # 실제 후진 제어기 설정 그대로 재생한다 (시뮬레이션 전용 값으로 덮지 않는다)
            base_cfg.update(cfg["rev"])
        else:
            base_cfg.update(REVERSE_MODE_OVERRIDES)
            if cfg and "yaw_tol" in cfg:
                base_cfg["yaw_tol"] = min(float(cfg["yaw_tol"]), REVERSE_MODE_OVERRIDES["yaw_tol"])

    if len(poses) < 2:
        p0 = start_pose or (poses[0] if poses else (0.0, 0.0, 0.0))
        return ReplayResult(False, 107, "경로점이 2개 미만입니다.", p0, 0.0, 0.0, 0, 0)

    x, y, yaw = start_pose if start_pose is not None else poses[0]
    gx, gy, gyaw = poses[-1]
    xy_tol = float(base_cfg["xy_tol"])
    yaw_tol = float(base_cfg["yaw_tol"])
    v_des = float(base_cfg["v"])
    allow_rev = bool(base_cfg["reverse"])
    can_rot = bool(base_cfg["rotate"])
    rot_min_ang = float(base_cfg.get("rotate_angle", 0.785))
    rot_w = float(base_cfg.get("rotate_speed", 0.6))
    regulated = bool(base_cfg.get("regulated", True))
    reg_radius = float(base_cfg.get("reg_radius", 0.25))
    reg_min = float(base_cfg.get("reg_min", 0.035))
    approach_dist = float(base_cfg.get("approach", 0.20))
    approach_min = float(base_cfg.get("approach_min", 0.035))
    search_dist = float(base_cfg.get("search", 0.45))
    prog_time = float(base_cfg.get("progress_time", 12.0))
    prog_rad = float(base_cfg.get("progress_radius", 0.04))
    collision_check = bool(base_cfg.get("collision_check", True)) and occ_map is not None
    fp_padded = pad_footprint(base_cfg["footprint"], float(base_cfg.get("footprint_padding", 0.005)))

    pts = [(px, py) for px, py, _ in poses]
    cum_s = [0.0]
    for a, b in zip(pts, pts[1:]):
        cum_s.append(cum_s[-1] + math.dist(a, b))
    total_len = cum_s[-1]

    idx = 0
    xy_latched = False
    prev_sign = 0
    sign_flips = 0
    last_v = 0.0
    last_w = 0.0
    max_lin_acc = float(base_cfg.get("max_lin_accel", 0.5))
    max_ang_acc = float(base_cfg.get("max_ang_accel", 0.8))
    w_max = float(base_cfg.get("w_max", 1.8))
    anchor_xy = (x, y)
    anchor_t = 0.0
    traj = [(x, y, yaw)]
    max_steps = max(20, int(max(max_time_s, total_len / max(v_des, 0.02) * 3.5 + 18.0) / dt))

    for step in range(1, max_steps + 1):
        t_now = step * dt
        pos_err = math.hypot(gx - x, gy - y)
        yaw_err = abs(math.remainder(gyaw - yaw, math.tau))

        if pos_err <= xy_tol:
            xy_latched = True
        if xy_latched and yaw_err <= yaw_tol:
            return ReplayResult(True, 0, "OK", (x, y, yaw), pos_err, yaw_err, sign_flips, step, last_v, traj)

        # ProgressChecker
        if math.hypot(x - anchor_xy[0], y - anchor_xy[1]) >= prog_rad:
            anchor_xy = (x, y)
            anchor_t = t_now
        elif t_now - anchor_t >= prog_time:
            return ReplayResult(
                False,
                105,
                f"Nav2 진행 검사 실패(105): 위치 오차 {pos_err * 100:.1f}cm, 방향 오차 {math.degrees(yaw_err):.1f}°",
                (x, y, yaw),
                pos_err,
                yaw_err,
                sign_flips,
                step,
                last_v,
                traj,
            )

        # XY 도달 후 목표 방향 정렬 (일반형은 제자리 회전, 바구니형은 제자리 회전 불가 → 멈춘 채 105 대기 또는 미세 추종)
        if xy_latched:
            if can_rot and not allow_rev:
                diff = math.remainder(gyaw - yaw, math.tau)
                w = max(-rot_w, min(rot_w, diff / dt))
                v_cmd = 0.0
                yaw = math.remainder(yaw + w * dt, math.tau)
                if collision_check:
                    ok, msg = occ_map.pose_is_free(x, y, yaw, fp_padded)
                    if not ok:
                        return ReplayResult(False, 104, f"충돌 감지(104): {msg}", (x, y, yaw), pos_err, yaw_err, sign_flips, step, v_cmd, traj)
                last_v = v_cmd
                traj.append((x, y, yaw))
                continue
            else:
                # 제자리 회전 불가(바구니형)가 XY 허용 반경에 들어왔으나 yaw_tol 을 만족 못 한 상태:
                # 실제 Nav2 SimpleGoalChecker + RPP 는 마지막 점 주변에서 approach_min 속도로 머물다 105 로 종료된다.
                last_v = approach_min if pos_err > 0.002 else 0.0
                # 마지막 점까지 아주 조금 남은 직선 이동만 반영
                if pos_err > 0.002:
                    c, s = math.cos(yaw), math.sin(yaw)
                    bx = (gx - x) * c + (gy - y) * s
                    by = -(gx - x) * s + (gy - y) * c
                    d2 = bx * bx + by * by
                    if d2 > 1e-6:
                        sgn = -1.0 if (allow_rev and bx < 0.0) else 1.0
                        if sgn < 0.0 and not allow_rev:
                            v_cmd, w_cmd = 0.0, 0.0
                        else:
                            if prev_sign != 0 and int(sgn) != prev_sign:
                                sign_flips += 1
                            prev_sign = int(sgn)
                            v_cmd = sgn * min(approach_min, math.sqrt(d2) / dt)
                            kappa = 2.0 * by / d2
                            w_cmd = max(-w_max, min(w_max, abs(v_cmd) * kappa * sgn))
                            yaw = math.remainder(yaw + w_cmd * dt, math.tau)
                            x += v_cmd * math.cos(yaw) * dt
                            y += v_cmd * math.sin(yaw) * dt
                            last_v = v_cmd
                traj.append((x, y, yaw))
                continue

        # 현재 인덱스에서 search_dist 안의 가장 가까운 경로점 탐색 (자가 교차 점프 방지)
        s_here = cum_s[idx]
        hi = idx + 1
        while hi < len(pts) and cum_s[hi] <= s_here + search_dist:
            hi += 1
        idx = min(range(idx, max(idx + 1, hi)), key=lambda i: math.hypot(pts[i][0] - x, pts[i][1] - y))

        # Lookahead 당근 선택
        if base_cfg.get("look_scaled", True):
            look = min(max(abs(last_v) * float(base_cfg["look_time"]), float(base_cfg["look_min"])), float(base_cfg["look_max"]))
        else:
            look = float(base_cfg["look_dist"])

        carrot_idx = len(pts) - 1
        for j in range(idx, len(pts)):
            if math.hypot(pts[j][0] - x, pts[j][1] - y) >= look:
                carrot_idx = j
                break
        cx, cy = pts[carrot_idx]

        c, s = math.cos(yaw), math.sin(yaw)
        bx = (cx - x) * c + (cy - y) * s
        by = -(cx - x) * s + (cy - y) * c
        carrot_dist2 = bx * bx + by * by
        if carrot_dist2 < 1e-8:
            traj.append((x, y, yaw))
            continue

        sgn = -1.0 if (allow_rev and bx < 0.0) else 1.0
        if prev_sign != 0 and int(sgn) != prev_sign:
            sign_flips += 1
            if sign_flips >= 2:
                return ReplayResult(
                    False,
                    106,
                    f"제어기 속도 부호 반복 반전(sign_flips={sign_flips}) — 급격한 코너/커스프 궤적",
                    (x, y, yaw),
                    pos_err,
                    yaw_err,
                    sign_flips,
                    step,
                    last_v,
                    traj,
                )
        prev_sign = int(sgn)

        carrot_ang = math.atan2(by, bx)
        if can_rot and not allow_rev and abs(carrot_ang) >= rot_min_ang:
            v_cmd = 0.0
            w_cmd = math.copysign(min(rot_w, abs(carrot_ang) / dt), carrot_ang)
        else:
            # 원호 곡률 kappa = 2 * y_body / L^2
            # 후진(bx < 0)일 때도 차체 회전율 w = v_cmd * (2 * by / L^2) 가 아니라 RPP 규칙:
            # 후진 진행 방향 기준 횡오차는 -by 이므로 d(yaw)/dt = |v| * (-2*by / L^2) = v_cmd * (2*by / L^2) 와 부호 확인!
            # 검증: 로봇이 동쪽(yaw=0)을 보고 서쪽 뒤편 오른쪽(bx=-0.1, by=-0.05, 남서쪽)으로 후진하려면
            # 꼬리가 남쪽으로 가야 하므로 차체 앞머리는 북쪽(+yaw, w > 0)으로 돌아야 한다!
            # 이때 v_cmd < 0, by < 0 이므로 w = v_cmd * (2 * by / L^2) > 0 — 정확히 일치!
            kappa = 2.0 * by / carrot_dist2
            speed = v_des
            if regulated and abs(kappa) > 1e-6:
                radius = 1.0 / abs(kappa)
                if radius < reg_radius:
                    speed = max(reg_min, speed * (radius / reg_radius))
            rem = (total_len - cum_s[idx]) + math.hypot(pts[idx][0] - x, pts[idx][1] - y)
            if rem < approach_dist:
                speed = max(approach_min, speed * (rem / max(approach_dist, 1e-3)))
            v_target = sgn * speed
            w_target = max(-w_max, min(w_max, v_target * kappa))
            v_cmd = last_v + max(-max_lin_acc * dt, min(max_lin_acc * dt, v_target - last_v))
            w_cmd = last_w + max(-max_ang_acc * dt, min(max_ang_acc * dt, w_target - last_w))

        # 전방 당근까지의 충돌 예측 + 다음 스텝 위치 외형 검사
        nx = x + v_cmd * math.cos(yaw + 0.5 * w_cmd * dt) * dt
        ny = y + v_cmd * math.sin(yaw + 0.5 * w_cmd * dt) * dt
        nyaw = math.remainder(yaw + w_cmd * dt, math.tau)

        if collision_check:
            ok, msg = occ_map.pose_is_free(nx, ny, nyaw, fp_padded)
            if not ok:
                return ReplayResult(False, 104, f"충돌 감지(104): {msg}", (nx, ny, nyaw), pos_err, yaw_err, sign_flips, step, v_cmd, traj)

        x, y, yaw = nx, ny, nyaw
        last_v = v_cmd
        last_w = w_cmd
        traj.append((x, y, yaw))

    pos_err = math.hypot(gx - x, gy - y)
    yaw_err = abs(math.remainder(gyaw - yaw, math.tau))
    return ReplayResult(
        False,
        107,
        f"재생 시간 초과: 위치 오차 {pos_err * 100:.1f}cm, 방향 오차 {math.degrees(yaw_err):.1f}°",
        (x, y, yaw),
        pos_err,
        yaw_err,
        sign_flips,
        max_steps,
        last_v,
        traj,
    )
