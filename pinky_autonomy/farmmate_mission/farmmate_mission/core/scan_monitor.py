"""FM 서버용 라이다 지연·동적 장애물 감시 및 경로 재개 판정기 (013·016 mate_scan_guard 이식)."""
from __future__ import annotations

from bisect import bisect_right
from dataclasses import dataclass
import os
import math
import numpy as np

from rpp_replay import OccupancyMap1cm

SCAN_TIMEOUT_S = float(os.environ.get("SCAN_TIMEOUT", os.environ.get("FM_SCAN_TIMEOUT", "0.40")))   # 041 12-16: mate4 CPU 과부하 때 스캔이 0.4s 넘게 늦게 와서 멈칫 반복 → 필요하면 0.6
CLEAR_TIME_S = 0.80
LOOKAHEAD_M = 0.25
LATERAL_MARGIN_M = 0.02
MAP_TOLERANCE_M = 0.04
NEAR_FRONT_M = 0.12
TRACK_WINDOW_M = 0.12


@dataclass(frozen=True)
class PoseSample:
    stamp_ns: int
    xy: tuple[float, float]
    yaw: float
    odom: tuple[float, float, float] | None = None


class RouteCursor:
    """활성 주행 경로 위 현재 위치를 단조 전진 방식으로 추적하며 오도메트리와 지도 점프를 구분한다."""

    def __init__(self, poses: list[tuple[float, float, float]]):
        self.poses = list(poses)
        self.points = [(x, y) for x, y, _ in self.poses]
        self.distance = [0.0]
        for a, b in zip(self.points, self.points[1:]):
            self.distance.append(self.distance[-1] + math.dist(a, b))
        self.progress = 0.0
        self.index = 0
        self.nearest_point: tuple[float, float] | None = None
        self.distance_to_path: float | None = None
        self.previous: tuple[float, float] | None = None
        self.sample: PoseSample | None = None
        self.matched = False
        self.lost = False
        self.lost_detail = ""

    def locate(self, point: tuple[float, float], *, window: float = TRACK_WINDOW_M) -> bool:
        if self.previous is not None and math.dist(self.previous, point) > window:
            self.lost = True
        self.previous = point
        if self.lost or not self.points:
            self.nearest_point = self.distance_to_path = None
            return False
        # Project onto the local polyline, not just its sampled vertices. A small
        # backward correction can match the occupied edge without rewinding the route.
        lo = max(0.0, self.progress - TRACK_WINDOW_M)
        hi = min(self.distance[-1], self.progress + window)
        first = max(0, bisect_right(self.distance, lo) - 1)
        stop = min(len(self.points) - 1, bisect_right(self.distance, hi))
        nearest_s, nearest_xy, nearest_d = self.distance[first], self.points[first], math.inf
        for i in range(first, stop):
            a, b = self.points[i], self.points[i + 1]
            start = self.distance[i]
            length = self.distance[i + 1] - start
            if length == 0.0:
                continue
            dx, dy = b[0] - a[0], b[1] - a[1]
            projection = ((point[0] - a[0]) * dx + (point[1] - a[1]) * dy) / length
            s = max(lo, start, min(hi, start + length, start + projection))
            fraction = (s - start) / length
            xy = a[0] + dx * fraction, a[1] + dy * fraction
            distance = math.dist(point, xy)
            if (distance, abs(s - self.progress)) < (nearest_d, abs(nearest_s - self.progress)):
                nearest_s, nearest_xy, nearest_d = s, xy, distance
        if not math.isfinite(nearest_d):
            nearest_d = math.dist(point, nearest_xy)
        self.nearest_point, self.distance_to_path = nearest_xy, nearest_d
        if nearest_d > TRACK_WINDOW_M:
            return False
        self.progress = max(self.progress, nearest_s)
        self.index = bisect_right(self.distance, self.progress) - 1
        return True

    def observe(self, sample: PoseSample, *, max_speed: float | None = 0.12) -> bool:
        prev = self.sample
        if sample == prev:
            return self.matched
        if prev is None:
            self.sample = sample
            self.matched = self.locate(sample.xy)
            return self.matched
        if sample.stamp_ns < prev.stamp_ns:
            self.lost = True
            self.lost_detail = "지도 위치 타임스탬프 역전"
            return False
        self.sample = sample
        step = math.dist(prev.xy, sample.xy)
        dt = (sample.stamp_ns - prev.stamp_ns) / 1e9
        window = TRACK_WINDOW_M
        odom_detail = "오도메트리 미수신"
        if prev.odom is not None and sample.odom is not None:
            dx = sample.odom[0] - prev.odom[0]
            dy = sample.odom[1] - prev.odom[1]
            ang = prev.yaw - prev.odom[2]
            c, s = math.cos(ang), math.sin(ang)
            odom_step = math.hypot(dx, dy)
            expected = (prev.xy[0] + dx * c - dy * s, prev.xy[1] + dx * s + dy * c)
            mismatch = math.dist(sample.xy, expected)
            odom_detail = f"오도메트리 {odom_step * 100:.1f}cm, 지도와 이동량 차이 {mismatch * 100:.1f}cm"
            if max_speed is not None and dt > 0:
                motion_limit = min(LOOKAHEAD_M, max_speed * dt + MAP_TOLERANCE_M)
                if step > TRACK_WINDOW_M and odom_step <= motion_limit and mismatch <= MAP_TOLERANCE_M:
                    window = max(TRACK_WINDOW_M, odom_step + MAP_TOLERANCE_M)
        self.matched = self.locate(sample.xy, window=window)
        if self.lost and not self.lost_detail:
            self.lost_detail = (
                f"지도 ({prev.xy[0]:.3f}, {prev.xy[1]:.3f}) → ({sample.xy[0]:.3f}, {sample.xy[1]:.3f}) "
                f"{step * 100:.1f}cm/{dt:.3f}s · {odom_detail}"
            )
        return self.matched

    def lookahead_poses(self, dist: float = LOOKAHEAD_M) -> list[tuple[float, float, float]]:
        end = bisect_right(self.distance, self.progress + dist)
        return self.poses[self.index:end]

    def remaining_poses(self) -> list[tuple[float, float, float]]:
        i = self.index
        rest = self.poses[i:]
        if len(rest) < 2 or self.progress == self.distance[i]:
            return rest
        a, b = rest[:2]
        fraction = (self.progress - self.distance[i]) / (self.distance[i + 1] - self.distance[i])
        yaw = a[2] + fraction * math.remainder(b[2] - a[2], math.tau)
        start = (a[0] + fraction * (b[0] - a[0]), a[1] + fraction * (b[1] - a[1]), yaw)
        return [start, *rest[1:]]


class ScanPathMonitor:
    """정적 벽(4cm)을 제외한 미등록 동적 장애물 및 라이다 수신/타임스탬프 지연(0.4s) 감시기."""

    def __init__(
        self,
        robot_id: int,
        footprint: list[tuple[float, float]],
        *,
        spin_check: bool = False,
        occ_map: OccupancyMap1cm | None = None,
        max_speed: float = 0.10,
        lookahead: float = LOOKAHEAD_M,
        fixtures: list[tuple[float, float, float]] | None = None,
    ):
        self.robot_id = robot_id
        self.spin_check = spin_check
        self.max_speed = max_speed
        self.lookahead = lookahead
        xs, ys = zip(*footprint)
        self.bounds = (min(xs), max(xs), min(ys), max(ys))
        self.radius = math.hypot(max(abs(min(xs)), abs(max(xs))), max(abs(min(ys)), abs(max(ys))))
        self.known = self._dilate_static(occ_map) if occ_map is not None else None
        # 026: 지도에 없는 고정 설비(충전 스테이션 V 팔). 이 원 안의 점이 차체 뒤쪽이면 전진 출발을 막지 않는다
        self.fixtures = list(fixtures or [])

        self.cursor: RouteCursor | None = None
        self.active_reverse = False
        self.scan_data: dict | None = None
        self.scan_rx_mono: float = -1e9
        self.scan_seq: int = 0
        self.last_eval_seq: int = -1
        self.clear_since_mono: float | None = None
        self.reason: str | None = "라이다 데이터 대기"
        self.trigger: str | None = None
        self.last_hit: str | None = None
        self.last_hit_xy = None   # 12-16 044: 마지막 장애물 점 (지도 x, y) — 비켜 가기 끝 판단용
        self.last_body_yaw: float | None = None
        self.map_match: tuple[int, int, float, int] | None = None
        self.latest_pose: PoseSample | None = None

    @staticmethod
    def _dilate_static(occ_map: OccupancyMap1cm):
        wall = occ_map.grid != 0
        r = max(1, int(math.ceil(MAP_TOLERANCE_M / occ_map.resolution)))
        padded = np.pad(wall, r, constant_values=True)
        grown = np.zeros_like(wall)
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if dx * dx + dy * dy <= r * r:
                    grown |= padded[r + dy:r + dy + wall.shape[0], r + dx:r + dx + wall.shape[1]]
        return grown, occ_map.resolution, occ_map.origin_x, occ_map.origin_y

    def track_path(self, poses: list[tuple[float, float, float]], *, reverse: bool = False) -> None:
        self.cursor = RouteCursor(poses)
        self.active_reverse = reverse
        self.last_eval_seq = -1
        self.last_body_yaw = None
        # 방금 받은 위치로 바로 맞춰 본다. 비워 두면 다음 TF 가 오기 전 감시에서 '위치 미확인'으로 멈춘다
        if self.latest_pose is not None:
            self.cursor.observe(self.latest_pose, max_speed=self.max_speed)

    def clear_tracking(self) -> None:
        self.cursor = None
        self.active_reverse = False
        self.last_eval_seq = -1
        self.clear_since_mono = None
        self.last_hit = None

    def update_pose(self, sample: PoseSample) -> bool:
        self.latest_pose = sample
        if self.cursor is None:
            return True
        return self.cursor.observe(sample, max_speed=self.max_speed)

    def receive_scan(
        self,
        *,
        stamp_ns: int,
        rx_mono: float,
        angle_min: float,
        angle_increment: float,
        range_min: float,
        range_max: float,
        ranges,
        capture_map_pose: tuple[float, float, float],
        sensor_offset_xy_yaw: tuple[float, float, float] = (-0.017, 0.0, math.pi),
    ) -> None:
        """스캔 촬영 시각(stamp_ns)의 지도 자세(capture_map_pose)와 함께 라이다 프레임을 등록한다."""
        if self.scan_data is not None and stamp_ns <= self.scan_data["stamp_ns"] and stamp_ns > 0:
            return
        self.scan_data = {
            "stamp_ns": int(stamp_ns),
            "angle_min": float(angle_min),
            "angle_increment": float(angle_increment),
            "range_min": float(range_min),
            "range_max": float(range_max),
            "ranges": np.asarray(ranges, dtype=float),
            "capture_map_pose": capture_map_pose,
            "sensor_offset": sensor_offset_xy_yaw,
        }
        self.scan_rx_mono = float(rx_mono)
        self.scan_seq += 1

    def _unknown_mask(self, mx: np.ndarray, my: np.ndarray) -> np.ndarray:
        grown, res, ox, oy = self.known
        col = np.floor((mx - ox) / res).astype(int)
        row = np.floor((my - oy) / res).astype(int)
        inside = (col >= 0) & (col < grown.shape[1]) & (row >= 0) & (row < grown.shape[0])
        keep = np.zeros(mx.shape, dtype=bool)
        keep[inside] = ~grown[row[inside], col[inside]]
        return keep

    def _project_scan(self, sc: dict) -> tuple[np.ndarray, np.ndarray]:
        ranges = sc["ranges"]
        usable = np.isfinite(ranges) & (ranges >= sc["range_min"]) & (ranges <= sc["range_max"])
        if not np.any(usable):
            raise RuntimeError("유효한 라이다 반사값 없음")
        idx = np.flatnonzero(usable)
        theta = sc["angle_min"] + idx * sc["angle_increment"]
        px, py = ranges[usable] * np.cos(theta), ranges[usable] * np.sin(theta)
        sx, sy, syaw = sc["sensor_offset"]
        cs, ss = math.cos(syaw), math.sin(syaw)
        bx = sx + cs * px - ss * py
        by = sy + ss * px + cs * py
        xmin, xmax, ymin, ymax = self.bounds
        own = (bx >= xmin) & (bx <= xmax) & (by >= ymin) & (by <= ymax)
        bx, by = bx[~own], by[~own]
        mx0, my0, myaw = sc["capture_map_pose"]
        cm, sm = math.cos(myaw), math.sin(myaw)
        return mx0 + cm * bx - sm * by, my0 + sm * bx + cm * by

    def _in_swept_path(self, mx: np.ndarray, my: np.ndarray, cur_pose: tuple[float, float, float]) -> bool:
        if self.known is not None:
            keep = self._unknown_mask(mx, my)
            mx, my = mx[keep], my[keep]
        if mx.size == 0:
            return False
        px0, py0, heading = cur_pose
        c, s = math.cos(heading), math.sin(heading)
        dx, dy = mx - px0, my - py0
        x, y = dx * c + dy * s, -dx * s + dy * c
        if self.fixtures:
            fixed = np.zeros(mx.shape, dtype=bool)
            for fx, fy, fr in self.fixtures:
                fixed |= (mx - fx) ** 2 + (my - fy) ** 2 <= fr * fr
            keep = ~(fixed & (x < 0.0))         # 전진만 감시하므로 뒤쪽 설비 점은 부딪힐 수 없다
            mx, my, x, y = mx[keep], my[keep], x[keep], y[keep]
            if mx.size == 0:
                return False
        xmin, xmax, ymin, ymax = self.bounds

        near_box = (
            (x >= xmin - LATERAL_MARGIN_M)
            & (x <= xmax + NEAR_FRONT_M)
            & (y >= ymin - LATERAL_MARGIN_M)
            & (y <= ymax + LATERAL_MARGIN_M)
        )
        if np.any(near_box):
            i = int(np.flatnonzero(near_box)[np.argmin(x[near_box] ** 2 + y[near_box] ** 2)])
            self.last_hit = f"차체 주변 · 앞 {x[i] * 100:+.1f}cm 옆 {y[i] * 100:+.1f}cm (지도 {mx[i]:.3f}, {my[i]:.3f})"
            self.last_hit_xy = (float(mx[i]), float(my[i]))
            return True

        look_poses = self.cursor.lookahead_poses(self.lookahead) if self.cursor else []
        rotating = False
        if look_poses:
            rotating = abs(math.remainder(look_poses[0][2] - heading, math.tau)) > math.radians(25.0)
        if self.last_body_yaw is not None:
            rotating = rotating or (abs(math.remainder(heading - self.last_body_yaw, math.tau)) > math.radians(2.0))
        self.last_body_yaw = heading

        if self.spin_check and rotating:
            circ = x * x + y * y <= (self.radius + LATERAL_MARGIN_M) ** 2
            if np.any(circ):
                i = int(np.flatnonzero(circ)[0])
                self.last_hit = f"회전 원 · 앞 {x[i] * 100:+.1f}cm 옆 {y[i] * 100:+.1f}cm"
                return True

        for tx, ty, tyaw in look_poses:
            bx0, by0 = mx - tx, my - ty
            ct, st = math.cos(tyaw), math.sin(tyaw)
            fwd, lat = bx0 * ct + by0 * st, -bx0 * st + by0 * ct
            swept = (
                (fwd >= xmin - LATERAL_MARGIN_M)
                & (fwd <= xmax + LATERAL_MARGIN_M)
                & (lat >= ymin - LATERAL_MARGIN_M)
                & (lat <= ymax + LATERAL_MARGIN_M)
            )
            if np.any(swept):
                i = int(np.flatnonzero(swept)[np.argmin(x[swept] ** 2 + y[swept] ** 2)])
                self.last_hit = f"진행 경로 · 앞 {x[i] * 100:+.1f}cm 옆 {y[i] * 100:+.1f}cm (지도 {mx[i]:.3f}, {my[i]:.3f})"
                self.last_hit_xy = (float(mx[i]), float(my[i]))
                return True
        return False

    def evaluate(self, now_mono: float, clock_now_ns: int) -> str | None:
        """현재 주행에 정지 사유가 있으면 사유 문자열을, 안전하면 None을 반환한다."""
        if self.cursor is None or self.active_reverse:
            return None
        if self.cursor.lost:
            self.clear_since_mono = None
            self.trigger, self.last_hit = "path_tracking", None
            return f"지도 위치 급변({self.cursor.lost_detail})"
        if self.scan_data is None or (now_mono - self.scan_rx_mono) > SCAN_TIMEOUT_S:
            self.clear_since_mono = None
            self.last_eval_seq = -1
            self.trigger, self.last_hit = "sensor", None
            return "라이다 수신 지연"
        if abs(clock_now_ns - self.scan_data["stamp_ns"]) > int(SCAN_TIMEOUT_S * 1e9):
            self.clear_since_mono = None
            self.last_eval_seq = -1
            self.trigger, self.last_hit = "sensor", None
            return "라이다 타임스탬프 지연"
        if self.latest_pose is None or not self.cursor.matched:
            self.clear_since_mono = None
            self.last_eval_seq = -1
            self.trigger, self.last_hit = "path_tracking", None
            return "현재 경로상의 위치 미확인"

        if self.last_eval_seq != self.scan_seq:
            try:
                mx, my = self._project_scan(self.scan_data)
                if self.known is not None and mx.size > 0:
                    grown, res, ox, oy = self.known
                    col = np.floor((mx - ox) / res).astype(int)
                    row = np.floor((my - oy) / res).astype(int)
                    inside = (col >= 0) & (col < grown.shape[1]) & (row >= 0) & (row < grown.shape[0])
                    hits = int(grown[row[inside], col[inside]].sum())
                    self.map_match = (hits, int(mx.size), self.scan_rx_mono, self.scan_seq)
                self.last_hit = self.last_hit_xy = None
                cur = (self.latest_pose.xy[0], self.latest_pose.xy[1], self.latest_pose.yaw)
                blocked = self._in_swept_path(mx, my, cur)
                self.reason = "진행 경로의 장애물 감지" if blocked else None
                self.trigger = "obstacle" if blocked else None
            except RuntimeError as exc:
                self.reason = str(exc)
                self.trigger, self.last_hit = "sensor", None
            self.last_eval_seq = self.scan_seq
            if self.reason:
                self.clear_since_mono = None
            elif self.clear_since_mono is None:
                self.clear_since_mono = now_mono

        return self.reason

    def ready_to_resume(self, now_mono: float, clock_now_ns: int) -> bool:
        reason = self.evaluate(now_mono, clock_now_ns)
        return (
            reason is None
            and self.clear_since_mono is not None
            and (now_mono - self.clear_since_mono) >= CLEAR_TIME_S
            and self.cursor is not None
            and not self.cursor.lost
        )

    def wall_agreement_ratio(self) -> float | None:
        if not self.map_match or self.map_match[1] == 0:
            return None
        return round(self.map_match[0] / self.map_match[1], 3)
