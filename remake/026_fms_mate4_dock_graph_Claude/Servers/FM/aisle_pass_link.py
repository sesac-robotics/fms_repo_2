"""FM 서버 ↔ 로봇 온보드 025 좁은길/선반 비켜 가기 연동기 (/mateN/aisle_pass/request · state).

016의 mate_aisle_pass_025.py 프로토콜과 100% 호환되며, FM의 비동기 루프(블로킹 없음)에 맞게 상태 머신으로 동작한다.
- 추가 메시지 패키지 불필요: std_msgs/String JSON 토픽 2개만 사용 (fms_repo_2 farmmate_msgs v5 무충돌)
- 그래프 주행(TO_STOP · TO_POINT · TO_CHARGER) 중 직선 통로(교차점 전 남은 거리 >= 60cm)에서 동적 장애물로 멈췄을 때만 활성
- 자유 좌표 호출(call_plan) 중에는 활성화하지 않음 (018 규칙)
"""
from __future__ import annotations

from bisect import bisect_left
from dataclasses import dataclass
import math
from uuid import uuid4

from rpp_replay import OccupancyMap1cm

READY_FOR_S = 1.0
AUTO_AFTER_S = 3.0
AUTO_TRIES = 2
STATE_TIMEOUT_S = 1.5
RUN_TIMEOUT_S = 75.0
MIN_AHEAD_M = 0.60
END_MARGIN_M = 0.05
REJOIN_LATERAL_M = 0.05
REJOIN_HEADING_RAD = math.radians(10.0)
STRAIGHT_TOL_RAD = math.radians(10.0)


@dataclass
class StraightSegment:
    start_idx: int
    end_idx: int
    origin_xy: tuple[float, float]
    yaw: float
    length_m: float
    end_along: float = 0.0

    def offsets(self, xy: tuple[float, float]) -> tuple[float, float]:
        dx, dy = xy[0] - self.origin_xy[0], xy[1] - self.origin_xy[1]
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return dx * c + dy * s, -dx * s + dy * c


def find_straight_ahead(
    poses: list[tuple[float, float, float]],
    distances: list[float],
    cur_idx: int,
    cur_pose: tuple[float, float, float],
) -> tuple[StraightSegment | None, float, str]:
    """현재 커서 위치에서 다음 코너(>10° 꺾임) 전까지의 직선 구간과 가용 여유 거리를 계산한다."""
    if cur_idx >= len(poses) - 1:
        return None, 0.0, "경로 끝점 도달"
    ref_yaw = poses[cur_idx][2]
    if abs(math.remainder(cur_pose[2] - ref_yaw, math.tau)) > REJOIN_HEADING_RAD:
        return None, 0.0, "직선 통로가 아니거나 차체 방향이 경로와 다름"

    start_i = cur_idx
    while start_i > 0 and abs(math.remainder(poses[start_i - 1][2] - ref_yaw, math.tau)) <= STRAIGHT_TOL_RAD:
        start_i -= 1
    end_i = cur_idx
    while end_i + 1 < len(poses) and abs(math.remainder(poses[end_i + 1][2] - ref_yaw, math.tau)) <= STRAIGHT_TOL_RAD:
        end_i += 1

    seg_len = distances[end_i] - distances[start_i]
    seg = StraightSegment(start_i, end_i, (poses[start_i][0], poses[start_i][1]), ref_yaw, seg_len)
    along, lat = seg.offsets((cur_pose[0], cur_pose[1]))
    if abs(lat) > REJOIN_LATERAL_M:
        return None, 0.0, f"경로 중심에서 {abs(lat) * 100:.1f}cm 벗어나 있음"
    end_along, _ = seg.offsets((poses[end_i][0], poses[end_i][1]))
    seg.end_along = end_along
    room = end_along - along - END_MARGIN_M
    if room < MIN_AHEAD_M:
        return None, room, f"다음 교차점까지 {max(0.0, room) * 100:.0f}cm뿐이라 비켜 갈 직선 거리(60cm) 부족"
    return seg, room, ""


class AislePassCoordinator:
    """단일 로봇의 온보드 025 비켜 가기 비동기 상태 머신."""

    def __init__(self, robot_id: int, auto: bool = False):
        self.robot_id = robot_id
        self.auto = auto
        self.phase: str = "IDLE"        # IDLE | PROBING | OFFERED | DRIVING | SETTLING | FAILED
        self.token: str | None = None
        self.request_payload: dict | None = None
        self.straight: StraightSegment | None = None
        self.room_m: float = 0.0
        self.ready_since: float | None = None
        self.started_at: float = 0.0
        self.settle_until: float = 0.0
        self.auto_tries: int = 0
        self.midway: bool = False
        self.status_text: str = ""
        self.remote_state: dict = {}
        self.remote_at: float = -1e9
        self.odom_samples: list[tuple[float, float, float]] = []

    def on_odom(self, now_mono: float, vx: float, vy: float, wz: float) -> None:
        self.odom_samples.append((now_mono, math.hypot(vx, vy), abs(wz)))
        if len(self.odom_samples) > 25:
            del self.odom_samples[:-25]

    def on_remote_state(self, now_mono: float, payload: dict) -> None:
        if isinstance(payload, dict):
            self.remote_state = payload
            self.remote_at = now_mono

    def is_stationary(self, now_mono: float) -> bool:
        recent = [s for s in self.odom_samples if now_mono - s[0] <= 0.35]
        if not recent:
            # odom 토픽이 별도로 안 들어오는 모의 환경에서는 정지 상태로 간주
            return len(self.odom_samples) == 0
        return len(recent) >= 2 and all(v <= 0.005 and w <= 0.05 for _, v, w in recent)

    def remote_fresh(self, now_mono: float) -> bool:
        return (now_mono - self.remote_at) < STATE_TIMEOUT_S

    def reset(self) -> None:
        self.phase = "IDLE"
        self.token = None
        self.request_payload = None
        self.straight = None
        self.room_m = 0.0
        self.ready_since = None
        self.status_text = ""

    def snapshot(self) -> dict | None:
        if self.phase == "IDLE":
            return None
        return {
            "phase": self.phase,
            "token": self.token,
            "room_m": round(self.room_m, 2),
            "text": self.status_text,
            "auto": self.auto,
            "remote_mode": self.remote_state.get("mode"),
            "moved_m": round(float(self.remote_state.get("moved", 0.0) or 0.0), 3),
        }

    def start_probe_if_eligible(
        self,
        now_mono: float,
        poses: list[tuple[float, float, float]],
        distances: list[float],
        cur_idx: int,
        cur_pose: tuple[float, float, float],
    ) -> tuple[bool, str]:
        if self.phase != "IDLE":
            return False, ""
        if not self.is_stationary(now_mono):
            return False, "차체 완전 정지 대기 중"
        seg, room, why = find_straight_ahead(poses, distances, cur_idx, cur_pose)
        if seg is None:
            self.status_text = why
            return False, why
        self.straight = seg
        self.room_m = room
        self.token = uuid4().hex
        self.phase = "PROBING"
        self.started_at = now_mono
        self.ready_since = None
        self.request_payload = {"token": self.token, "go": False, "max_m": 0.0}
        self.status_text = "온보드 025 출발 가능 여부 확인 중"
        return True, self.status_text

    def approve(self, now_mono: float, cur_pose: tuple[float, float, float], token: str | None = None) -> tuple[bool, str]:
        if self.phase not in ("OFFERED", "PROBING") or self.straight is None:
            return False, "현재 비켜 가기 허가 대기 상태가 아닙니다"
        if token and token != self.token:
            return False, "허가 토큰이 일치하지 않습니다"
        # 현재 자세 기준 남은 직선 여유 재계산
        along_now, _ = self.straight.offsets((cur_pose[0], cur_pose[1]))
        end_ref = self.straight.end_along if self.straight.end_along > 0.0 else self.straight.length_m
        room = end_ref - along_now - END_MARGIN_M
        if room <= 0.15:
            self.reset()
            return False, "교차점 앞 여유 거리가 부족해 비켜 가기를 취소했습니다"
        self.room_m = room
        self.token = uuid4().hex
        self.phase = "DRIVING"
        self.started_at = now_mono
        self.request_payload = {
            "token": self.token,
            "go": True,
            "max_m": round(min(room, 1.90), 3),
            "midway": self.midway,
        }
        self.status_text = f"온보드 025 비켜 가기 시작 (최대 {min(room, 1.90) * 100:.0f}cm)"
        return True, self.status_text

    def cancel(self) -> None:
        if self.token:
            self.request_payload = {"token": self.token, "go": False, "max_m": 0.0}
        self.reset()

    def step(
        self,
        now_mono: float,
        cur_pose: tuple[float, float, float],
        cursor,
        occ_map: OccupancyMap1cm | None,
        footprint: list[tuple[float, float]],
        padding: float = 0.005,
        obstacle_cleared: bool = False,
    ) -> tuple[str | None, list[tuple[float, float, float]] | None, str]:
        """주기적으로 상태를 갱신한다.
        반환: (이벤트: None | 'OFFERED' | 'AUTO_GO' | 'REJOIN_READY' | 'ABORTED', 재개 경로 poses | None, 메시지)"""
        if self.phase == "IDLE":
            return None, None, ""

        if self.phase in ("PROBING", "OFFERED"):
            if not self.midway and obstacle_cleared:
                self.reset()
                return None, None, "장애물 소멸 확인 · 일반 경로 재개로 복귀"
            if not self.remote_fresh(now_mono):
                self.ready_since = None
                if now_mono - self.started_at > 3.0:
                    self.status_text = "로봇 온보드 graph_pass(025) 응답 대기 중"
                return None, None, ""
            st = self.remote_state
            if st.get("token") != self.token or st.get("mode") != "PAUSED" or not st.get("ready"):
                self.ready_since = None
                self.phase = "PROBING"
                self.status_text = f"온보드 025 대기: {st.get('why') or '통로 확인 중'}"
                return None, None, ""

            if self.ready_since is None:
                self.ready_since = now_mono
            held = now_mono - self.ready_since
            if held < READY_FOR_S:
                return None, None, ""

            if self.auto and self.auto_tries < AUTO_TRIES:
                self.status_text = "온보드 025 통과 가능 · 자동 비켜 가기 준비 중"
                if held >= AUTO_AFTER_S:
                    self.auto_tries += 1
                    ok, msg = self.approve(now_mono, cur_pose)
                    return ("AUTO_GO" if ok else "ABORTED"), None, msg
                return None, None, ""

            if self.phase != "OFFERED":
                self.phase = "OFFERED"
                self.status_text = "온보드 025 통과 가능 · 주변 확인 후 [비켜 가기] 허가 가능"
                return "OFFERED", None, self.status_text
            return None, None, ""

        if self.phase == "DRIVING":
            if not self.remote_fresh(now_mono):
                self.request_payload = {"token": self.token, "go": False, "max_m": 0.0}
                self.phase = "FAILED"
                self.status_text = "비켜 가기 중 로봇 온보드 응답 끊김"
                return "ABORTED", None, self.status_text
            if now_mono - self.started_at > RUN_TIMEOUT_S:
                self.request_payload = {"token": self.token, "go": False, "max_m": 0.0}
                self.phase = "FAILED"
                self.status_text = "비켜 가기 제한 시간(75s) 초과"
                return "ABORTED", None, self.status_text

            st = self.remote_state
            if st.get("token") != self.token:
                if now_mono - self.started_at > 2.5:
                    self.request_payload = {"token": self.token, "go": False, "max_m": 0.0}
                    self.phase = "FAILED"
                    self.status_text = "로봇이 비켜 가기 허가 토큰을 수신하지 못함"
                    return "ABORTED", None, self.status_text
                return None, None, ""

            mode = st.get("mode")
            if mode in ("DRIVING", "WAITING"):
                sub = {"AVOID": "옆으로 비키는 중", "PASS": "장애물 옆 통과 중", "GO": "통로 중앙 복귀 중"}.get(
                    st.get("state"), "저속 주행 중"
                )
                self.status_text = f"비켜 가기 · {sub}" if mode == "DRIVING" else f"비켜 가기 일시 대기 · {st.get('why', '')}"
                return None, None, ""

            if mode == "DONE":
                self.request_payload = {"token": self.token, "go": False, "max_m": 0.0}
                self.phase = "SETTLING"
                self.settle_until = now_mono + 0.6
                self.status_text = "비켜 가기 완료 · 정차 및 지도 위치 확인 중"
                return None, None, ""

            if mode in ("STOPPED", "LIMIT", "TIMEOUT"):
                self.request_payload = {"token": self.token, "go": False, "max_m": 0.0}
                self.midway = True
                why = st.get("why") or mode
                self.phase = "FAILED"
                self.status_text = f"비켜 가기 중단 ({why})"
                return "ABORTED", None, self.status_text

            return None, None, ""

        if self.phase == "SETTLING":
            if now_mono < self.settle_until or not self.is_stationary(now_mono):
                return None, None, ""
            if self.straight is None or cursor is None:
                self.reset()
                return "ABORTED", None, "재합류 경로 커서 정보 없음"

            along, lateral = self.straight.offsets((cur_pose[0], cur_pose[1]))
            turn_err = abs(math.remainder(cur_pose[2] - self.straight.yaw, math.tau))
            if along < 0.05 or abs(lateral) > REJOIN_LATERAL_M or turn_err > REJOIN_HEADING_RAD:
                msg = f"비켜 간 뒤 위치가 그래프 직선에서 벗어남 (옆 {lateral * 100:+.1f}cm, 각도 {math.degrees(turn_err):.1f}°)"
                self.phase = "FAILED"
                self.status_text = msg
                return "ABORTED", None, msg

            target_s = cursor.distance[self.straight.start_idx] + along
            rejoin_idx = bisect_left(cursor.distance, target_s, self.straight.start_idx + 1, self.straight.end_idx + 1)
            if rejoin_idx > self.straight.end_idx or rejoin_idx >= len(cursor.poses):
                self.phase = "FAILED"
                self.status_text = "비켜 간 뒤 이어 갈 경로점을 찾지 못함"
                return "ABORTED", None, self.status_text

            rem_poses = [cur_pose, *cursor.poses[rejoin_idx:]]
            if occ_map is not None:
                try:
                    occ_map.check_static_poses(rem_poses[:3], footprint, padding=padding)
                except ValueError as exc:
                    self.phase = "FAILED"
                    self.status_text = f"재합류 구간 정적 외형 검사 실패: {exc}"
                    return "ABORTED", None, self.status_text

            cursor.index = rejoin_idx
            cursor.previous = (cur_pose[0], cur_pose[1])
            cursor.lost = False
            msg = f"온보드 025 비켜 가기 완료 · 옆 {lateral * 100:+.1f}cm, {math.degrees(turn_err):.1f}° · 경로점 {rejoin_idx}번 재합류"
            self.reset()
            return "REJOIN_READY", rem_poses, msg

        return None, None, ""
