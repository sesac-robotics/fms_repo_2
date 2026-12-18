#!/usr/bin/env python3
"""
후면 도킹 제어 법칙 (ROS 없음 — 노드와 시뮬레이션이 같이 씀). V·선반 공통 (2026-11-27 vdock_ctrl.py에서 옮김)
기본값은 V 도킹 기준. 선반 기본값은 dock_targets.py 의 SHELF 묶음.

'가상 로봇' 좌표: 라이다 +x(= 로봇 뒤)를 앞으로 보는 로봇.
  가상 전진 속도 v' = −(cmd linear.x), 회전 w 는 그대로(반시계 +).
입력(vdock_core / sdock_core 결과, 보정 후):
  dist [m], lat [m] (+ = 로봇이 축보다 로봇 기준 왼쪽), yaw [rad] (V 안쪽 방향 − 가상 진행 방향)
"""
import math
from dataclasses import dataclass


@dataclass
class CtrlParams:
    v_max: float = 0.03          # 가상 전진(실제 후진) 최대 속도 m/s
    v_min: float = 0.012
    v_final: float = 0.015       # V 안쪽 마지막 구간 속도
    w_max: float = 0.5           # rad/s
    k_w: float = 1.5             # 방향 오차 → 회전 이득
    look: float = 0.08           # 축 위 앞쪽 몇 m 지점을 겨냥할지 (시뮬레이션으로 정함)
    rot_first_deg: float = 25.0  # 방향 오차가 이보다 크면 먼저 제자리 회전
    rot_done_deg: float = 8.0
    d_gate: float = 0.33         # 이 거리(꼭짓점까지)부터 V 안 → 정렬 상태 검사 (V2: 입구 12.7 + 바구니 16 + 여유 4)
    gate_lat: float = 0.03       # 게이트 통과 조건
    gate_yaw_deg: float = 6.0
    d_backoff: float = 0.50      # 게이트 실패 시 이 거리까지 빠져나와 재시도
    max_retry: int = 2
    d_stop: float = 0.197        # 라이다-꼭짓점 이 거리 이하면 도착 (V2+바구니: 접촉 실측 19.0cm)
    final_k_w: float = 1.0       # FINAL 회전 이득
    final_look: float = 0.08     # FINAL 에서도 옆 오차 보정 (2026-11-25: 방향만 잡으면 옆 1cm 남음)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def aligned_only_guard(state, linear=0.0, angular=0.0):
    """Already-aligned charger handoff permits rear approach/final motion only."""
    if state not in ('APPROACH', 'FINAL'):
        return f'정렬된 도킹 인계에서 {state} 동작을 허용하지 않음'
    if not math.isfinite(linear) or not math.isfinite(angular):
        return '도킹 속도 명령이 유효하지 않음'
    if linear > 1e-6:
        return '정렬된 도킹 인계에서 전진 재시도하지 않음'
    if abs(linear) <= 1e-6 and abs(angular) > 1e-6:
        return '정렬된 도킹 인계에서 제자리 회전하지 않음'
    return None


def steer(dist, lat, yaw, c: CtrlParams):
    """축 위 look 앞 지점을 향하도록 하는 방향 오차(rad)"""
    return wrap(yaw + math.atan2(lat, c.look))


def approach_cmd(dist, lat, yaw, c: CtrlParams):
    """APPROACH 상태의 (v_virtual, w)"""
    e = steer(dist, lat, yaw, c)
    w = max(-c.w_max, min(c.w_max, c.k_w * e))
    # 방향이 많이 틀어져 있으면 천천히
    v = c.v_max * max(0.0, math.cos(e)) ** 2
    # 게이트에 가까워지면 감속
    v = min(v, max(c.v_min, 0.5 * (dist - c.d_stop)))
    return max(c.v_min, v), w


def final_cmd(dist, lat, yaw, c: CtrlParams):
    """FINAL 상태의 (v_virtual, w): 천천히, 옆 오차와 방향을 같이 약하게 보정"""
    e = wrap(yaw + math.atan2(lat, c.final_look))
    w = max(-0.3, min(0.3, c.final_k_w * e))
    return c.v_final, w
