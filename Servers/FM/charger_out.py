"""035: FM_LINK=follow 충전 칸에서 나온 직후 첫 주행 (CA → 다음 노드).

충전 칸에서 곧게 나오면 CA 에서 바깥을 보고 선다. C2 · C3 · C4 는 CA 옆이 벽이라 다음 노드(N1 · R5 · R6) 쪽으로
제자리 회전도, 앞으로 호를 그리는 것도 바구니가 벽에 닿는다 (12-16 지도 검사, 검사/충전칸_출차_경로찾기_결과.txt).
그래서 세 단계로 간다:
  turn  CA 에서 조금 돌기 (지도로 확인한 방향, 보통 10 ~ 20°)
  rev   후진 호 + 직선으로 다음 노드까지 (FollowPathReverse). 경로점 방향 = 로봇이 바라보는 쪽 (026 과 같음)
  turn2 다음 노드(중앙통로, 회전 허용)에서 그다음 갈 쪽으로 돌기 → 나머지는 보통 FollowPath
ROS 없이 시험할 수 있게 계산 · 회전 명령만 둔다.
"""

from __future__ import annotations

import math


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def sweep_ok(fits, x, y, a, b, step_deg=2.0) -> bool:
    """제자리에서 a → b (짧은 쪽) 로 돌 때 몸이 지도에 다 들어가나"""
    if fits is None:
        return True
    d = wrap(b - a)
    n = max(1, int(abs(math.degrees(d)) / step_deg))
    return all(fits(x, y, a + d * k / n) for k in range(n + 1))


def _rev_arc(fits, x, y, h, goal, r, sgn, step=0.01, max_len=1.5):
    """(x, y, h) 에서 반지름 r 로 후진하며 돌다가 꼬리가 goal 을 향하면 곧게 goal 까지. 경로 [(x, y, 바라보는 방향)] 또는 None"""
    pts, L = [(x, y, h)], 0.0
    while True:
        face_goal = wrap(math.atan2(goal[1] - y, goal[0] - x) + math.pi)
        if abs(wrap(face_goal - h)) < 0.03:
            break
        if L >= max_len:
            return None
        h += sgn * step / r
        x -= step * math.cos(h)
        y -= step * math.sin(h)
        L += step
        if fits is not None and not fits(x, y, h):
            return None
        pts.append((x, y, h))
    d = math.hypot(goal[0] - x, goal[1] - y)
    n = max(1, int(d / 0.02))
    for k in range(1, n + 1):
        px, py = x + (goal[0] - x) * k / n, y + (goal[1] - y) * k / n
        if fits is not None and not fits(px, py, h):
            return None
        pts.append((px, py, h))
    return pts


def plan_exit(pose, goal, fits, radii=(0.08, 0.12, 0.18, 0.25), max_turn_deg=60, step_deg=5):
    """CA 에서 (조금 돌고) 후진으로 goal 까지 가는 계획. → dict(turn_to, path, arc_cm) 또는 None.
    도는 각이 작은 것 → 경로가 짧은 것 순으로 고름."""
    x, y, yaw = pose
    for k in range(0, max_turn_deg + 1, step_deg):
        found = []
        for d in ((0,) if k == 0 else (k, -k)):
            y0 = wrap(yaw + math.radians(d))
            if not sweep_ok(fits, x, y, yaw, y0):
                continue
            for r in radii:
                for sgn in (1, -1):
                    p = _rev_arc(fits, x, y, y0, goal, r, sgn)
                    if p:
                        found.append((len(p), y0, p))
        if found:
            n, y0, p = min(found, key=lambda f: f[0])
            return dict(turn_to=y0, path=p, turn_deg=round(math.degrees(wrap(y0 - yaw)), 1))
    return None


def forward_ok(fits, pose, goal, max_deg=20.0, step=0.02) -> bool:
    """041: 다음 노드가 거의 정면이고 (C1 → CA1 → N1) 곧게 가는 몸이 지도에 다 들어가면 True
    → 출차 3단계(돌기 · 후진 호 · 노드 회전) 없이 바로 그래프 FollowPath 로 간다."""
    x, y, yaw = pose
    d = math.hypot(goal[0] - x, goal[1] - y)
    if d < 1e-3:
        return True
    h = math.atan2(goal[1] - y, goal[0] - x)
    if abs(wrap(h - yaw)) > math.radians(max_deg):
        return False
    if not sweep_ok(fits, x, y, yaw, h):
        return False
    if fits is None:
        return True
    n = max(1, int(d / step))
    return all(fits(x + (goal[0] - x) * k / n, y + (goal[1] - y) * k / n, h) for k in range(n + 1))


def rotate_cmd(yaw, target, tol=math.radians(3.0), w_max=0.5, w_min=0.12):
    """제자리 회전 속도 (짧은 쪽). 다 돌았으면 None"""
    err = wrap(target - yaw)
    if abs(err) <= tol:
        return None
    return math.copysign(min(w_max, max(w_min, 1.5 * abs(err))), err)
