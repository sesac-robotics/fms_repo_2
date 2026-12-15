"""좁은 통로 칸 도킹: 돌 자리가 모자랄 때 칸에서 비켜서기(차선 바꾸기) 계획 — numpy 만, ROS 없음 (2026-12-11)

배경 (12-11 mate4 2-3 run 3): Nav2·정렬은 맞게 섰지만 실제 칸막이가 지도보다 4cm 가까워
  칸 쪽 칸막이 끝 15cm / 반대쪽 19.5cm → 꼬리(반지름 17.5cm)를 칸 쪽으로 돌릴 자리 0.6cm → FAIL.
  통로와 나란히 선 채로는 앞뒤로만 움직일 수 있어 칸에서 멀어질 수 없었음.

비켜서기 = 3단계 (모두 dock.py 의 기존 감시를 그대로 받음)
  T1  제자리에서 angle(20°) 만큼 틀기 (머리 또는 꼬리가 칸 반대쪽을 향하게)
  GO  통로를 따라 L = Δ / sin(angle) 만큼 곧게 (앞 또는 뒤 — 넓은 쪽)  → 칸에서 Δ 만큼 멀어짐
  T2  다시 통로와 나란히
  그 뒤 dock.py 가 SLIDE 로 칸 정면에 다시 맞추고 ROTATE.

좌표 = dock.py body_points 와 같음: 라이다 원점, x = 바구니(뒤) 쪽, y = 그 왼쪽(반시계 +).
로봇 자세는 회전 중심(라이다 앞 rot_off) 의 (cx, cy, th). 처음 = (−rot_off, 0, 0). th 양수 = 반시계 (w > 0).
"""
import math
from dataclasses import dataclass, field

import numpy as np


@dataclass
class Geo:
    rot_off: float          # 회전 중심이 라이다보다 앞쪽(−x)으로 떨어진 거리 [m]
    front_len: float        # 라이다 → 로봇 앞 끝 [m]
    rear_len: float         # 라이다 → 바구니 뒤 끝 [m]
    hw_body: float = 0.055  # 몸체 반폭
    hw_rear: float = 0.040  # 바구니 반폭 (라이다 뒤 6cm 부터)


@dataclass
class LanePlan:
    delta: float            # 칸에서 멀어지는 거리 [m]
    u: float                # body y 로 옮길 거리 (부호 포함)
    a: int                  # 통로 따라 갈 쪽: +1 = 바구니(뒤) 쪽(후진), −1 = 앞쪽(전진)
    phi: float              # T1 에서 돌 각도 [rad, 반시계 +]
    length: float           # GO 거리 [m]
    clear: dict = field(default_factory=dict)   # 단계별 최소 여유 [m]

    def text(self):
        c = ' '.join(f'{k} {v * 100:.1f}' for k, v in self.clear.items())
        along = self.length * math.cos(self.phi)
        return (f'칸에서 {self.delta * 100:.1f}cm 비켜섬: {math.degrees(self.phi):+.0f}° 틀어 '
                f'{"뒤로" if self.a > 0 else "앞으로"} {self.length * 100:.1f}cm (통로 따라 {along * 100:.1f}cm, 여유 cm: {c})')


def fp_clear(px, py, cx, cy, th, g):
    """자세 (cx, cy, th) 의 로봇 몸(직사각형 + 좁은 바구니)에서 점들까지 최소 거리 [m] (안에 있으면 0).
    cx, cy, th 는 숫자 또는 같은 길이의 배열(자세 여러 개를 한 번에 — 라즈베리파이에서 빠르게)"""
    if len(px) == 0:
        return float('inf')
    cx, cy, th = np.atleast_1d(cx)[:, None], np.atleast_1d(cy)[:, None], np.atleast_1d(th)[:, None]
    c, s = np.cos(th), np.sin(th)
    dx, dy = px[None, :] - cx, py[None, :] - cy
    lx = c * dx + s * dy
    ly = -s * dx + c * dy
    x0 = g.rot_off - g.front_len
    x1 = g.rot_off + g.rear_len
    hw = np.where(lx > g.rot_off + 0.06, g.hw_rear, g.hw_body)
    ex = np.maximum(np.maximum(x0 - lx, lx - x1), 0.0)
    ey = np.maximum(np.abs(ly) - hw, 0.0)
    return float(np.hypot(ex, ey).min())


def rot_clear(px, py, cx, cy, th0, th1, g, step=math.radians(1.5)):
    """제자리에서 th0 → th1 로 돌 때 최소 여유"""
    n = max(2, int(abs(th1 - th0) / step) + 1)
    ths = np.linspace(th0, th1, n)
    return fp_clear(px, py, np.full(n, cx), np.full(n, cy), ths, g)


def line_clear(px, py, c0, c1, th, g, ahead=0.025, step=0.01):
    """방향 th 그대로 c0 → c1 로 곧게 갈 때 최소 여유. 끝에서 ahead 만큼 더 가 본 자리까지 (앞·뒤 길 감시 2cm)"""
    d = math.hypot(c1[0] - c0[0], c1[1] - c0[1])
    if d < 1e-6:
        return fp_clear(px, py, c0[0], c0[1], th, g)
    ux, uy = (c1[0] - c0[0]) / d, (c1[1] - c0[1]) / d
    n = max(2, int((d + ahead) / step) + 1)
    t = np.linspace(0.0, d + ahead, n)
    return fp_clear(px, py, c0[0] + ux * t, c0[1] + uy * t, np.full(n, th), g)


def plan(px, py, side, g, sweeps, max_shift=0.08, angles=(math.radians(20.0),), margin=0.02, now_clear=0.0,
         rot_min=0.008, line_min=0.012, step=0.005, angle=None):
    """비켜서기 계획.
    px, py: 라이다 점 (body 좌표). side: 칸이 body +y 쪽이면 +1, −y 쪽이면 −1.
    sweeps: 비켜선 뒤 칸 쪽으로 돌 후보 각도들 [rad, 부호 = 반시계 +] (dock.py _rot_best 와 같은 값).
    angles: 틀 각도 후보 [rad]. 클수록 통로를 따라 가는 거리(Δ/tanθ)가 짧음 (12-11 mate5 run 7: 20° 로 18cm 가서 옆 칸 지나침).
    반환 (LanePlan 또는 None, 이유 문자열).
    1) Δ 마다 마지막 회전 여유를 먼저 계산 (각도와 무관) → 2) 여유 ≥ margin 인 Δ 들 중에서 (Δ, 각도, 앞/뒤) 를
       통로를 따라 가는 거리가 짧은 순으로 움직임 검사 → 처음 되는 것. 그런 게 없으면 지금보다 0.4cm 이상 나아지는 것 중 가장 나은 것"""
    if angle is not None:
        angles = (angle,)
    px = np.asarray(px, dtype=np.float64)
    py = np.asarray(py, dtype=np.float64)
    near = np.hypot(px, py) < 0.6
    px, py = px[near], py[near]
    c0 = (-g.rot_off, 0.0)
    deltas = [float(d) for d in np.arange(step, max_shift + 1e-9, step)]
    final = {}
    for delta in deltas:
        c2 = (c0[0], c0[1] - side * delta)
        final[delta] = max(rot_clear(px, py, c2[0], c2[1], 0.0, sw, g) for sw in sweeps)
    good = [d for d in deltas if final[d] >= margin]
    if good:
        pool = good
    else:
        ok = [d for d in deltas if final[d] >= max(now_clear + 0.004, rot_min)]
        if not ok:
            best = max(final.values()) if final else 0.0
            return None, f'{max_shift * 100:.0f}cm 까지 비켜서도 회전 여유 {best * 100:.1f}cm 뿐'
        top = max(final[d] for d in ok)
        pool = [d for d in ok if final[d] >= top - 0.002]
    cands = sorted(((d / math.tan(a), d, a) for d in pool for a in angles), key=lambda t: (round(t[0], 3), t[1]))
    blocked = []
    # 먼저 움직이는 동안 여유 2cm 이상인 것 중 통로 따라 가는 거리가 짧은 것, 없으면 최소 여유(rot_min · line_min)까지
    for r_min, l_min in ((max(rot_min, 0.02), max(line_min, 0.02)), (rot_min, line_min)):
        p = _first(px, py, g, cands, side, final, c0, r_min, l_min, blocked)
        if p is not None:
            return p, ''
    why = f'비킬 거리 {pool[0] * 100:.1f}~{pool[-1] * 100:.1f}cm 는 회전 여유가 되지만 움직일 길이 막힘'
    if blocked:
        why += ' (' + ', '.join(blocked[:3]) + ')'
    return None, why


def _first(px, py, g, cands, side, final, c0, rot_min, line_min, blocked):
    for along, delta, ang in cands:
        u = -side * delta
        su = 1.0 if u > 0 else -1.0
        L = delta / math.sin(ang)
        for a in (1, -1):
            phi = a * su * ang
            cl = {}
            cl['틀기'] = rot_clear(px, py, c0[0], c0[1], 0.0, phi, g)
            if cl['틀기'] < rot_min:
                blocked.append(f'{math.degrees(ang):.0f}° 틀기 {cl["틀기"] * 100:.1f}')
                continue
            c1 = (c0[0] + a * L * math.cos(phi), c0[1] + a * L * math.sin(phi))
            cl['비스듬히'] = line_clear(px, py, c0, c1, phi, g)
            if cl['비스듬히'] < line_min:
                continue
            cl['되돌리기'] = rot_clear(px, py, c1[0], c1[1], phi, 0.0, g)
            if cl['되돌리기'] < rot_min:
                continue
            c2 = (c0[0], c0[1] + u)
            cl['칸 정면으로'] = line_clear(px, py, c1, c2, 0.0, g)
            if cl['칸 정면으로'] < line_min:
                continue
            cl['회전'] = final[delta]
            return LanePlan(float(delta), float(u), a, float(phi), float(L), cl)
    return None


def _score(p):
    """마지막 회전 여유가 크고, 그다음 움직이는 동안 여유가 큰 것"""
    return (round(min(p.clear['회전'], 0.03), 3), min(p.clear.values()))
