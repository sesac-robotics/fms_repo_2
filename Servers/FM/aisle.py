"""창고 통로 규칙 (12-14 사용자: 통로는 두 대가 다녀야 하고, 칸에 도킹한 로봇이 있어도 깨지면 안 됨)

통로 폭 35 cm. 칸에 도킹한 로봇은 통로로 7.5 ~ 13.5 cm 나와 있고, 바구니 로봇이 제자리에서 돌면 지름 36 cm 를 쓴다.
  1. 비켜 지나가기: 지나가는 통로 노드 옆 칸에 로봇이 서 있으면 그 노드 경유점만 반대쪽으로 옮겨 보냄 (그래프 노드는 그대로)
     양쪽이 다 막혀 몸이 안 들어가면 못 지나감 → 기다리거나 다른 입구로
  2. 도킹 방향: 같은 줄 옆 칸(15 cm 옆)에 로봇이 있으면 그 반대쪽에서 접근 노드로 들어옴 → 바구니가 빈 쪽으로 돌고, 옆 로봇 앞을 지나지 않음
  3. 옆 칸이 도킹 · 나오는 중이면, 또는 양쪽 옆 칸이 다 차 있으면 도킹하러 들어가지 않고 기다림 (돌 자리가 없음)"""
from __future__ import annotations

import math

from footprint import FOOT, PAD

HALF_W = max(y for _, y in FOOT) + PAD          # 지나가는 로봇 반폭 0.061
CLEAR = 0.02                                     # 비켜 지나갈 때 서 있는 로봇과 띄울 거리
BAND = 0.13                                      # 지나가는 로봇(통로 방향) 앞뒤 반길이: 이 높이 안에 있는 서 있는 로봇 몸만 봄
MAX_SHIFT = 0.10                                 # 경유점을 옮기는 한도
ROW_DY = 0.20                                    # 같은 줄 옆 칸: x 가 같고 이 안 (칸 간격 14 ~ 15 cm)


def shelf_slots(g):
    return [s for s, n in g.nodes.items() if n.kind == "dock" and not s.startswith("C")]


def row_neighbors(g) -> dict[str, set]:
    """선반 칸 → 같은 줄 바로 옆 칸 (같은 선반, 위아래 한 칸)"""
    slots = shelf_slots(g)
    out = {}
    for s in slots:
        a = g.nodes[s]
        for o in slots:
            b = g.nodes[o]
            if o != s and abs(a.x - b.x) < 0.02 and abs(a.y - b.y) < ROW_DY:
                out.setdefault(s, set()).add(o)
    return out


def approaches(g, slot) -> list[str]:
    return [a for a in g.adj[slot] if g.nodes[a].kind != "dock"]


def entry_bans(g, slot, taken: set, nbrs: dict) -> set:
    """slot 에 도킹하러 갈 때 들어오면 안 되는 (앞 노드, 접근 노드).
    옆 칸 N 에 로봇이 있으면 N 쪽에서 접근 노드로 들어오지 않음. 양쪽 옆 칸이 다 차 있으면 금지 없음 (어차피 기다림 · 규칙 3)"""
    occ = [n for n in nbrs.get(slot, ()) if n in taken]
    sides = {math.copysign(1, g.nodes[n].y - g.nodes[slot].y) for n in occ}
    if not sides or len(sides) > 1:
        return set()
    side = sides.pop()
    bans = set()
    for a in approaches(g, slot):
        ay = g.nodes[a].y
        for u in g.adj[a]:
            if g.nodes[u].kind != "dock" and (g.nodes[u].y - ay) * side > 0.02:
                bans.add((u, a))
    return bans


def _corners(pose):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * a - s * b, y + s * a + c * b) for a, b in [(fx + math.copysign(PAD, fx), fy + math.copysign(PAD, fy)) for fx, fy in FOOT]]


def pass_x(node_xy, others: list, fit=None, yaw: float = -math.pi / 2):
    """통로 노드(x, y)를 지나갈 때 쓸 x. others = 서 있는 로봇 자세 [(x, y, yaw)].
    반환 (x, 막은 로봇 번호 또는 None). 몸이 못 들어가면 (None, 막은 로봇)"""
    x0, y0 = node_xy
    lo, hi, why_lo, why_hi = -math.inf, math.inf, None, None
    for rid, pose in others:
        pts = [(cx, cy) for cx, cy in _corners(pose) if abs(cy - y0) < BAND]
        if not pts:
            continue
        if pose[0] < x0:                                     # 서쪽에 서 있음 → 그 앞코 동쪽으로
            edge = max(cx for cx, _ in pts) + HALF_W + CLEAR
            if edge > lo:
                lo, why_lo = edge, rid
        else:
            edge = min(cx for cx, _ in pts) - HALF_W - CLEAR
            if edge < hi:
                hi, why_hi = edge, rid
    if lo > hi:
        return None, why_lo if why_lo is not None else why_hi
    x = min(max(x0, lo), hi)
    if abs(x - x0) > MAX_SHIFT:
        return None, why_lo if x > x0 else why_hi
    if fit is not None and x != x0 and not fit.fits(x, y0, yaw):
        return None, why_lo if x > x0 else why_hi
    return x, None
