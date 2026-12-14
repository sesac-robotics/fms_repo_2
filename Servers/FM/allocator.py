"""작업 할당: 기다리는 작업을 쉬는 로봇에게 (fifo · greedy · hungarian). 자세한 것은 README.md"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from navgraph import NavGraph

PRIORITY = {"follow": 0, "load": 1, "patrol": 2}          # 작을수록 먼저
PRIORITY_BONUS = {"follow": 3.0, "load": 1.5, "patrol": 0.0}   # m 단위로 비용에서 빼 줌
DRAIN_PER_M = 0.5         # 배터리 % / m (가정값. 실제 Pinky 로 재서 바꿀 것)
RESERVE = 10.0            # [12-09 AI 시험 동안만 30 → 10, 끝나면 30 으로 되돌림] 작업 끝나고 충전소 도착 때 남아야 하는 % (상태도의 30%)


@dataclass
class RobotView:
    id: int
    node: str
    battery: float
    charger: str
    free: bool = True


@dataclass
class TaskView:
    id: int
    type: str
    stops: list[str]                  # 들를 노드 순서 (상하차 지점, 순찰 포인트, 호출 위치)
    requested_at: float = 0.0
    route_len: float = field(default=0.0)


def task_route_len(g: NavGraph, t: TaskView) -> float:
    return sum(g.travel_cost(a, b) for a, b in zip(t.stops, t.stops[1:]))


def cost(g: NavGraph, r: RobotView, t: TaskView, use_priority: bool = True) -> float:
    to_first = g.travel_cost(r.node, t.stops[0])
    work = t.route_len or task_route_len(g, t)
    back = g.travel_cost(t.stops[-1], r.charger)
    need = (to_first + work + back) * DRAIN_PER_M + RESERVE
    if r.battery < need:
        return math.inf
    return to_first - (PRIORITY_BONUS[t.type] if use_priority else 0.0)


def _matrix(g, robots, tasks):
    return [[cost(g, r, t) for t in tasks] for r in robots]


def allocate(g: NavGraph, robots: list[RobotView], tasks: list[TaskView], method: str = "hungarian") -> dict[int, int]:
    """쉬는 로봇과 대기 작업 → {task_id: robot_id}. 남는 작업은 다음 기회(큐)로."""
    robots = [r for r in robots if r.free]
    if not robots or not tasks:
        return {}
    for t in tasks:
        t.route_len = t.route_len or task_route_len(g, t)
    if method == "fifo":
        out, left = {}, list(robots)
        for t in sorted(tasks, key=lambda t: (PRIORITY[t.type], t.requested_at)):
            best = min(left, key=lambda r: cost(g, r, t), default=None)
            if best is not None and cost(g, best, t) < math.inf:
                out[t.id] = best.id
                left.remove(best)
        return out
    C = _matrix(g, robots, tasks)
    if method == "greedy":
        pairs = sorted(((C[i][j], i, j) for i in range(len(robots)) for j in range(len(tasks))), key=lambda p: p[0])
        used_r, used_t, out = set(), set(), {}
        for c, i, j in pairs:
            if c == math.inf or i in used_r or j in used_t:
                continue
            out[tasks[j].id] = robots[i].id
            used_r.add(i)
            used_t.add(j)
        return out
    if method == "hungarian":
        from scipy.optimize import linear_sum_assignment
        big = 1e6
        M = [[c if c < math.inf else big for c in row] for row in C]
        ri, ti = linear_sum_assignment(M)
        return {tasks[j].id: robots[i].id for i, j in zip(ri, ti) if M[i][j] < big}
    raise ValueError(method)


def total_cost(g: NavGraph, robots: list[RobotView], tasks: list[TaskView], assign: dict[int, int]) -> float:
    rb = {r.id: r for r in robots}
    tk = {t.id: t for t in tasks}
    return sum(g.travel_cost(rb[r].node, tk[t].stops[0]) for t, r in assign.items())
