"""경로 그래프 + 최단 경로(A*)."""
from __future__ import annotations

import heapq
import itertools
import json
import math
import os
from dataclasses import dataclass, field
from pathlib import Path

TURN_MAX = math.radians(float(os.environ.get("FM_TURN_MAX_DEG", "120")))   # 032: 창고 · 재배지 안에서 허용하는 꺾임
# 032: 바구니형 로봇 번호 (= 네임스페이스 /mate2 · /mate4). 이 로봇만 창고 · 재배지 안에서 제자리 회전하지 않게
# U턴 · 급한 꺾임 · 못 지나는 꺾임(turns_032.json)을 경로에 넣지 않고, 모퉁이 노드에 세우지 않는다. 다른 로봇은 main 그대로.
# 바구니형이 바뀌면 FM_NO_ROTATE=2,4,5 처럼, 끄려면 FM_NO_ROTATE= (빈 값)
START_TURN = math.radians(float(os.environ.get("FM_START_TURN_DEG", "30")))   # 041: 선 자리에서 이 각도 넘게 꺾는 출발은 제자리 회전이 될 때만
NO_ROTATE = {int(x) for x in os.environ.get("FM_NO_ROTATE", "2,4").replace(" ", "").split(",") if x}
DEFAULT_GRAPH = Path(os.environ.get("FM_GRAPH") or Path(__file__).resolve().parent / "map/course_graph.json")   # FM_GRAPH = 다른 지도의 그래프 (예: 실제 코스)


@dataclass
class Node:
    id: str
    x: float
    y: float
    kind: str = "waypoint"          # waypoint | stop | charger | dock
    zone: str | None = None         # 한 번에 한 대만 들어가는 구역 (좁은 통로 · 문)


@dataclass
class NavGraph:
    nodes: dict[str, Node] = field(default_factory=dict)
    adj: dict[str, dict[str, float]] = field(default_factory=dict)
    edge_zone: dict[frozenset, str] = field(default_factory=dict)
    zone_capacity: dict[str, int] = field(default_factory=dict)      # 구역 → 한 번에 들어갈 수 있는 로봇 수 (없으면 1)
    wait: set = field(default_factory=set)                            # 대기 노드 (비켜 설 때 먼저 고름, 그래프 JSON wait_nodes)
    no_shadow: set = field(default_factory=set)                       # 그림자 없는 칸 (깊은 충전 칸: 들어가 있어도 앞 줄을 안 막음)
    area: dict = field(default_factory=dict)                          # 노드 → 일 있을 때만 들어가는 곳 (재배지 · 창고)
    free_zones: set = field(default_factory=set)                      # 비전 구역 (재배지 안): 노드 예약 없이 대수(정원)만 센다. 안에서는 로봇이 알아서 비켜 감 (12-10)

    near: dict = field(default_factory=dict)                         # 노드 → 가까운 노드들 (동시에 못 섬)
    across: dict = field(default_factory=dict)                       # 선반 칸 → 맞은편 칸들 (같은 접근 노드, 통로 반대쪽). 한쪽에 로봇이 있으면 다른 쪽 도킹은 기다림 (12-12 사용자 규칙 A)
    bad_turns: set = field(default_factory=set)                      # 032: (p, n, m) 못 지나는 꺾임 (map/turns_032.json)
    fit: object = None                                                # footprint.MapFit: 지나가는 노드 방향이 지도에 들어가는지 (없으면 검사 안 함)

    def turn_ok(self, p: str | None, n: str, m: str, yaw: float | None = None) -> bool:
        """032 (026 꺾임 제한): 회전 못 하는 바구니형은 창고 · 재배지(area) 안 노드에서 U턴 · 급한 꺾임(120° 넘게) 금지.
        중앙통로(area 밖) 노드에서는 제자리 회전 허용. 칸(dock)에 들고 나는 회전은 로봇 dock.py 가 함.
        p = 직전 노드 (없으면 yaw = 로봇이 보는 방향으로 판단)."""
        if n not in self.area or self.nodes[n].kind == "dock" or self.nodes[m].kind == "dock":
            return True
        if (p, n, m) in self.bad_turns:
            return False                                # 1cm 지도에서 바구니형이 못 지나는 꺾임 (check_turns.py)
        if p is not None:
            if m == p:
                return False
            if self.nodes[p].kind == "dock":
                return True
            came = math.atan2(self.nodes[n].y - self.nodes[p].y, self.nodes[n].x - self.nodes[p].x)
        elif yaw is not None:
            came = yaw
        else:
            return True
        go = math.atan2(self.nodes[m].y - self.nodes[n].y, self.nodes[m].x - self.nodes[n].x)
        return abs(math.remainder(go - came, math.tau)) <= TURN_MAX

    def start_turn_ok(self, n: str, m: str, yaw: float) -> bool:
        """041: 로봇이 n 에 서서 yaw 를 보고 있을 때 m 으로 출발할 수 있나.
        START_TURN 안이면 호로 출발 · 더 크면 n 에서 제자리 회전이 지도에 들어가야 함 (fit 없으면 허용)"""
        go = math.atan2(self.nodes[m].y - self.nodes[n].y, self.nodes[m].x - self.nodes[n].x)
        d = math.remainder(go - yaw, math.tau)
        if abs(d) <= START_TURN or self.fit is None or self.nodes[n].kind == "dock" or self.nodes[m].kind == "dock":
            return True
        if any(self.nodes[k].kind == "dock" for k in self.adj[n]):
            return True                                     # 충전 칸 · 선반 칸 접근 노드: 출차 3단계 · dock.py 가 방향을 잡음
        x, y = self.nodes[n].x, self.nodes[n].y
        k = max(1, int(abs(math.degrees(d)) / 3))
        return all(self.fit.fits(x, y, yaw + d * i / k) for i in range(k + 1))

    def is_free(self, nid: str) -> bool:
        return self.nodes[nid].zone in self.free_zones

    # ---------- 만들기 ----------
    def add_node(self, nid: str, x: float, y: float, kind: str = "waypoint", zone: str | None = None) -> None:
        self.nodes[nid] = Node(nid, x, y, kind, zone)
        self.adj.setdefault(nid, {})

    def add_edge(self, a: str, b: str, zone: str | None = None, oneway: bool = False) -> None:
        """간선 a – b. oneway=True 면 a → b 로만 (중앙 통로 2차선)"""
        d = self.dist(a, b)
        self.adj[a][b] = d
        if not oneway:
            self.adj[b][a] = d
        if zone:
            self.edge_zone[frozenset((a, b))] = zone

    def dist(self, a: str, b: str) -> float:
        na, nb = self.nodes[a], self.nodes[b]
        return math.hypot(na.x - nb.x, na.y - nb.y)

    def is_dock_edge(self, a: str, b: str) -> bool:
        """a → b 가 칸으로 들어가거나 나오는 한 칸인가 (Nav2 대신 직진 도킹)"""
        return self.nodes[a].kind == "dock" or self.nodes[b].kind == "dock"

    def zone_of_edge(self, a: str, b: str) -> str | None:
        return self.edge_zone.get(frozenset((a, b)))

    # ---------- 최단 경로 ----------
    def astar(self, start: str, goal: str, blocked: set[str] | None = None, penalty: dict[str, float] | None = None,
              ban: set | None = None, yaw: float | None = None, prev: str | None = None, no_rotate: bool = False) -> list[str]:
        """A*: 거리 + (선택) 막힌 노드 · 벌점. 휴리스틱 = 직선 거리라 항상 최단을 준다.

        blocked: 지나가면 안 되는 노드 (교착을 풀 때 다른 로봇이 잡은 노드)
        penalty: 노드마다 더하는 비용 (붐비는 곳 피하기)
        ban: 가면 안 되는 방향 간선 (u, v) (창고 도킹 방향, aisle.entry_bans)
        """
        if start == goal:
            return [start]
        blocked = (blocked or set()) - {start, goal}
        penalty = penalty or {}
        ok_area = {self.area.get(start), self.area.get(goal)}          # 재배지 · 창고: 목적지거나 지금 안에 있을 때만
        h = lambda n: self.dist(n, goal)
        s0 = (start, prev)                                              # 032: 상태 = (노드, 직전 노드) — 꺾임 제한용
        tie = itertools.count()
        openq = [(h(start), 0.0, 0, s0)]
        g = {s0: 0.0}
        came: dict = {}
        while openq:
            _, gc, _, s = heapq.heappop(openq)
            u, pu = s
            if u == goal:
                path = [u]
                while s != s0:
                    s = came[s]
                    path.append(s[0])
                return path[::-1]
            if gc > g.get(s, math.inf):
                continue
            for v, w in self.adj[u].items():
                if v in blocked or (v in self.area and self.area[v] not in ok_area) or (ban and (u, v) in ban):
                    continue
                if no_rotate and not self.turn_ok(pu, u, v, yaw if s == s0 else None):
                    continue
                if no_rotate and s == s0 and pu is None and yaw is not None and not self.start_turn_ok(u, v, yaw):
                    continue                                # 041: 선 자리에서 크게 꺾어야 하는데 제자리 회전도 안 됨 (12-16 mate2 MB → M1)
                sv = (v, u)
                ng = gc + w + penalty.get(v, 0.0)
                if ng < g.get(sv, math.inf):
                    g[sv] = ng
                    came[sv] = s
                    heapq.heappush(openq, (ng + h(v), ng, next(tie) + 1, sv))
        return []

    def path_length(self, path: list[str]) -> float:
        return sum(self.dist(a, b) for a, b in zip(path, path[1:]))

    def travel_cost(self, a: str, b: str) -> float:
        p = self.astar(a, b)
        return self.path_length(p) if p else math.inf

    def poses(self, path: list[str]) -> list[tuple[float, float, float]]:
        """노드 순서 → (x, y, yaw) 웨이포인트. yaw 는 다음 노드를 바라보는 방향 (Nav2 goal 용).
        모퉁이에서 그 방향으로 서면 몸(꼬리)이 벽에 닿으면 들어오던 방향으로 (12-11 EB: 북쪽을 보면 꼬리가 아래 벽에 닿아 Nav2 계획 실패)"""
        out = []
        for i, n in enumerate(path):
            nx, ny = self.nodes[n].x, self.nodes[n].y
            ref = path[i + 1] if i + 1 < len(path) else (path[i - 1] if i else n)
            rx, ry = self.nodes[ref].x, self.nodes[ref].y
            yaw = math.atan2(ry - ny, rx - nx) if i + 1 < len(path) else math.atan2(ny - ry, nx - rx)
            if i + 1 < len(path) and i and self.fit is not None and not self.fit.fits(nx, ny, yaw):
                p = self.nodes[path[i - 1]]
                came = math.atan2(ny - p.y, nx - p.x)
                if self.fit.fits(nx, ny, came):
                    yaw = came
            out.append((nx, ny, yaw))
        return out


# ---------- 테스트베드 그래프 읽기 ----------
ZONES = {
    # 테스트베드 구역 (한 번에 한 대)
    "aisle_1": [("T1", "AISLE_1"), ("AISLE_1", "B1")],
    "aisle_2": [("T2", "AISLE_2"), ("AISLE_2", "B2")],
    "aisle_3": [("T3", "AISLE_3"), ("AISLE_3", "B3")],
    "aisle_4": [("T4", "AISLE_4"), ("AISLE_4", "B4")],
    "wh_door": [("WH_OUT", "WH_IN")],
    "gh_north": [("GH_N_OUT", "GH_N_IN")],
    "gh_south": [("GH_S_OUT", "GH_S_IN")],
    "west_lane": [("O_NW", "O_W"), ("O_W", "O_SW")],
    "east_lane": [("O_NE", "O_E"), ("O_E", "O_SE"), ("O_SE", "O_S"), ("O_S", "R_S")],
}
WAREHOUSE = ["WH_IN", "WH_W", "WH_TOP", "WH_U1", "WH_U2", "WH_U3", "WH_U4", "WH_C1", "WH_C2", "WH_C3", "WH_E",
             "DK_R0", "DK_R1", "DK_R2", "DK_R3", "DK_R4", "DK_M1", "DK_M2", "DK_M3", "DK_M4", "DK_S1", "DK_S2", "DK_S3",
             "WH_LOAD_A", "WH_LOAD_1", "WH_LOAD_2", "WH_LOAD_3", "WH_LOAD_B"]
NODE_ZONE = {"AISLE_1": "aisle_1", "AISLE_2": "aisle_2", "AISLE_3": "aisle_3", "AISLE_4": "aisle_4",
             "O_W": "west_lane", "O_E": "east_lane", "O_SE": "east_lane", "O_S": "east_lane",
             # 창고는 출입구 하나짜리 막다른 공간 → 안에 동시에 2대까지만 (넘치면 서로 꽉 막힘)
             **{n: "warehouse" for n in WAREHOUSE}}
ZONE_CAPACITY = {"warehouse": 2}      # 나머지 구역은 1대


def load_testbed(path: str | Path = DEFAULT_GRAPH) -> tuple[NavGraph, dict]:
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    g = NavGraph()
    kinds = {l["id"]: ("charger" if "charger" in l["uses"] else "stop") for l in data["locations"] if not l["id"].startswith("P_")}
    kinds.update({n: "dock" for n in data.get("docks", [])})
    if "zones" in data:      # 그래프 JSON 의 zones 우선
        zd = data["zones"]
        zones = {z: [tuple(e) for e in v.get("edges", [])] for z, v in zd.items()}
        node_zone = {n: z for z, v in zd.items() for n in v.get("nodes", [])}
        g.zone_capacity = {z: int(v.get("capacity", 1)) for z, v in zd.items()}
        g.free_zones = {z for z, v in zd.items() if v.get("free")}
    else:
        zones, node_zone, g.zone_capacity = ZONES, NODE_ZONE, dict(ZONE_CAPACITY)
    for nid, (x, y) in data["nodes"].items():
        g.add_node(nid, x, y, kinds.get(nid, "waypoint"), node_zone.get(nid))
    ez = {frozenset(e): z for z, es in zones.items() for e in es}
    for a, b in data["edges"]:
        g.add_edge(a, b, ez.get(frozenset((a, b))))
    for a, b in data.get("oneway", []):
        g.add_edge(a, b, ez.get(frozenset((a, b))), oneway=True)
    g.wait = set(data.get("wait_nodes", []))
    g.no_shadow = set(data.get("no_shadow", []))
    g.near = {}                                     # 가까운 노드: 한쪽에 로봇이 서 있으면 다른 쪽에 못 섬 (몸이 겹침)
    for a, b in data.get("near", []):
        g.near.setdefault(a, set()).add(b)
        g.near.setdefault(b, set()).add(a)
    g.area = {n: a for a, ns in data.get("areas", {}).items() for n in ns}
    try:                                                # 032: check_turns.py 결과 (그래프 JSON 옆)
        tf = Path(path).with_name("turns_032.json")
        g.bad_turns = {tuple(x) for x in json.loads(tf.read_text()).get("excluded_turns", [])}
    except (OSError, ValueError, NameError):
        g.bad_turns = set()
    g.across = across_slots(g)
    return g, data


def across_slots(g: NavGraph) -> dict:
    """선반 칸(충전 칸 빼고)마다: 같은 접근 노드에 붙은 칸 중 통로 반대쪽(접근 노드 x 를 사이에 둔 쪽)에 있는 칸.
    맞은편에 로봇이 서 있으면 앞이 좁아 돌 자리가 없다 (12-12 가제보: E3 에서 3-3 앞코에 막혀 교착)"""
    out = {}
    for s, nd in g.nodes.items():
        if nd.kind != "dock" or s.startswith("C"):
            continue
        for a in g.adj[s]:
            ax = g.nodes[a].x
            for o in g.adj[a]:
                on = g.nodes[o]
                if o != s and on.kind == "dock" and not o.startswith("C") and (on.x - ax) * (nd.x - ax) < 0:
                    out.setdefault(s, set()).add(o)
    return out
