"""경로 그래프 + 최단 경로(A*, 로봇 형상별 간선·회전 제약 지원)."""
from __future__ import annotations

import heapq
import json
import math
import os
from dataclasses import dataclass, field
from pathlib import Path

DEFAULT_GRAPH = Path(os.environ.get("FM_GRAPH") or Path(__file__).resolve().parent / "testbed_graph.json")
STRAIGHT_RAD = math.radians(20.0)
WIDE_NODE_CM = 20.0
HEADING_LIMIT_RAD = 0.80
MAX_BASKET_TURN_RAD = math.radians(115.0)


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
    zone_capacity: dict[str, int] = field(default_factory=dict)
    wait: set = field(default_factory=set)
    no_shadow: set = field(default_factory=set)
    area: dict = field(default_factory=dict)
    # 1cm 지도 및 형상별 확장 메타데이터
    profile_forbidden_edges: dict[str, set[frozenset]] = field(default_factory=dict)
    robot_profiles: dict[int, str] = field(default_factory=dict)
    robot_homes: dict[int, str] = field(default_factory=dict)
    home_yaw: dict[str, float] = field(default_factory=dict)
    clearance_cm: dict[str, float] = field(default_factory=dict)
    edge_clearance_cm: dict[tuple[str, str], float] = field(default_factory=dict)
    node_roles: dict[str, tuple[str, ...]] = field(default_factory=dict)
    validated_turns: dict[str, set[tuple[str, str, str]]] = field(default_factory=dict)
    excluded_turns: dict[str, set[tuple[str, str, str]]] = field(default_factory=dict)
    # 코너별 (반경, 진입 방향 정점 이동, 진출 방향 정점 이동) m. 없는 코너는 기본 반경을 쓴다
    turn_geometry: dict[str, dict[tuple[str, str, str], tuple[float, float, float]]] = field(default_factory=dict)
    reverse_park: dict[str, dict[str, dict]] = field(default_factory=dict)
    map_name: str = "testbed"
    map_meta: dict = field(default_factory=dict)

    # ---------- 만들기 ----------
    def add_node(self, nid: str, x: float, y: float, kind: str = "waypoint", zone: str | None = None) -> None:
        self.nodes[nid] = Node(nid, x, y, kind, zone)
        self.adj.setdefault(nid, {})

    def add_edge(self, a: str, b: str, zone: str | None = None, oneway: bool = False) -> None:
        """간선 a – b. oneway=True 면 a → b 로만."""
        d = self.dist(a, b)
        self.adj[a][b] = d
        if not oneway:
            self.adj[b][a] = d
        if zone:
            self.edge_zone[frozenset((a, b))] = zone

    def dist(self, a: str, b: str) -> float:
        na, nb = self.nodes[a], self.nodes[b]
        return math.hypot(na.x - nb.x, na.y - nb.y)

    def edge_heading(self, a: str, b: str) -> float:
        na, nb = self.nodes[a], self.nodes[b]
        return math.atan2(nb.y - na.y, nb.x - na.x)

    def turn_angle(self, p: str, n: str, m: str) -> float:
        return abs(math.remainder(self.edge_heading(n, m) - self.edge_heading(p, n), math.tau))

    def is_dock_edge(self, a: str, b: str) -> bool:
        return self.nodes[a].kind == "dock" or self.nodes[b].kind == "dock"

    def zone_of_edge(self, a: str, b: str) -> str | None:
        return self.edge_zone.get(frozenset((a, b)))

    def profile_of(self, rid: int | None) -> str:
        if rid is None:
            return "BASIC"
        return self.robot_profiles.get(rid, "CARRIER_210" if rid in (2, 4) else "BASIC")

    def edge_allowed(self, a: str, b: str, profile: str | None = None) -> bool:
        if b not in self.adj.get(a, {}):
            return False
        if not profile:
            return True
        return frozenset((a, b)) not in self.profile_forbidden_edges.get(profile, set())

    def turn_allowed(self, p: str, n: str, m: str, profile: str | None = None) -> bool:
        if not profile or profile == "BASIC":
            return True
        if m == p:
            return False
        if self.nodes[p].kind == "dock" or self.nodes[m].kind == "dock":
            return True                     # 026: 칸에 들어가고 나오는 회전은 로봇 dock.py 가 칸을 보며 한다
        triple = (p, n, m)
        if triple in self.excluded_turns.get(profile, set()):
            return False
        ang = self.turn_angle(p, n, m)
        if ang <= STRAIGHT_RAD:
            return True
        if ang > MAX_BASKET_TURN_RAD:
            return False
        if self.clearance_cm.get(n, 0.0) >= WIDE_NODE_CM:
            return True
        val = self.validated_turns.get(profile)
        return True if not val else (triple in val)

    # ---------- 최단 경로 ----------
    def astar(
        self,
        start: str,
        goal: str,
        blocked: set[str] | None = None,
        penalty: dict[str, float] | None = None,
        *,
        profile: str | None = None,
        heading: float | None = None,
        prev_node: str | None = None,
    ) -> list[str]:
        """A*: 거리 + (선택) 막힌 노드 · 벌점 · 로봇 형상별 간선/꺾임 제한."""
        if start not in self.nodes or goal not in self.nodes:
            return []
        if start == goal:
            return [start]
        blocked_set = (blocked or set()) - {start, goal}
        penalty = penalty or {}
        ok_area = {self.area.get(start), self.area.get(goal)}

        if profile == "CARRIER_210":
            path = self._astar_turn_safe(
                start, goal, blocked_set, penalty, ok_area, profile, heading=heading, prev_node=prev_node
            )
            if path or heading is None:
                return path
            # 제자리에서 방향이 크게 다른 경우는 상위 호출 계획기(후진 탈출)가 판단할 수 있도록 heading 완화 재시도 여부는 호출측에서 제어
            return []

        forb = self.profile_forbidden_edges.get(profile, set()) if profile else set()
        h = lambda n: self.dist(n, goal)
        openq = [(h(start), 0.0, start)]
        g = {start: 0.0}
        came: dict[str, str] = {}
        while openq:
            _, gc, u = heapq.heappop(openq)
            if u == goal:
                path = [u]
                while path[-1] != start:
                    path.append(came[path[-1]])
                return path[::-1]
            if gc > g.get(u, math.inf):
                continue
            for v, w in self.adj[u].items():
                if frozenset((u, v)) in forb:
                    continue
                if v in blocked_set or (v in self.area and self.area[v] not in ok_area):
                    continue
                ng = gc + w + penalty.get(v, 0.0)
                if ng < g.get(v, math.inf):
                    g[v] = ng
                    came[v] = u
                    heapq.heappush(openq, (ng + h(v), ng, v))
        return []

    def _astar_turn_safe(
        self,
        start: str,
        goal: str,
        blocked_set: set[str],
        penalty: dict[str, float],
        ok_area: set,
        profile: str,
        *,
        heading: float | None = None,
        prev_node: str | None = None,
    ) -> list[str]:
        forb = self.profile_forbidden_edges.get(profile, set())
        # 바구니형이 후진 주차 홈(MATE2_START)으로 들어갈 때는 전진 접근점(MATE2_PARK)까지만 전진 탐색한 뒤 후진 꼬리는 상위에서 처리 가능
        rp = self.reverse_park.get(profile, {}).get(goal)
        if rp and start != goal and start not in rp.get("reverse_nodes", []):
            approach = rp["approach_node"]
            fwd = self._astar_turn_safe(
                start, approach, blocked_set, penalty, ok_area | {self.area.get(approach)}, profile,
                heading=heading, prev_node=prev_node,
            )
            if fwd:
                tail = [n for n in rp["reverse_nodes"][1:] if n != fwd[-1]]
                return fwd + tail

        h = lambda n: self.dist(n, goal)
        st0 = (prev_node, start)
        openq: list[tuple[float, float, int, tuple[str | None, str], list[str]]] = [(h(start), 0.0, 0, st0, [start])]
        best: dict[tuple[str | None, str], float] = {st0: 0.0}
        seq = 0
        while openq:
            _, gc, _, (p, u), path = heapq.heappop(openq)
            if u == goal:
                return path
            if gc > best.get((p, u), math.inf):
                continue
            for v, w in self.adj[u].items():
                if frozenset((u, v)) in forb:
                    continue
                if v in blocked_set or (v in self.area and self.area[v] not in ok_area):
                    continue
                if p is None and heading is not None and self.nodes[u].kind != "dock":
                    dep = self.edge_heading(u, v)
                    if abs(math.remainder(dep - heading, math.tau)) > HEADING_LIMIT_RAD:
                        continue
                elif p is not None and not self.turn_allowed(p, u, v, profile):
                    continue
                # 좁은 간선(벽 여유 < 13cm)은 미세한 우회 시 넓은 중앙 통로를 선호하도록 소량 가중치 부여
                ec = self.edge_clearance_cm.get((u, v), 20.0)
                narrow_bias = 0.08 if ec < 13.0 else 0.0
                ng = gc + w + penalty.get(v, 0.0) + narrow_bias
                st = (u, v)
                if ng < best.get(st, math.inf):
                    best[st] = ng
                    seq += 1
                    heapq.heappush(openq, (ng + h(v), ng, seq, st, path + [v]))
        return []

    def path_length(self, path: list[str]) -> float:
        return sum(self.dist(a, b) for a, b in zip(path, path[1:]))

    def travel_cost(self, a: str, b: str, profile: str | None = None) -> float:
        p = self.astar(a, b, profile=profile)
        return self.path_length(p) if p else math.inf

    def poses(self, path: list[str]) -> list[tuple[float, float, float]]:
        """노드 순서 → (x, y, yaw) 웨이포인트. yaw 는 다음 노드를 바라보는 방향."""
        out = []
        for i, n in enumerate(path):
            nx, ny = self.nodes[n].x, self.nodes[n].y
            ref = path[i + 1] if i + 1 < len(path) else (path[i - 1] if i else n)
            rx, ry = self.nodes[ref].x, self.nodes[ref].y
            yaw = math.atan2(ry - ny, rx - nx) if i + 1 < len(path) else math.atan2(ny - ry, nx - rx)
            out.append((nx, ny, yaw))
        return out


# ---------- 테스트베드 기본 구역 (구 그래프 호환) ----------
ZONES = {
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
WAREHOUSE = [
    "WH_IN", "WH_W", "WH_TOP", "WH_U1", "WH_U2", "WH_U3", "WH_U4", "WH_C1", "WH_C2", "WH_C3", "WH_E",
    "DK_R0", "DK_R1", "DK_R2", "DK_R3", "DK_R4", "DK_M1", "DK_M2", "DK_M3", "DK_M4", "DK_S1", "DK_S2", "DK_S3",
    "WH_LOAD_A", "WH_LOAD_1", "WH_LOAD_2", "WH_LOAD_3", "WH_LOAD_B",
]
NODE_ZONE = {
    "AISLE_1": "aisle_1", "AISLE_2": "aisle_2", "AISLE_3": "aisle_3", "AISLE_4": "aisle_4",
    "O_W": "west_lane", "O_E": "east_lane", "O_SE": "east_lane", "O_S": "east_lane",
    **{n: "warehouse" for n in WAREHOUSE},
}
ZONE_CAPACITY = {"warehouse": 2}


def resolve_robot_homes(g: NavGraph, data: dict, ids: list[int], homes_env: str | None = None) -> dict[int, str]:
    """로봇 번호 → 시작/충전 홈 노드 결정 (FM_HOMES 환경변수 > course_graph.json robot_homes > PAD_{i})."""
    overrides: dict[int, str] = {}
    if homes_env:
        for item in homes_env.split(","):
            item = item.strip()
            if ":" in item:
                k, v = item.split(":", 1)
                overrides[int(k.strip())] = v.strip()
    from_data = {int(k): v for k, v in data.get("robot_homes", {}).items()}
    chargers = [l["id"] for l in data.get("locations", []) if "charger" in l.get("uses", [])]
    robots: dict[int, str] = {}
    for i in ids:
        cand = overrides.get(i) or from_data.get(i) or f"PAD_{i}"
        if cand not in g.nodes:
            cand = chargers[(i - 1) % len(chargers)] if chargers else next(iter(g.nodes))
        robots[i] = cand
    return robots


def load_testbed(path: str | Path = DEFAULT_GRAPH) -> tuple[NavGraph, dict]:
    p = Path(path)
    data = json.loads(p.read_text(encoding="utf-8"))
    g = NavGraph()
    g.map_name = str(data.get("map", p.stem))
    g.map_meta = dict(data.get("map_meta", {}))
    kinds = {
        l["id"]: ("charger" if "charger" in l.get("uses", []) else "stop")
        for l in data.get("locations", [])
        if not l["id"].startswith("P_")
    }
    kinds.update({n: "dock" for n in data.get("docks", [])})
    if "zones" in data:
        zd = data["zones"]
        zones = {z: [tuple(e) for e in v.get("edges", [])] for z, v in zd.items()}
        node_zone = {n: z for z, v in zd.items() for n in v.get("nodes", [])}
        g.zone_capacity = {z: int(v.get("capacity", 1)) for z, v in zd.items()}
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
    g.area = {n: a for a, ns in data.get("areas", {}).items() for n in ns}
    g.home_yaw = {k: float(v) for k, v in data.get("home_yaw", {}).items()}
    g.clearance_cm = {k: float(v) for k, v in data.get("clearance_cm", {}).items()}
    g.edge_clearance_cm = {
        tuple(k.split(":", 1)): float(v)
        for k, v in data.get("edge_clearance_cm", {}).items()
        if ":" in k
    }
    g.node_roles = {k: tuple(v) for k, v in data.get("node_roles", {}).items()}
    g.robot_homes = {int(k): str(v) for k, v in data.get("robot_homes", {}).items()}
    g.robot_profiles = {int(k): str(v) for k, v in data.get("robot_profiles", {}).items()}
    for pname, pcfg in data.get("profiles", {}).items():
        if not isinstance(pcfg, dict):
            continue
        g.profile_forbidden_edges[pname] = {frozenset(e) for e in pcfg.get("forbidden_edges", [])}
        if "validated_turns" in pcfg:
            g.validated_turns[pname] = {tuple(t) for t in pcfg["validated_turns"] if len(t) == 3}
        if "excluded_turns" in pcfg:
            g.excluded_turns[pname] = {tuple(t) for t in pcfg["excluded_turns"] if len(t) == 3}
        g.turn_geometry[pname] = {tuple(k.split(":")): tuple(v) for k, v in pcfg.get("turn_geometry", {}).items()}
        if "reverse_park" in pcfg:
            g.reverse_park[pname] = dict(pcfg["reverse_park"])
    return g, data
