"""교통 관제: 노드 예약 · 구역 잠금(오프그래프/정지 중 고정 점유 포함) · 교착 처리."""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field

from navgraph import NavGraph


@dataclass
class Waiting:
    robot: int
    want: str          # 기다리는 노드 또는 'zone:<이름>'
    blocker: int
    reason: str = ""   # 대기 상세 이유 (통로 점유, 오프그래프 정차, 라이다 정지 등)
    order: bool = False


@dataclass
class TrafficManager:
    g: NavGraph
    enabled: bool = True
    node_holder: dict[str, int] = field(default_factory=dict)
    zone_holder: dict[str, set] = field(default_factory=dict)        # 구역 → 안에 있는 로봇들 (정원 g.zone_capacity, 기본 1)
    pinned_nodes: dict[int, set[str]] = field(default_factory=dict)  # 정지·취소·그래프밖 정차·후진대기 중 해제 금지 노드
    pinned_zones: dict[int, set[str]] = field(default_factory=dict)  # 정지·취소·그래프밖 정차·후진대기 중 해제 금지 구역
    pin_reasons: dict[int, str] = field(default_factory=dict)
    yield_to: dict[int, int] = field(default_factory=dict)
    retreating: dict[int, tuple[str, int]] = field(default_factory=dict)
    stats: dict[str, int] = field(default_factory=lambda: {"waits": 0, "deadlocks": 0, "replans": 0, "retreats": 0})

    # ---------- 고정 점유 (라이다 정지 · 취소 정차 · 그래프밖 호출 정차 · 후진 복귀) ----------
    def pin_occupation(self, rid: int, nodes: set[str] | list[str], zones: set[str] | list[str], reason: str = "") -> None:
        if not self.enabled:
            return
        ns = {n for n in nodes if n in self.g.nodes}
        zs = {z for z in zones if z}
        for n in ns:
            if self.node_holder.get(n) in (None, rid):
                self.node_holder[n] = rid
            if self.g.nodes[n].zone:
                zs.add(self.g.nodes[n].zone)
        for z in zs:
            self.zone_holder.setdefault(z, set()).add(rid)
        self.pinned_nodes[rid] = self.pinned_nodes.get(rid, set()) | ns
        self.pinned_zones[rid] = self.pinned_zones.get(rid, set()) | zs
        if reason:
            self.pin_reasons[rid] = reason

    def clear_pins(self, rid: int, keep_node: str | None = None, *, keep_path: list[str] | None = None) -> None:
        p_nodes = self.pinned_nodes.pop(rid, set())
        p_zones = self.pinned_zones.pop(rid, set())
        self.pin_reasons.pop(rid, None)
        keep = set(keep_path or ())
        if keep_node is not None:
            keep.add(keep_node)
        for n in p_nodes:
            if n not in keep and self.node_holder.get(n) == rid:
                del self.node_holder[n]
        keep_z = {self.g.nodes[n].zone for n in keep}
        if keep_path:
            keep_z.update(self.g.zone_of_edge(a, b) for a, b in zip(keep_path, keep_path[1:]))
        for z in p_zones:
            if z not in keep_z and z in self.zone_holder:
                self.zone_holder[z].discard(rid)

    def reserve_extension(self, rid: int, path: list[str], others_paths: dict[int, list[str]], nxt: str | None) -> Waiting | None:
        """Reserve the entire forward extension or leave the committed route's reservations intact."""
        nodes = dict(self.node_holder)
        zones = {z: set(holders) for z, holders in self.zone_holder.items()}
        yields = dict(self.yield_to)
        for i, (a, b) in enumerate(zip(path, path[1:])):
            following = path[i + 2] if i + 2 < len(path) else nxt
            wait = self.request(rid, a, b, others_paths, following)
            if wait is not None:
                self.node_holder, self.zone_holder, self.yield_to = nodes, zones, yields
                return wait
        return None

    def reserved_snapshot(self, rid: int) -> dict:
        nodes = sorted(n for n, h in self.node_holder.items() if h == rid)
        zones = sorted(z for z, inside in self.zone_holder.items() if rid in inside)
        return {"nodes": nodes, "zones": zones, "pin_reason": self.pin_reasons.get(rid)}

    def _blocker_reason(self, blocker: int, default_why: str) -> str:
        return self.pin_reasons.get(blocker) or default_why

    # ---------- 시작 · 도착 ----------
    def place(self, rid: int, node: str) -> None:
        self.node_holder[node] = rid
        z = self.g.nodes[node].zone
        if z:
            self.zone_holder.setdefault(z, set()).add(rid)

    def request(self, rid: int, frm: str, to: str, others_paths: dict[int, list[str]], nxt: str | None = None) -> Waiting | None:
        """frm → to 간선에 들어가도 되나? 되면 예약하고 None, 안 되면 무엇을 누구 때문에 기다리는지."""
        if not self.enabled:
            return None
        if nxt is not None:
            zn = self.g.nodes[nxt].zone
            if zn and zn != self.g.nodes[to].zone and zn != self.g.nodes[frm].zone:
                inside = self.zone_holder.get(zn, set())
                if rid not in inside and len(inside) >= self.g.zone_capacity.get(zn, 1):
                    blk = min(inside)
                    self.stats["waits"] += 1
                    return Waiting(rid, "zone:" + zn, blk, self._blocker_reason(blk, f"앞 구역({zn}) 점유 중"))
        h = self.node_holder.get(to)
        if h is not None and h != rid:
            self.stats["waits"] += 1
            return Waiting(rid, to, h, self._blocker_reason(h, f"노드({to}) 점유 중"))
        for d in self.g.adj[to]:
            if self.g.nodes[d].kind == "dock" and self.g.nodes[to].kind != "dock" and d not in self.g.no_shadow:
                hd = self.node_holder.get(d)
                if hd is not None and hd != rid:
                    self.stats["waits"] += 1
                    return Waiting(rid, to, hd, self._blocker_reason(hd, f"인접 도킹 칸({d}) 점유 중"))
        zones = {z for z in (self.g.zone_of_edge(frm, to), self.g.nodes[to].zone) if z}
        for z in zones:
            inside = self.zone_holder.get(z, set())
            if rid not in inside and len(inside) >= self.g.zone_capacity.get(z, 1):
                blk = min(inside)
                self.stats["waits"] += 1
                return Waiting(rid, "zone:" + z, blk, self._blocker_reason(blk, f"단일 통로 구역({z}) 점유 중"))
        y = self.yield_to.get(rid)
        if y is not None:
            if to in others_paths.get(y, []):
                self.stats["waits"] += 1
                return Waiting(rid, to, y, "교착 해소를 위해 상대 로봇 통과 양보 중")
            del self.yield_to[rid]
        self.node_holder[to] = rid
        for z in zones:
            self.zone_holder.setdefault(z, set()).add(rid)
        return None

    def arrive(self, rid: int, frm: str, to: str) -> None:
        if not self.enabled:
            return
        pinned_n = self.pinned_nodes.get(rid, set())
        pinned_z = self.pinned_zones.get(rid, set())
        if self.node_holder.get(frm) == rid and frm != to and frm not in pinned_n:
            del self.node_holder[frm]
        r = self.retreating.get(rid)
        if r and r[0] == to:
            self.yield_to[rid] = r[1]
            del self.retreating[rid]
        keep = {self.g.nodes[to].zone} | pinned_z
        for z, inside in self.zone_holder.items():
            if rid in inside and z not in keep:
                inside.discard(rid)

    def release_all(self, rid: int, keep_node: str) -> None:
        pinned_n = self.pinned_nodes.get(rid, set())
        pinned_z = self.pinned_zones.get(rid, set())
        for n, h in list(self.node_holder.items()):
            if h == rid and n != keep_node and n not in pinned_n:
                del self.node_holder[n]
        keep_z = ({self.g.nodes[keep_node].zone} if keep_node in self.g.nodes else set()) | pinned_z
        for z, inside in self.zone_holder.items():
            if rid in inside and z not in keep_z:
                inside.discard(rid)

    # ---------- 교착 ----------
    @staticmethod
    def find_cycle(waits: dict[int, Waiting]) -> list[int]:
        for start in waits:
            seen, cur = [], start
            while cur in waits and cur not in seen:
                seen.append(cur)
                cur = waits[cur].blocker
            if cur in seen:
                return seen[seen.index(cur):]
        return []

    WAIT_NODE_COST = 0.3
    OTHER_NODE_COST = 0.6
    INSIDE_COST = 1.0
    TIRED_COST = 1.0
    RANK_COST = 0.05

    def resolve(
        self,
        cycle: list[int],
        prio: dict[int, tuple],
        pos: dict[int, str],
        goals: dict[int, str],
        paths: dict[int, list[str]],
    ) -> tuple[int, list[str], str]:
        self.stats["deadlocks"] += 1
        order = sorted(cycle, key=lambda r: prio[r])
        best = None
        self.last_options = []
        for victim in cycle:
            prof = self.g.profile_of(victim)
            here, goal = pos[victim], goals[victim]
            held = {n for n, h in self.node_holder.items() if h != victim}
            held |= {
                n for n, nd in self.g.nodes.items()
                if nd.zone and victim not in self.zone_holder.get(nd.zone, set())
                and len(self.zone_holder.get(nd.zone, set())) >= self.g.zone_capacity.get(nd.zone, 1)
            }
            extra = (
                (self.INSIDE_COST if self.g.nodes[here].zone is not None else 0.0)
                + (self.TIRED_COST if prio[victim][0] < 0 else 0.0)
                + self.RANK_COST * (len(order) - 1 - order.index(victim))
            )
            alt = self.g.astar(here, goal, blocked=held, profile=prof)
            if alt and len(alt) > 1 and alt != paths.get(victim):
                c = self.g.path_length(alt) - self.g.path_length(paths.get(victim) or [here]) + extra
                self.last_options.append({"robot": victim, "how": "replan", "to": alt[-1], "cost": round(c, 2)})
                if best is None or c < best[0]:
                    best = (c, victim, alt, "replan", None)
            others = [r for r in cycle if r != victim]
            full = {n for r in others for n in self.g.astar(pos[r], goals[r], profile=self.g.profile_of(r))}
            near = {n for r, p in paths.items() if r != victim for n in p[:3]}
            for avoid, only_wait, cost0 in (
                (full, True, self.WAIT_NODE_COST),
                (full, False, self.OTHER_NODE_COST),
                (near, False, self.OTHER_NODE_COST + 0.5),
            ):
                if only_wait and not self.g.wait:
                    continue
                route = self._retreat_route(here, avoid, held, only_wait, prof)
                if route:
                    c = 2 * self.g.path_length(route) + cost0 + extra
                    self.last_options.append(
                        {"robot": victim, "how": "wait_node" if only_wait else "retreat", "to": route[-1], "cost": round(c, 2)}
                    )
                    if best is None or c < best[0]:
                        best = (c, victim, route, "retreat", others[0])
                    break
        if best is None:
            victim = max(cycle, key=lambda r: prio[r])
            return victim, [pos[victim]], "stay"
        _, victim, route, how, other = best
        self.yield_to.pop(victim, None)
        self.retreating.pop(victim, None)
        if how == "retreat":
            self.retreating[victim] = (route[-1], other)
            self.stats["retreats"] += 1
        else:
            self.stats["replans"] += 1
        self.last_cost = round(best[0], 2)
        return victim, route, how

    def _retreat_route(self, here: str, avoid: set[str], held: set[str], only_wait: bool, profile: str | None = None):
        q, prev, depth = deque([here]), {here: None}, {here: 0}
        while q:
            u = q.popleft()
            shadow_hit = self.g.nodes[u].kind == "dock" and bool(set(self.g.adj[u]) & avoid)
            if only_wait and (u not in self.g.wait or depth[u] > 4):
                pass
            elif (
                u != here
                and u not in avoid
                and u not in held
                and not shadow_hit
                and self.g.nodes[u].kind not in ("charger", "dock")
            ):
                route = [u]
                while prev[route[-1]] is not None:
                    route.append(prev[route[-1]])
                cand = route[::-1]
                if profile == "CARRIER_210" and any(not self.g.turn_allowed(a, b, c, profile) for a, b, c in zip(cand, cand[1:], cand[2:])):
                    pass
                else:
                    return cand
            for v in self.g.adj[u]:
                if not self.g.edge_allowed(u, v, profile):
                    continue
                if v in self.g.area and self.g.area[v] != self.g.area.get(here):
                    continue
                if v not in prev and v not in held:
                    prev[v] = u
                    depth[v] = depth[u] + 1
                    q.append(v)
        return None
