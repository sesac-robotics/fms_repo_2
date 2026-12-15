"""교통 관제: 노드 예약 · 구역 잠금 · 교착 처리. 규칙은 README.md"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field

from navgraph import NavGraph


@dataclass
class Waiting:
    robot: int
    want: str          # 기다리는 노드 또는 'zone:<이름>'
    blocker: int


@dataclass
class TrafficManager:
    g: NavGraph
    enabled: bool = True
    node_holder: dict[str, int] = field(default_factory=dict)
    zone_holder: dict[str, set] = field(default_factory=dict)        # 구역 → 안에 있는 로봇들 (정원 g.zone_capacity, 기본 1)
    yield_to: dict[int, int] = field(default_factory=dict)     # 비켜 선 로봇 → 지나가길 기다리는 상대
    retreating: dict[int, tuple[str, int]] = field(default_factory=dict)   # 비켜 서러 가는 중: 로봇 → (대기 지점, 상대)
    stats: dict[str, int] = field(default_factory=lambda: {"waits": 0, "deadlocks": 0, "replans": 0, "retreats": 0})

    # ---------- 시작 · 도착 ----------
    def place(self, rid: int, node: str) -> None:
        if not self.g.is_free(node):                   # 비전 구역 노드는 잡지 않음 (대수만)
            self.node_holder[node] = rid
        z = self.g.nodes[node].zone
        if z:
            self.zone_holder.setdefault(z, set()).add(rid)

    def request(self, rid: int, frm: str, to: str, others_paths: dict[int, list[str]], nxt: str | None = None) -> Waiting | None:
        """frm → to 간선에 들어가도 되나? 되면 예약하고 None, 안 되면 무엇을 누구 때문에 기다리는지.

        nxt: to 다음 노드. 그 노드가 꽉 찬 구역(예: 창고)이면 to(입구 앞)에 들어가기 전부터 기다린다
             → 입구 앞을 막지 않아 안에서 나오는 로봇이 나올 수 있다 ('나가는 로봇 먼저')."""
        if not self.enabled:
            return None
        if nxt is not None:
            zn = self.g.nodes[nxt].zone
            if zn and zn != self.g.nodes[to].zone and zn != self.g.nodes[frm].zone:
                inside = self.zone_holder.get(zn, set())
                if rid not in inside and len(inside) >= self.g.zone_capacity.get(zn, 1):
                    return Waiting(rid, "zone:" + zn, min(inside))
        for slot in (to, nxt):                         # 규칙 A: 도킹할 칸의 맞은편 칸에 로봇이 있으면 접근 노드에 들어가기 전부터 기다림 (12-12)
            for o in self.g.across.get(slot, ()) if slot is not None else ():
                ho = self.node_holder.get(o)
                if ho is not None and ho != rid:
                    return Waiting(rid, to, ho)
        free = self.g.is_free(to)                      # 비전 구역 (재배지 안): 노드 예약 없이 구역 정원만 본다
        h = self.node_holder.get(to) if not free or nxt is None else None   # 비전 구역: 거기서 설 거면(목적지) 서 있는 로봇이 있나만 봄
        if h is not None and h != rid:
            return Waiting(rid, to, h)
        for d in self.g.near.get(to, ()):                                # 가까운 노드에 다른 로봇이 있으면 몸이 겹침
            hd = self.node_holder.get(d)
            if hd is not None and hd != rid:
                return Waiting(rid, to, hd)
        if nxt is not None and nxt in self.g.near.get(to, ()) and not self.g.is_free(nxt):
            # 다음 노드 미리 보기 (12-14): 들어갈 노드가 다음 노드 바로 옆(가까운 노드)인데 다음 노드가 다른 로봇 때문에 막혀 있으면
            # 들어가지 않고 앞 노드에서 기다림 → 들어가서 서로 막는 교착 · 되돌아가기 없음 (t2: R2 에서 대기, G1 에 들어가 T1 을 막지 않음)
            for d in [nxt, *self.g.near.get(nxt, ())]:
                hd = self.node_holder.get(d) if d not in (to, frm) else None
                if hd is not None and hd != rid:
                    return Waiting(rid, to, hd)
        for d in ([] if free else self.g.adj[to]):                       # 칸 그림자: to 앞 칸에 다른 로봇이 서 있으면 to 도 막힘
            if self.g.nodes[d].kind == "dock" and self.g.nodes[to].kind != "dock" and d not in self.g.no_shadow:
                hd = self.node_holder.get(d)
                if hd is not None and hd != rid:
                    return Waiting(rid, to, hd)
        zones = {z for z in (self.g.zone_of_edge(frm, to), self.g.nodes[to].zone) if z}
        for z in zones:
            inside = self.zone_holder.get(z, set())
            if rid not in inside and len(inside) >= self.g.zone_capacity.get(z, 1):
                return Waiting(rid, "zone:" + z, min(inside))
        y = self.yield_to.get(rid)                     # 비켜 선 로봇은 상대가 지나갈 때까지 상대 길에 안 들어감
        if y is not None:
            their = others_paths.get(y, [])
            # 상대 길의 노드, 또는 상대 길이 지나갈 한 대 구역(붙은 노드 묶음 등)이면 아직 안 들어감 (12-10: 묶음 구역에서 비켰다 다시 막는 반복)
            if to in their or (self.g.nodes[to].zone is not None and self.g.nodes[to].zone in {self.g.nodes[n].zone for n in their}) \
                    or any(n in their for n in self.g.near.get(to, ())):     # 상대 길의 가까운 노드도 (거기 서면 상대가 못 지나감)
                return Waiting(rid, to, y)
            del self.yield_to[rid]
        if not free or nxt is None:                    # 비전 구역도 거기서 설 자리(목적지)는 미리 잡아 둠
            self.node_holder[to] = rid
        for z in zones:
            self.zone_holder.setdefault(z, set()).add(rid)
        return None

    def arrive(self, rid: int, frm: str, to: str) -> None:
        if not self.enabled:
            return
        if self.node_holder.get(frm) == rid:
            del self.node_holder[frm]
        r = self.retreating.get(rid)
        if r and r[0] == to:                           # 대기 지점에 도착한 뒤부터 상대에게 양보
            self.yield_to[rid] = r[1]
            del self.retreating[rid]
        keep = {self.g.nodes[to].zone}
        for z, inside in self.zone_holder.items():
            if rid in inside and z not in keep:
                inside.discard(rid)

    def release_all(self, rid: int, keep_node: str) -> None:
        for n, h in list(self.node_holder.items()):
            if h == rid and n != keep_node:
                del self.node_holder[n]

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

    # 교착 풀기 비용 (m): 가장 싼 (로봇, 방법) 하나를 고른다
    WAIT_NODE_COST = 0.3      # 대기 노드로 비켜 서기: 갔다 오는 거리 + 이만큼 (멈췄다 가는 시간)
    OTHER_NODE_COST = 0.6     # 대기 노드가 아닌 빈 노드로 비켜 서기 (다니는 길 옆이라 덜 좋음)
    INSIDE_COST = 1.0         # 구역(좁은 길 · 창고) 안 로봇: 나가야 풀리니 덜 고름
    TIRED_COST = 1.0          # 이번 목적지로 가면서 이미 3 번 넘게 비킨 로봇
    RANK_COST = 1.0           # 나보다 작업 종류가 낮은 로봇 한 대마다 (= 1 m 더 돌아가는 것만큼 덜 고름) (12-14 우선순위 통일)
    ORDER_COST = 0.3          # 같은 종류인데 나보다 나중 작업인 로봇 한 대마다

    def _rank_cost(self, v, cycle, prio):
        """우선순위가 높은 로봇일수록 비키는 비용을 더 얹음. prio 끝 3개 = manager._prio (작업 종류, 작업 번호, 로봇 번호)"""
        mine, c = prio[v][-3:], 0.0
        for o in cycle:
            p = prio[o][-3:]
            if o != v and p > mine:
                c += self.RANK_COST if p[0] > mine[0] else self.ORDER_COST
        return c

    def resolve(self, cycle: list[int], prio: dict[int, tuple], pos: dict[int, str], goals: dict[int, str],
                paths: dict[int, list[str]]) -> tuple[int, list[str], str]:
        """원 안의 모든 로봇 × (다른 길 · 대기 노드로 비켜 서기 · 빈 노드로 비켜 서기) 의 비용을 재서 가장 싼 하나.
        예: 가운데 길에서 마주침 → 바로 옆에 대기 노드가 있는 로봇이 한 칸 비켜 섬 (돌아가는 수 m 보다 쌈)
        → (victim, 새 경로, 'replan' | 'retreat' | 'stay')"""
        self.stats["deadlocks"] += 1
        order = sorted(cycle, key=lambda r: prio[r])                 # 앞 = 먼저 온 작업 (덜 비켜야 함)
        best = None                                                    # (비용, 로봇, 경로, 방법, 비킬 곳)
        self.last_options = []                                         # 잰 것 전부 (기록 · 설명용)
        for victim in cycle:
            here, goal = pos[victim], goals[victim]
            held = {n for n, h in self.node_holder.items() if h != victim}
            held |= {m for n in list(held) for m in self.g.near.get(n, ())}   # 다른 로봇 옆 가까운 노드도 못 감
            # 꽉 찬 구역 안 노드도 막힌 것
            held |= {n for n, nd in self.g.nodes.items() if nd.zone and victim not in self.zone_holder.get(nd.zone, set())
                     and len(self.zone_holder.get(nd.zone, set())) >= self.g.zone_capacity.get(nd.zone, 1)}
            extra = (self.INSIDE_COST if self.g.nodes[here].zone is not None else 0.0) \
                + (self.TIRED_COST if prio[victim][0] < 0 else 0.0) + self._rank_cost(victim, cycle, prio)
            # (a) 막힌 노드를 피해 다시 계획: 늘어나는 거리
            alt = self.g.astar(here, goal, blocked=held)
            if alt and len(alt) > 1 and alt != paths.get(victim):
                c = self.g.path_length(alt) - self.g.path_length(paths.get(victim) or [here]) + extra
                self.last_options.append({"robot": victim, "how": "replan", "to": alt[-1], "cost": round(c, 2)})
                if best is None or c < best[0]:
                    best = (c, victim, alt, "replan", None)
            # (b) 상대 길 밖의 빈 노드로 비켜 서기 (대기 노드 먼저)
            others = [r for r in cycle if r != victim]
            full = {n for r in others for n in self.g.astar(pos[r], goals[r])}
            near = {n for r, p in paths.items() if r != victim for n in p[:3]}
            # 상대 길이 지나는 한 대 구역 안 노드로 비켜도 소용없음 (12-10: O1 · CA1 · CA2 묶음 안에서 왔다 갔다)
            zs = lambda ns: {self.g.nodes[n].zone for n in ns} - {None} - self.g.free_zones   # 비전 구역은 여럿이 같이 있으니 제외
            fz, nz = zs(full), zs(near)
            full = full | {n for n, nd in self.g.nodes.items() if nd.zone in fz}
            near = near | {n for n, nd in self.g.nodes.items() if nd.zone in nz}
            full |= {m for n in list(full) for m in self.g.near.get(n, ())}     # 상대 길의 가까운 노드로 비켜도 소용없음
            near |= {m for n in list(near) for m in self.g.near.get(n, ())}
            for avoid, only_wait, cost0 in ((full, True, self.WAIT_NODE_COST), (full, False, self.OTHER_NODE_COST),
                                            (near, False, self.OTHER_NODE_COST + 0.5)):
                if only_wait and not self.g.wait:
                    continue
                route = self._retreat_route(here, avoid, held, only_wait)
                if route:
                    c = 2 * self.g.path_length(route) + cost0 + extra
                    self.last_options.append({"robot": victim, "how": "wait_node" if only_wait else "retreat", "to": route[-1], "cost": round(c, 2)})
                    if best is None or c < best[0]:
                        best = (c, victim, route, "retreat", others[0])
                    break
        if best is None:
            victim = max(cycle, key=lambda r: prio[r])
            return victim, [pos[victim]], "stay"
        _, victim, route, how, other = best
        self.yield_to.pop(victim, None)            # 새 경로를 받으면 예전 양보 · 비켜 서기 표시는 지운다
        self.retreating.pop(victim, None)
        if how == "retreat":
            self.retreating[victim] = (route[-1], other)
            self.stats["retreats"] += 1
        else:
            self.stats["replans"] += 1
        self.last_cost = round(best[0], 2)
        return victim, route, how

    def _retreat_route(self, here, avoid, held, only_wait):
        """here 에서 가장 가까운(칸 수) 비켜 설 노드까지의 길. only_wait = 4 칸 안의 대기 노드만"""
        q, prev, depth = deque([here]), {here: None}, {here: 0}
        while q:
            u = q.popleft()
            # 칸 앞 통로가 상대 길이면 칸으로 비켜도 소용없음
            shadow_hit = self.g.nodes[u].kind == "dock" and bool(set(self.g.adj[u]) & avoid)
            if only_wait and (u not in self.g.wait or depth[u] > 4):
                pass
            elif u != here and u not in avoid and u not in held and not shadow_hit and self.g.nodes[u].kind not in ("charger", "dock"):
                route = [u]
                while prev[route[-1]] is not None:
                    route.append(prev[route[-1]])
                return route[::-1]
            for v in self.g.adj[u]:
                if v in self.g.area and self.g.area[v] != self.g.area.get(here):
                    continue                    # 재배지 · 창고로는 비켜 서지 않음 (일 있을 때만 들어감)
                if v not in prev and v not in held:
                    prev[v] = u
                    depth[v] = depth[u] + 1
                    q.append(v)
        return None
