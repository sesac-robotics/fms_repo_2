"""MAPF: CBS (시공간 A*) 로 여러 로봇 경로를 미리 계획 (FM_PLANNER=mapf). 자세한 것은 README.md"""
from __future__ import annotations

import heapq
import itertools
import time
from dataclasses import dataclass, field

TMAX = 300            # 계획 길이 한도 (step)
NODE_LIMIT = 5000     # CBS 갈래 한도
TIME_LIMIT = 0.5      # 계획 시간 한도 (s). 넘으면 계획 없이 예약 방식으로


@dataclass
class Agent:
    rid: int
    start: str
    goal: str
    prefix: list[str] = field(default_factory=list)   # 이미 보낸 노드 (바꿀 수 없음)
    fixed: bool = False                                # 서 있는 로봇 (상하차 대기 · 충전 등): 그 자리에 계속
    ban: frozenset = frozenset()                       # 가면 안 되는 방향 간선 (u, v) (창고 도킹 방향, aisle.entry_bans)
    yaw: float | None = None                           # 032: 로봇이 지금 보는 방향 (꺾임 제한)
    no_rotate: bool = False                            # 032: 제자리 회전 못 함 → 창고 · 재배지 안 꺾임 제한 (navgraph.NO_ROTATE)
    w: float = 1.0                                     # 우선순위 무게: 계획 비용 = Σ 무게 × 걸음 수 → 무게 큰 로봇이 덜 기다리게 (12-14 우선순위 통일)


class Plan:
    """CBS 결과 → 로봇별 노드 순서(seq) + 노드 · 구역별 통과 순서."""

    def __init__(self, g, timed: dict[int, list[str]], fixed: set[int]):
        self.g, self.timed, self.fixed = g, timed, fixed
        self.seq, self.idx_at = {}, {}               # seq: 노드 순서 · idx_at: 시각별 위치
        for rid, p in timed.items():
            s, ix = [p[0]], [0]
            for n in p[1:]:
                if n != s[-1]:
                    s.append(n)
                ix.append(len(s) - 1)
            self.seq[rid], self.idx_at[rid] = s, ix
        # 노드 방문: node → [(t, rid, seq idx)]
        self.visits: dict[str, list] = {}
        for rid, p in timed.items():
            for t, n in enumerate(p):
                if t == 0 or n != p[t - 1]:
                    self.visits.setdefault(n, []).append((t, rid, self.idx_at[rid][t]))
        # 구역 머묾: zone → [(t_in, rid, idx_in, idx_out)]
        self.zone_stays: dict[str, list] = {}
        for rid, p in timed.items():
            cur = {}
            for t in range(len(p) + 1):
                occ = occupied(g, p, t) if t < len(p) else set()
                for z in list(cur):
                    if z not in occ:
                        t_in, i_in = cur.pop(z)
                        self.zone_stays.setdefault(z, []).append((t_in, rid, i_in, self.idx_at[rid][t] if t < len(p) else None))
                for z in occ:
                    if z not in cur:
                        cur[z] = (t, self.idx_at[rid][t])

    def length(self, rid):
        return self.g.path_length(self.seq[rid])

    def my_visit(self, rid, idx):
        """rid 의 seq idx 방문이 계획상 몇 step 에 시작하나"""
        return self.idx_at[rid].index(idx)

    def order_block(self, rid: int, idx: int, frm: str, to: str, progress: dict[int, int]) -> int | None:
        """rid 가 seq[idx] (= to) 로 들어가도 되나? 계획상 먼저 지나갈 로봇이 아직 안 지났으면 그 로봇 id."""
        t_me = self.my_visit(rid, idx)
        if self.g.is_free(to) and idx < len(self.seq[rid]) - 1:
            return None                              # 재배지 안 지나가기: 순서 없음 (서는 자리는 관제 예약이 막음)
        for t, o, oi in self.visits.get(to, []):
            if o != rid and t < t_me and o in progress and progress[o] <= oi:
                return o                             # o 가 아직 to 를 안 지남 (지금 to 에 있거나 오기 전)
        zones = {z for z in (self.g.nodes[to].zone, self.g.zone_of_edge(frm, to)) if z}
        zones -= {self.g.nodes[frm].zone}             # 이미 그 구역 안이면 들어가는 게 아님
        for z in zones:
            for t, o, oi, oo in self.zone_stays.get(z, []):
                if o != rid and t < t_me and o in progress and (oo is None or progress[o] < oo):
                    return o                         # o 가 먼저 그 구역을 쓰고 아직 안 나옴
        return None


def standing(p, t):
    """t 에 그 노드에 서 있나 (끝 · 제자리 대기)"""
    n = p[min(t, len(p) - 1)]
    return t >= len(p) - 1 or (t > 0 and p[t - 1] == n) or p[t + 1] == n


def occupied(g, p, t):
    """t 에 차지하는 구역들: 지금 노드의 구역 + 다음 칸으로 가는 간선의 구역"""
    n = p[min(t, len(p) - 1)]
    zs = {g.nodes[n].zone}
    if t + 1 < len(p) and p[t + 1] != n:
        zs.add(g.zone_of_edge(n, p[t + 1]))
    return zs - {None}


TRACE_MAX = 300       # 과정 기록: 펼친 갈래 최대 개수 (검증 화면 · RViz 용)


class CBS:
    def __init__(self, g, trace: bool = False):
        self.g = g
        self._h: dict[str, dict[str, int]] = {}
        self.trace = trace                 # True 면 solve 때 과정 기록 → self.last_trace
        self.last_trace: dict | None = None

    def _hops(self, goal):
        if goal not in self._h:
            d, q = {goal: 0}, [goal]
            for u in q:
                for v in self.g.adj[u]:
                    if v not in d:
                        d[v] = d[u] + 1
                        q.append(v)
            self._h[goal] = d
        return self._h[goal]

    def _search(self, a: Agent, cons: set) -> list[str] | None:
        """시공간 A*. cons: ('v', node, t) · ('e', u, v, t) · ('z', zone, t). prefix 는 그대로 두고 그 뒤를 계획."""
        g = self.g
        pre = [a.start] + a.prefix
        for t, n in enumerate(pre):                    # prefix 가 금지에 걸리면 이 갈래는 불가
            if ('v', n, t) in cons or any(('z', z, t) in cons for z in occupied(g, pre, t)):
                return None
            if t and ('e', pre[t - 1], n, t - 1) in cons:
                return None
        if a.fixed:                                    # 서 있는 로봇은 못 움직임: 금지가 붙으면 이 갈래는 불가
            return None if cons else pre
        t0, s = len(pre) - 1, pre[-1]
        h = self._hops(a.goal)
        ok_area = {g.area.get(a.start), g.area.get(a.goal)}
        last_goal = max([c[2] for c in cons if c[0] == 'v' and c[1] == a.goal] +
                        [c[2] for c in cons if c[0] == 'z' and c[1] == g.nodes[a.goal].zone] + [-1])
        p0 = pre[-2] if len(pre) > 1 and pre[-2] != s else None        # 032: 상태에 직전 노드 (제자리 대기는 그대로 둠)
        tie = itertools.count()
        openq = [(t0 + h.get(s, 99), t0, next(tie), s, p0)]
        came = {(s, p0, t0): None}
        while openq:
            _, t, _, u, pu = heapq.heappop(openq)
            if u == a.goal and t > last_goal:
                path, k = [], (u, pu, t)
                while k:
                    path.append(k[0])
                    k = came[k]
                return pre[:-1] + path[::-1]
            if t >= TMAX:
                continue
            for v in list(g.adj[u]) + [u]:
                if v != u and v in g.area and g.area[v] not in ok_area:
                    continue                           # 재배지 · 창고 안: 일 있을 때만
                pv = pu if v == u else u
                if v != u and a.no_rotate and not g.turn_ok(pu, u, v, a.yaw if (pu is None and u == s) else None):
                    continue
                if (v != u and a.no_rotate and pu is None and u == s and a.yaw is not None
                        and hasattr(g, "start_turn_ok") and not g.start_turn_ok(u, v, a.yaw)):
                    continue                           # 041: 선 자리에서 크게 꺾는데 제자리 회전도 안 되는 출발 (12-16 MB → M1)
                if (v, pv, t + 1) in came or ('v', v, t + 1) in cons or ('e', u, v, t) in cons or (u, v) in a.ban:
                    continue
                zt = {g.nodes[u].zone, g.zone_of_edge(u, v) if v != u else None} - {None}
                if any(('z', z, t) in cons for z in zt) or ('z', g.nodes[v].zone, t + 1) in cons:
                    continue
                came[(v, pv, t + 1)] = (u, pu, t)
                heapq.heappush(openq, (t + 1 + h.get(v, 99), t + 1, next(tie), v, pv))
        return None

    @staticmethod
    def _at(p, t):
        return p[min(t, len(p) - 1)]

    def _conflict(self, paths: dict[int, list[str]]):
        g, ids = self.g, sorted(paths)
        T = max(len(p) for p in paths.values())
        for t in range(T):
            for i, j in itertools.combinations(ids, 2):
                pi, pj = paths[i], paths[j]
                a, b = self._at(pi, t), self._at(pj, t)
                free_a = g.is_free(a)                  # 재배지(비전 구역): 지나가는 건 로봇이 비켜 감. 서 있는 로봇이 있을 때만 충돌
                if a == b and (not free_a or standing(pi, t) and standing(pj, t)):
                    return i, j, ('v', a, t), ('v', a, t)
                a1, b1 = self._at(pi, t + 1), self._at(pj, t + 1)
                if t + 1 < T and a == b1 and b == a1 and a != b and not (free_a and g.is_free(b)):
                    return i, j, ('e', a, a1, t), ('e', b, b1, t)
                if b in g.near.get(a, ()) or b in g.across.get(a, ()):   # 가까운 노드 (몸이 겹침) · 맞은편 칸 (규칙 A, 12-12)
                    return i, j, ('v', a, t), ('v', b, t)
                zi, zj = occupied(g, pi, t), occupied(g, pj, t)
                for z in zi & zj:
                    if g.zone_capacity.get(z, 1) <= 1:
                        return i, j, ('z', z, t), ('z', z, t)
            for z, cap in g.zone_capacity.items():         # 2대 이상 구역 (창고 통로): 정원 넘으면 앞의 두 대끼리 충돌
                if cap <= 1 or z in g.free_zones:
                    continue
                inz = [r for r in ids if z in occupied(g, paths[r], t)]
                if len(inz) > cap:
                    return inz[0], inz[1], ('z', z, t), ('z', z, t)
        return None

    def solve(self, agents: list[Agent]) -> tuple[dict[int, list[str]] | None, dict]:
        t_start = time.perf_counter()
        by = {a.rid: a for a in agents}
        cons = {a.rid: frozenset() for a in agents}
        paths = {}
        # 과정 기록 (trace=True): 로봇별 A* 경로 → 갈래(제약 트리) 마다 찾은 충돌 · 새 제약 · 다시 찾은 경로 → 고른 갈래
        tr = {"agents": [{"rid": a.rid, "start": a.start, "goal": a.goal, "prefix": list(a.prefix), "fixed": a.fixed} for a in agents],
              "astar": {}, "tree": [], "solution": None} if self.trace else None
        self.last_trace = tr
        for a in agents:
            p = self._search(a, set())
            if p is None:
                return None, {"why": f"mate{a.rid} 길 없음", "nodes": 0, "ms": 0}
            paths[a.rid] = p
            if tr is not None:
                tr["astar"][a.rid] = list(p)
        cost = lambda ps: sum(by[rid].w * len(p) for rid, p in ps.items())
        tie = itertools.count()
        openq = [(cost(paths), next(tie), cons, paths, 0)]
        if tr is not None:
            tr["tree"].append({"id": 0, "parent": None, "who": None, "con": None, "cost": cost(paths), "path": None})
        n = 0
        while openq:
            if n >= NODE_LIMIT or time.perf_counter() - t_start > TIME_LIMIT:
                return None, {"why": "시간 초과", "nodes": n, "ms": round((time.perf_counter() - t_start) * 1000, 1)}
            _, _, cons, paths, nid = heapq.heappop(openq)
            n += 1
            c = self._conflict(paths)
            if tr is not None and nid < len(tr["tree"]):
                tr["tree"][nid]["order"] = n                      # 몇 번째로 펼쳤나
                tr["tree"][nid]["conflict"] = None if c is None else {"a": c[0], "b": c[1], "kind": c[2][0], "at": list(c[2][1:-1]), "t": c[2][-1]}
            if c is None:
                if tr is not None:
                    tr["solution"] = nid
                    tr["final"] = {rid: list(p) for rid, p in paths.items()}
                return paths, {"nodes": n, "ms": round((time.perf_counter() - t_start) * 1000, 1), "steps": cost(paths)}
            i, j, ci, cj = c
            for who, cc in ((i, ci), (j, cj)):
                nc = dict(cons)
                nc[who] = cons[who] | {cc}
                p = self._search(by[who], set(nc[who]))
                if p is None:
                    continue
                np_ = dict(paths)
                np_[who] = p
                kid = -1
                if tr is not None and len(tr["tree"]) < TRACE_MAX:
                    kid = len(tr["tree"])
                    tr["tree"].append({"id": kid, "parent": nid, "who": who, "con": {"kind": cc[0], "at": list(cc[1:-1]), "t": cc[-1]},
                                       "cost": cost(np_), "path": list(p)})
                heapq.heappush(openq, (cost(np_), next(tie), nc, np_, kid if kid >= 0 else 10 ** 9))
        return None, {"why": "충돌 없는 계획 없음", "nodes": n, "ms": round((time.perf_counter() - t_start) * 1000, 1)}
