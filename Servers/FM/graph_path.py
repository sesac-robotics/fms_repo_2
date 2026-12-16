"""그래프 선을 따라 촘촘한 경로 만들기 (FM_NAV=follow 용)."""
import heapq
import json
import math


def _ang(a, b):
    """두 방향(rad) 사이 각도 0 ~ π"""
    return abs((a - b + math.pi) % (2 * math.pi) - math.pi)


TURN_MAX = math.radians(120)     # 바구니형: 노드에서 이보다 크게 꺾으면 제자리 회전이 필요 → 안 됨
CUSP_MAX = math.radians(25)      # 앞으로 ↔ 뒤로 바꿀 때 (멈춰서 방향 그대로) 허용 각도
START_MAX = math.radians(35)     # 서 있는 자리에서 첫 방향
REV_COST, CUSP_COST = 2.0, 0.3   # 후진 길이 × 2 · 방향 바꿀 때마다 + 0.3 m


class Graph:
    def __init__(self, path, profile="basic"):
        d = json.load(open(path))
        self.d, self.profile = d, profile
        self.N = {k: tuple(v) for k, v in d["nodes"].items()}
        rule = d.get("profiles", {}).get(profile, {})
        one = {tuple(e) for e in rule.get("oneway", [])}
        self.rev_ok = {frozenset(e) for e in rule.get("reverse", [])}
        self.adj = {n: [] for n in self.N}
        for a, b in d["edges"]:
            if (a, b) in one:
                self.adj[a].append(b)
            elif (b, a) in one:
                self.adj[b].append(a)
            else:
                self.adj[a].append(b); self.adj[b].append(a)
        for a, b in d.get("oneway", []):
            self.adj[a].append(b)
        self.basket = profile == "basket"

    def dist(self, a, b):
        return math.dist(self.N[a], self.N[b])

    def dirn(self, a, b):
        (x0, y0), (x1, y1) = self.N[a], self.N[b]
        return math.atan2(y1 - y0, x1 - x0)

    def nearest(self, x, y):
        return min(self.N, key=lambda n: math.dist(self.N[n], (x, y)))

    def astar(self, s, g, use_h=True, heading=None):
        r = self._astar(s, g, use_h, heading, START_MAX)
        if r[0] is None and self.basket and heading is not None:
            r = self._astar(s, g, use_h, heading, math.pi)        # 출발 방향이 안 맞으면: 첫 회전만 허용 (경고)
            if r[0] is not None:
                r = r[:3] + (r[3],) + ("출발 방향이 경로와 달라 처음에 크게 돌아야 함",)
                return r
        return r + (None,) if len(r) == 4 else r

    def _astar(self, s, g, use_h, heading, start_max):
        """→ (경로 노드 목록, 살펴본 순서, 길이 m, 앞/뒤 목록). h = 목표까지 직선 거리 (use_h=False 면 다익스트라)
        바구니형(heading 있음): 상태 = (노드, 로봇이 보는 방향, 앞/뒤). 꺾는 각도 ≤ 100°, 후진은 reverse 길만"""
        if not self.basket or heading is None:
            path, order, L = self._astar_plain(s, g, use_h)
            return path, order, L, ["F"] * max(0, len(path or []) - 1)
        h = (lambda n: self.dist(n, g)) if use_h else (lambda n: 0.0)
        key0 = (s, None, None)
        best, came, q, order, seen, done = {key0: 0.0}, {}, [(h(s), 0.0, 0, key0)], [], set(), set()
        cnt = 0
        while q:
            _, c, _, st = heapq.heappop(q)
            if st in done:
                continue
            done.add(st)
            u, hd, mode = st
            if u not in seen:
                seen.add(u); order.append(u)
            if u == g:
                nodes, modes = [u], []
                while st != key0:
                    st, m = came[st]
                    nodes.append(st[0]); modes.append(m)
                return nodes[::-1], order, best[(u, hd, mode)] if False else c, modes[::-1]
            cur = heading if hd is None else hd
            for v in self.adj[u]:
                d = self.dirn(u, v)
                for m in ("F", "R"):
                    if m == "R" and frozenset((u, v)) not in self.rev_ok:
                        continue
                    nh = d if m == "F" else (d + math.pi) % (2 * math.pi)
                    lim = start_max if mode is None else (TURN_MAX if m == mode else CUSP_MAX)
                    if _ang(nh, cur) > lim:
                        continue
                    nc = c + self.dist(u, v) * (REV_COST if m == "R" else 1.0) + (CUSP_COST if mode and m != mode else 0.0)
                    k = (v, round(nh, 2), m)
                    if nc < best.get(k, 1e9):
                        best[k] = nc; came[k] = ((u, hd, mode), m); cnt += 1
                        heapq.heappush(q, (nc + h(v), nc, cnt, k))
        return None, order, math.inf, []

    def _astar_plain(self, s, g, use_h=True):
        h = (lambda n: self.dist(n, g)) if use_h else (lambda n: 0.0)
        best, came, q, order, done = {s: 0.0}, {}, [(h(s), 0.0, s)], [], set()
        while q:
            _, c, u = heapq.heappop(q)
            if u in done:
                continue
            done.add(u); order.append(u)
            if u == g:
                p = [g]
                while p[-1] != s:
                    p.append(came[p[-1]])
                return p[::-1], order, best[g]
            for v in self.adj[u]:
                nc = c + self.dist(u, v)
                if nc < best.get(v, 1e9):
                    best[v], came[v] = nc, u
                    heapq.heappush(q, (nc + h(v), nc, v))
        return None, order, math.inf


def _line(p0, p1, step):
    n = max(1, int(round(math.dist(p0, p1) / step)))
    return [(p0[0] + (p1[0] - p0[0]) * i / n, p0[1] + (p1[1] - p0[1]) * i / n) for i in range(n + 1)]


def dense_path_modes(pts, modes, radius=0.18, step=0.02):
    """앞/뒤가 섞인 경로: 같은 방향끼리 묶어 각각 둥글게, 바꾸는 곳(cusp)은 꺾지 않고 멈췄다 반대로.
    → (점들, 각 점의 앞/뒤)"""
    if not modes:
        return dense_path(pts, radius, step), ["F"] * len(dense_path(pts, radius, step))
    out, om, i = [], [], 0
    while i < len(modes):
        j = i
        while j + 1 < len(modes) and modes[j + 1] == modes[i]:
            j += 1
        seg = dense_path(pts[i:j + 2], radius, step)
        if out:
            seg = seg[1:]
        out += seg; om += [modes[i]] * len(seg)
        i = j + 1
    return out, om


def dense_path(pts, radius=0.18, step=0.02, radii=None, long_arc=False):
    """노드 점들 → 2 cm 간격 점들. 꺾이는 노드는 반지름 radius 원호로 (노드 바로 위는 안 지나고 안쪽으로 살짝 돈다)
    radii: 점마다 반지름 (좁은 길 모퉁이는 작게 — 크게 돌면 안쪽 벽에 붙음)
    long_arc (041): 옆 노드가 꺾이는 곳이 아니면 호가 그 구간을 0.95 까지 써도 됨 (기본 0.45 → T2→E1 19 cm 에서 18 cm 호가 8.5 cm 로 잘려
    바구니 꼬리가 T2 북서 벽 끝에 닿음, 12-16 mate2). 쓰는 쪽(ros_driver)이 지도로 확인하고 안 되면 예전 방식으로."""
    radii = list(radii) if radii else [radius] * len(pts)
    p, rr = [pts[0]], [radii[0]]
    for q, rq in zip(pts[1:], radii[1:]):
        if math.dist(q, p[-1]) > 1e-4:
            p.append(q); rr.append(rq)
    if len(p) < 2:
        return p
    def _turns(i):
        a, b, c = p[i - 1], p[i], p[i + 1]
        u = math.atan2(b[1] - a[1], b[0] - a[0]); v = math.atan2(c[1] - b[1], c[0] - b[0])
        th = abs(math.remainder(v - u, math.tau))
        return 0.15 <= th <= 2.95
    is_corner = {i for i in range(1, len(p) - 1) if _turns(i)}
    corners = {}
    for i in range(1, len(p) - 1):
        a, b, c = p[i - 1], p[i], p[i + 1]
        v1, v2 = (b[0] - a[0], b[1] - a[1]), (c[0] - b[0], c[1] - b[1])
        l1, l2 = math.hypot(*v1), math.hypot(*v2)
        u1, u2 = (v1[0] / l1, v1[1] / l1), (v2[0] / l2, v2[1] / l2)
        th = math.atan2(u1[0] * u2[1] - u1[1] * u2[0], max(-1, min(1, u1[0] * u2[0] + u1[1] * u2[1])))
        if abs(th) < 0.15 or abs(th) > 2.95:
            continue
        t = math.tan(abs(th) / 2)
        f1 = 0.95 if long_arc and (i - 1) not in is_corner else 0.45
        f2 = 0.95 if long_arc and (i + 1) not in is_corner else 0.45
        dd = min(rr[i] * t, f1 * l1, f2 * l2)
        r = dd / t
        if r < 0.02:
            continue
        t1 = (b[0] - dd * u1[0], b[1] - dd * u1[1]); t2 = (b[0] + dd * u2[0], b[1] + dd * u2[1])
        nx, ny = (-u1[1], u1[0]) if th > 0 else (u1[1], -u1[0])
        cx, cy = t1[0] + r * nx, t1[1] + r * ny
        a1 = math.atan2(t1[1] - cy, t1[0] - cx)
        k = max(2, int(round(r * abs(th) / step)))
        corners[i] = (t1, t2, [(cx + r * math.cos(a1 + th * j / k), cy + r * math.sin(a1 + th * j / k)) for j in range(k + 1)])
    out, cur = [], p[0]
    for i in range(1, len(p)):
        if i in corners:
            t1, t2, arc = corners[i]
            out += _line(cur, t1, step) + arc
            cur = t2
        else:
            out += _line(cur, p[i], step)
            cur = p[i]
    clean = [out[0]]
    for q in out[1:]:
        if math.dist(q, clean[-1]) >= 0.005:
            clean.append(q)
    return clean


def yaws(pts, modes=None):
    """점마다 로봇이 볼 방향. 후진 구간은 가는 방향의 반대"""
    out = []
    for i, (x, y) in enumerate(pts):
        if i + 1 < len(pts):
            out.append(math.atan2(pts[i + 1][1] - y, pts[i + 1][0] - x))
        else:
            out.append(out[-1] if out else 0.0)
    if modes:
        out = [(y + math.pi) % (2 * math.pi) - (2 * math.pi if (y + math.pi) % (2 * math.pi) > math.pi else 0) if m == "R" else y
               for y, m in zip(out, modes)]
    return out
