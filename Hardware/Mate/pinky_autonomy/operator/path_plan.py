#!/usr/bin/env python3
"""
그래프 노드 → FollowPath 경로 (2 cm 간격, 모퉁이는 호) — ROS 없음 (12-16, won5 041 관제 graph_path · arc_fit · footprint 를 로봇으로)

041 실주행(12-16 mate2 · mate4)에서 쓴 방법 그대로:
  - 모퉁이마다 반지름 4 ~ 30 cm 중 지도(1 cm)에서 몸(바구니 포함) 둘레가 벽에서 가장 멀어지는 것을 고름 (좁은 통로일수록 크게 돌아야 꼬리가 안 닿음)
  - 이웃 노드가 모퉁이가 아니면 호가 그 구간 0.95 까지 써도 됨 (long_arc). 고른 경로는 몸이 지도에 다 들어가는지 확인,
    안 되면 반지름 18 cm 큰 호 → 그래도 안 되면 예전 방식(구간 0.45 까지)
  - 출발 전 제자리 회전이 필요한지(첫 방향이 30° 넘게 다름) · 그 자리에서 돌 수 있는지(지도) 판단
"""
import math

import numpy as np

# 경로 검사용 기존 차체 (base_footprint 기준). Nav2·라이다 감시 차체와 값이 다르다.
# 충전소 출차는 설정의 라이다 감시 차체로도 검사하며, 실측 없이 이 값을 축소하지 않는다.
FOOT = [(0.040, 0.056), (0.040, -0.056), (-0.075, -0.056), (-0.170, -0.040), (-0.170, 0.040), (-0.075, 0.056)]
PAD = 0.005
RADII = tuple(round(0.04 + 0.02 * k, 2) for k in range(14))     # 4 ~ 30 cm
REACH = 0.5           # 모퉁이 앞뒤로 볼 거리 (m)
TIE = 0.005           # 여유가 이만큼 안에서 같으면 큰 반지름 (부드럽게)
OLD_RADIUS = 0.18


def body_corners(footprint):
    """몸 모양 → 꼭짓점 [(x, y)] (base 기준). (앞, 뒤(음수), 반폭) 3개 값이면 네모, [[x, y], …] 면 그대로 (12-16 jiu, move_config body)"""
    fp = list(footprint)
    if len(fp) == 3 and all(isinstance(v, (int, float)) for v in fp):
        f_, r_, w_ = map(float, fp)
        return [(f_, w_), (f_, -w_), (r_, -w_), (r_, w_)]
    pts = [(float(q[0]), float(q[1])) for q in fp]
    if len(pts) < 3:
        raise ValueError(f'몸 꼭짓점이 3개 미만: {footprint!r}')
    return pts


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _inside(px, py, poly):
    c = False
    for (x0, y0), (x1, y1) in zip(poly, poly[1:] + poly[:1]):
        if (y0 > py) != (y1 > py) and px < x0 + (py - y0) * (x1 - x0) / (y1 - y0):
            c = not c
    return c


def _grow(poly, d):
    cx = sum(x for x, _ in poly) / len(poly)
    cy = sum(y for _, y in poly) / len(poly)
    out = []
    for x, y in poly:
        L = math.hypot(x - cx, y - cy) or 1.0
        out.append((x + d * (x - cx) / L, y + d * (y - cy) / L))
    return out


class MapFit:
    """지도 (yaml + pgm) 에서 몸이 들어가나 · 벽까지 여유"""

    def __init__(self, yaml_path, foot=FOOT, pad=PAD):
        import os
        import yaml
        from PIL import Image
        with open(yaml_path, encoding='utf-8') as f:
            y = yaml.safe_load(f)
        im = np.asarray(Image.open(os.path.join(os.path.dirname(os.path.abspath(yaml_path)), y['image'])).convert('L'))
        if int(y.get('negate', 0)):
            im = 255 - im
        self.wall = im < 250                                    # 벽 · 모름 (Nav2 allow_unknown false), 행 = 위에서부터
        self.h, self.w = self.wall.shape
        self.res = float(y['resolution'])
        self.ox, self.oy = map(float, y['origin'][:2])
        poly = _grow(list(foot), pad)
        xs = [x for x, _ in poly]
        ys = [yy for _, yy in poly]
        pts = [(x, yy) for x in np.arange(min(xs), max(xs) + 1e-9, 0.01) for yy in np.arange(min(ys), max(ys) + 1e-9, 0.01)
               if _inside(x, yy, poly)]
        self.body = np.array(pts + poly).T                       # 몸 안 1 cm 격자 + 꼭짓점
        out = []
        for (x0, y0), (x1, y1) in zip(poly, poly[1:] + poly[:1]):   # 몸 둘레 1 cm 간격
            n = max(1, int(math.dist((x0, y0), (x1, y1)) / 0.01))
            out += [(x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n) for k in range(n)]
        self.outline = np.array(out).T
        self._dt = None

    def _ij(self, x, y):
        i = np.floor((np.asarray(x) - self.ox) / self.res).astype(int)
        j = self.h - 1 - np.floor((np.asarray(y) - self.oy) / self.res).astype(int)
        return i, j

    def fits(self, x, y, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        bx, by = self.body
        i, j = self._ij(x + c * bx - s * by, y + s * bx + c * by)
        if i.min() < 0 or j.min() < 0 or i.max() >= self.w or j.max() >= self.h:
            return False
        return not self.wall[j, i].any()

    def fits_path(self, poses):
        return all(self.fits(x, y, a) for x, y, a in poses)

    def with_keepouts(self, polygons):
        """Copy the planning map and reserve polygons without changing the map file."""
        import copy
        guarded = copy.copy(self)
        guarded.wall = self.wall.copy()
        guarded._dt = None
        for polygon in polygons:
            xs, ys = zip(*polygon)
            ii, jj = self._ij(np.asarray(xs), np.asarray(ys))
            for j in range(max(0, int(jj.min())), min(self.h - 1, int(jj.max())) + 1):
                for i in range(max(0, int(ii.min())), min(self.w - 1, int(ii.max())) + 1):
                    x = self.ox + (i + 0.5) * self.res
                    y = self.oy + (self.h - j - 0.5) * self.res
                    if _inside(x, y, polygon):
                        guarded.wall[j, i] = True
            for a, b in zip(polygon, polygon[1:] + polygon[:1]):
                for x, y in _line(a, b, self.res / 2):
                    i, j = self._ij(x, y)
                    if 0 <= i < self.w and 0 <= j < self.h:
                        guarded.wall[j, i] = True
        return guarded

    @property
    def dt(self):
        if self._dt is None:      # 벽까지 거리 (m). 로봇에 이미 있는 OpenCV 먼저 (도킹 노드가 씀), 없으면 scipy
            try:
                import cv2
                free = (~self.wall).astype(np.uint8)
                self._dt = cv2.distanceTransform(free, cv2.DIST_L2, cv2.DIST_MASK_PRECISE).astype(float) * self.res
            except ImportError:
                from scipy.ndimage import distance_transform_edt
                self._dt = distance_transform_edt(~self.wall) * self.res
        return self._dt

    def clearance(self, poses):
        """[(x, y, yaw)] 모두에서 몸 둘레가 벽에서 떨어진 가장 작은 거리 (m). 지도 밖 = 0. 1 cm 칸 사이는 이웃 4칸으로"""
        if not poses:
            return 0.0
        p = np.asarray(poses, dtype=float)
        c, s = np.cos(p[:, 2])[:, None], np.sin(p[:, 2])[:, None]
        bx, by = self.outline
        fx = (p[:, 0][:, None] + c * bx - s * by - self.ox) / self.res - 0.5
        fy = (p[:, 1][:, None] + s * bx + c * by - self.oy) / self.res - 0.5
        i0, j0 = np.floor(fx).astype(int), np.floor(fy).astype(int)
        tx, ty = fx - i0, fy - j0
        dt = self.dt
        if i0.min() < 0 or j0.min() < 0 or i0.max() + 1 >= self.w or j0.max() + 1 >= self.h:
            return 0.0

        def at(ii, jj):
            return dt[self.h - 1 - jj, ii]
        d = (at(i0, j0) * (1 - tx) * (1 - ty) + at(i0 + 1, j0) * tx * (1 - ty)
             + at(i0, j0 + 1) * (1 - tx) * ty + at(i0 + 1, j0 + 1) * tx * ty)
        return float(d.min())


_MAPS = {}


def load_map(yaml_path, foot=None):
    """같은 지도 · 몸은 한 번만 읽음 (로봇 CPU). foot = 몸 꼭짓점 [(x, y)] (없으면 바구니형 FOOT)"""
    if not yaml_path:
        return None
    foot = tuple(tuple(float(v) for v in q) for q in (foot or FOOT))
    key = (yaml_path, foot)
    if key not in _MAPS:
        _MAPS[key] = MapFit(yaml_path, foot=list(foot))
    return _MAPS[key]


# ---------- 경로 ----------

def _line(p0, p1, step):
    n = max(1, int(round(math.dist(p0, p1) / step)))
    return [(p0[0] + (p1[0] - p0[0]) * i / n, p0[1] + (p1[1] - p0[1]) * i / n) for i in range(n + 1)]


def dense_path(pts, radius=OLD_RADIUS, step=0.02, radii=None, long_arc=False):
    """노드 점들 → step 간격 점들. 꺾이는 노드는 원호로 (노드 바로 위는 안 지나고 안쪽으로 돎).
    radii: 점마다 반지름. long_arc: 이웃 노드가 모퉁이가 아니면 호가 그 구간 0.95 까지 (아니면 0.45)"""
    radii = list(radii) if radii else [radius] * len(pts)
    p, rr = [tuple(pts[0])], [radii[0]]
    for q, rq in zip(pts[1:], radii[1:]):
        if math.dist(q, p[-1]) > 1e-4:
            p.append(tuple(q))
            rr.append(rq)
    if len(p) < 2:
        return p

    def turns(i):
        a, b, c = p[i - 1], p[i], p[i + 1]
        th = abs(wrap(math.atan2(c[1] - b[1], c[0] - b[0]) - math.atan2(b[1] - a[1], b[0] - a[0])))
        return 0.15 <= th <= 2.95
    is_corner = {i for i in range(1, len(p) - 1) if turns(i)}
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
        t1 = (b[0] - dd * u1[0], b[1] - dd * u1[1])
        t2 = (b[0] + dd * u2[0], b[1] + dd * u2[1])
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


def yaws(pts):
    out = [math.atan2(pts[i + 1][1] - pts[i][1], pts[i + 1][0] - pts[i][0]) for i in range(len(pts) - 1)]
    return out + [out[-1] if out else 0.0]


def with_yaw(pts):
    return [(x, y, a) for (x, y), a in zip(pts, yaws(pts))]


def _trim(b, a):
    L = math.dist(a, b)
    if L <= REACH:
        return tuple(a)
    return b[0] + (a[0] - b[0]) * REACH / L, b[1] + (a[1] - b[1]) * REACH / L


_RADIUS_CACHE = {}


def best_radius(fit, a, b, c):
    """모퉁이 a → b → c 의 반지름 (m) 과 벽 여유 (m). 곧게 지나가면 (None, None)"""
    if abs(wrap(math.atan2(c[1] - b[1], c[0] - b[0]) - math.atan2(b[1] - a[1], b[0] - a[0]))) < 0.15:
        return None, None
    key = (id(fit),) + tuple(round(t, 3) for t in (*a, *b, *c))
    if key in _RADIUS_CACHE:
        return _RADIUS_CACHE[key]
    a2, c2 = _trim(b, a), _trim(b, c)
    best = None
    for r in RADII:
        m = fit.clearance(with_yaw(dense_path([a2, tuple(b), c2], radii=[r] * 3, long_arc=True)))
        if best is None or m > best[1] + TIE or (abs(m - best[1]) <= TIE and r > best[0]):
            best = (r, m)
    _RADIUS_CACHE[key] = best
    return best


def plan(pts, fit=None, arc_fit=True):
    """노드 점들 [(x, y)] (첫 점 = 로봇 자리) → (경로 [(x, y, yaw)], 종류, 모퉁이 [(점 번호, 반지름 cm, 여유 cm)]).
    종류: fit (모퉁이별 반지름) · wide (18 cm 큰 호) · old (예전) · nomap (지도 없음)"""
    if fit is None:
        return with_yaw(dense_path(pts)), 'nomap', []
    tries, corners = [], []
    if arc_fit:
        radii = [OLD_RADIUS] * len(pts)
        for i in range(1, len(pts) - 1):
            r, m = best_radius(fit, pts[i - 1], pts[i], pts[i + 1])
            if r is not None:
                radii[i] = r
                corners.append((i, round(r * 100), round(m * 100, 1)))
        tries.append(('fit', dense_path(pts, radii=radii, long_arc=True)))
    tries.append(('wide', dense_path(pts, long_arc=True)))
    for kind, d in tries:
        poses = with_yaw(d)
        if fit.fits_path(poses):
            return poses, kind, corners
    return with_yaw(dense_path(pts)), 'old', corners


def side_merge(ref, pose, lat0, rear, swing, step=0.02, min_merge=0.30):
    """비켜 간 뒤 경로선에서 옆으로 lat0(m, +왼쪽) 떨어져 나란히 선 로봇 → 남은 경로 (12-16 044).
    ref = 경로선 [(x, y, yaw)]. 로봇 자리에서부터 ref 를 lat 만큼 옆으로 옮긴 길: 처음엔 lat0 그대로, 합류 구간에서 코사인으로 0 까지.
    합류 길이 Lm = (π·rear/2)·√(|lat0|/swing) — 그만큼 천천히 돌면 바퀴 뒤 rear 바구니 끝이 벽 쪽으로 쓸리는 양이 swing 안.
    남은 길이가 Lm 보다 짧으면 끝까지 나란히 (끝점도 옆으로). 반환 (경로, 설명) 또는 None (ref 가 짧음)"""
    if len(ref) < 2 or pose is None:
        return None
    cum = [0.0]
    for a_, b_ in zip(ref, ref[1:]):
        cum.append(cum[-1] + math.dist(a_[:2], b_[:2]))
    k = min(range(len(ref)), key=lambda i: math.dist(ref[i][:2], pose[:2]))
    s0, total = cum[k], cum[-1]
    if total - s0 < 2 * step:
        return None
    Lm = max(min_merge, (math.pi * rear / 2.0) * math.sqrt(abs(lat0) / max(swing, 1e-4)))
    stay = total - s0 < Lm                          # 합류할 길이가 없음 → 끝까지 나란히
    pts, i = [], k
    s = s0
    while True:
        while i + 1 < len(cum) - 1 and cum[i + 1] < s:
            i += 1
        L = cum[i + 1] - cum[i] if i + 1 < len(cum) else 0.0
        f = 0.0 if L < 1e-9 else min(1.0, max(0.0, (s - cum[i]) / L))
        (x0, y0, a0), (x1, y1, a1) = ref[i], ref[min(i + 1, len(ref) - 1)]
        x, y = x0 + (x1 - x0) * f, y0 + (y1 - y0) * f
        yaw = math.atan2(y1 - y0, x1 - x0) if L > 1e-9 else a0
        u = (s - s0) / Lm
        lat = lat0 if stay else (lat0 * 0.5 * (1.0 + math.cos(math.pi * u)) if u < 1.0 else 0.0)
        pts.append((x - math.sin(yaw) * lat, y + math.cos(yaw) * lat))
        if s >= total - 1e-9:
            break
        s = min(total, s + step)
    pts[0] = (float(pose[0]), float(pose[1]))
    poses = with_yaw(pts)
    note = (f'옆 {lat0 * 100:+.1f}cm 끝까지 나란히 (합류 {Lm * 100:.0f}cm 필요, 남은 {(total - s0) * 100:.0f}cm)' if stay
            else f'옆 {lat0 * 100:+.1f}cm 나란히 → {Lm * 100:.0f}cm 동안 합류')
    return poses, note


def creep_spot(fit, pose, target, max_d=0.12, step=0.01, need=0.02):
    """지금 자리에서 제자리 회전이 지도상 안 될 때: 보는 방향 그대로 앞으로 max_d 안에서 돌 수 있는 가장 가까운 거리 (m) 또는 None.
    그 자리와 need 더 간 자리 둘 다 돌 수 있어야 함 (AMCL 몇 cm 오차). (12-16 mate4 F2W: 줄 끝 6cm 앞 · 옆 6.5cm 에 서서 못 돌았음)"""
    if fit is None or pose is None:
        return None
    x, y, h = pose
    c, s_ = math.cos(h), math.sin(h)
    ok = lambda d: sweep_ok(fit, x + c * d, y + s_ * d, h, target)
    n = int(round(max_d / step))
    for k in range(1, n + 1):
        d = k * step
        if d + need <= max_d + 1e-9 and ok(d) and ok(d + need):
            return d + need / 2.0
    return None


def sweep_ok(fit, x, y, a, b, step_deg=2.0):
    """제자리에서 a → b (짧은 쪽) 로 돌 때 몸이 지도에 다 들어가나. 지도 없으면 True"""
    if fit is None:
        return True
    d = wrap(b - a)
    n = max(1, int(abs(math.degrees(d)) / step_deg))
    return all(fit.fits(x, y, a + d * k / n) for k in range(n + 1))


def sweep_hits(mx, my, pose, a, b, foot=None, pad=0.015, step_deg=3.0):
    """제자리에서 a → b (짧은 쪽) 로 돌 때 몸(foot, pad 만큼 키움)이 쓸고 가는 자리에 점(mx, my: 지도 좌표,
    지도에 없는 라이다 점만 넘길 것)이 있나 (12-16 jiu). 지도(sweep_ok)는 벽만 보므로 사람 · 다른 로봇 · 바닥 물건용.
    반환: None = 비어 있음 / 설명 문자열 (처음 닿는 각도 · 몸 기준 위치)"""
    poly = _grow([tuple(map(float, q)) for q in (foot or FOOT)], pad)
    dx = np.asarray(mx, dtype=float) - float(pose[0])
    dy = np.asarray(my, dtype=float) - float(pose[1])
    R = max(math.hypot(px, py) for px, py in poly)
    near = dx * dx + dy * dy <= R * R
    if not np.any(near):
        return None
    dx, dy = dx[near], dy[near]
    xs = np.array([p[0] for p in poly])
    ys = np.array([p[1] for p in poly])
    xs1, ys1 = np.roll(xs, -1), np.roll(ys, -1)
    d = wrap(b - a)
    n = max(1, int(math.ceil(abs(math.degrees(d)) / step_deg)))
    for k in range(1, n + 1):                                          # 지금 각도(k=0)는 빼고: 이미 몸 옆에 붙은 점은 멀어지는 쪽으로 돌면 안 닿음
        t = a + d * k / n
        c, s = math.cos(t), math.sin(t)
        bx, by = dx * c + dy * s, -dx * s + dy * c                   # 그 각도의 몸 기준
        inside = np.zeros(bx.shape, dtype=bool)
        for x0, y0, x1, y1 in zip(xs, ys, xs1, ys1):                   # 짝홀 규칙 (_inside 와 같음)
            if y0 == y1:
                continue
            cross = ((y0 > by) != (y1 > by)) & (bx < x0 + (by - y0) * (x1 - x0) / (y1 - y0))
            inside ^= cross
        if np.any(inside):
            i = int(np.flatnonzero(inside)[0])
            return f'{math.degrees(t - a):+.0f}° 돌 때 몸 앞 {bx[i] * 100:+.1f} 옆 {by[i] * 100:+.1f}cm'
    return None


def start_heading(poses, ahead=0.15):
    """경로 시작에서 ahead m 앞 점까지의 방향 (모퉁이 바로 앞에서 시작해도 첫 2 cm 방향에 속지 않게, 041 R6 134° 문제)"""
    x0, y0 = poses[0][:2]
    for x, y, _ in poses:
        if math.hypot(x - x0, y - y0) >= ahead:
            return math.atan2(y - y0, x - x0)
    return poses[-1][2] if len(poses) < 2 else math.atan2(poses[-1][1] - y0, poses[-1][0] - x0)


def progress(poses, x, y, hint=0, window=40):
    """경로에서 (x, y) 와 가장 가까운 점 번호 (hint 부터 앞쪽 window 개 안에서, 되돌아가지 않음)"""
    best, bi = None, hint
    for i in range(max(0, hint), min(len(poses), hint + window)):
        d = (poses[i][0] - x) ** 2 + (poses[i][1] - y) ** 2
        if best is None or d < best:
            best, bi = d, i
    return bi


def length(poses, i0=0):
    return sum(math.dist(poses[i][:2], poses[i + 1][:2]) for i in range(max(0, i0), len(poses) - 1))


# ---------- 좁은 줄 막다른 곳에서 되돌아가기 (12-16 mate4 F1W: 서쪽을 보고 서서 F1E 로 가라 함, 줄 안에서 못 돎) ----------

def node_index(poses, nodes):
    """노드마다 경로에서 가장 가까운 점 번호 (앞으로만 찾음)"""
    out, k = [], 0
    for n in nodes:
        k = min(range(k, len(poses)), key=lambda j: math.dist(poses[j][:2], n))
        out.append(k)
    return out


def forward_options(fit, pose, here, nodes, adj, turn_deg=30.0):
    """지금 자리(here 노드 근처)에서 앞으로 갈 수 있는 이웃 노드: 지금 방향과 turn_deg 안이거나 제자리 회전이 지도상 됨"""
    out = []
    for v in sorted(adj.get(here, ())):
        if v not in nodes:
            continue
        d = math.atan2(nodes[v][1] - pose[1], nodes[v][0] - pose[0])
        if abs(math.degrees(wrap(d - pose[2]))) <= turn_deg or sweep_ok(fit, pose[0], pose[1], pose[2], d):
            out.append(v)
    return out


def _straight(poses, k, tol_deg=20.0):
    """경로 0 ~ k 가 곧은가 (모퉁이 호 없음)"""
    if k < 2:
        return True
    a0 = math.atan2(poses[1][1] - poses[0][1], poses[1][0] - poses[0][0])
    return all(abs(math.degrees(wrap(math.atan2(poses[i + 1][1] - poses[i][1], poses[i + 1][0] - poses[i][0]) - a0))) <= tol_deg
               for i in range(k))


def plan_back(poses, node_ix, fit, stop_short=0.10):
    """경로를 뒤로 (몸은 지금처럼 경로 반대쪽을 봄) 따라가다 제자리로 돌 수 있는 첫 노드에서 멈춤. 곧은 구간만 (모퉁이 앞에서 끝).
    node_ix = 남은 노드의 경로 점 번호 (마지막 = 목표). 반환 (j, 후진 경로 [(x, y, 바라보는 방향)]) 또는 None
    j = 멈출 노드 순번 (node_ix 안). 마지막 노드면 끝까지 후진 (돌 필요 없음)"""
    if len(poses) < 2:
        return None
    for j, k in enumerate(node_ix):
        if k < 1:
            continue
        if not _straight(poses, k):
            return None                              # 곧은 줄 안에서만 후진 (모퉁이를 바구니 앞세워 돌면 Nav2 충돌 오판, 12-16 F1E → F2E)
        back = [(x, y, wrap(a + math.pi)) for x, y, a in poses[:k + 1]]
        arr = math.atan2(poses[k][1] - poses[k - 1][1], poses[k][0] - poses[k - 1][0])
        back[-1] = (back[-1][0], back[-1][1], wrap(arr + math.pi))
        bad = [i for i in range(k + 1) if fit is not None and not fit.fits(*back[i]) and fit.fits(*poses[i])]
        # 앞으로는 되는데 뒤로(몸이 반대 → 바구니가 앞장섬)는 지도에 안 들어가는 점. 앞으로도 안 들어가는 점은 지도 오차로 보고 넘김
        if bad and j == len(node_ix) - 1 and bad[0] >= 2 and length(poses[:k + 1], bad[0] - 1) <= stop_short:
            back = back[:bad[0]]                     # 끝 노드 바로 앞(stop_short 안)에서만 막힘 → 거기서 섬 (12-16 F1E: 바구니가 줄 끝 벽)
            back[-1] = (back[-1][0], back[-1][1], wrap(arr + math.pi))
            return j, back
        if bad:
            return None
        if j == len(node_ix) - 1:
            return j, back
        body = wrap(arr + math.pi)
        nxt = start_heading(poses[k:])
        if sweep_ok(fit, poses[k][0], poses[k][1], body, nxt):
            return j, back
    return None


def _forward_join(pose, remaining, fits, checked, via_radius, margin):
    """Two forward arcs join near the first node, tangent to the next leg.

    Solve both signed radii from the displacement and heading constraints.
    A small, bounded lattice keeps this suitable for the vehicle CPU. The
    first node may be rounded only inside via_radius; it is never skipped.
    """
    if len(remaining) < 2 or via_radius <= 0:
        return None
    first, following = np.asarray(remaining[0]), np.asarray(remaining[1])
    outgoing = following - first
    distance = float(np.linalg.norm(outgoing))
    if distance < 1e-6:
        return None
    outgoing /= distance
    normal = np.array([-outgoing[1], outgoing[0]])
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    rotation = np.array([[c, -s], [s, c]])

    def arc(start, radius, turn):
        steps = max(2, math.ceil(abs(radius * turn) / 0.005),
                    math.ceil(abs(turn) / math.radians(2)))
        cs, sn = math.cos(start[2]), math.sin(start[2])
        return [(start[0] + cs * radius * math.sin(a) - sn * radius * (1 - math.cos(a)),
                 start[1] + sn * radius * math.sin(a) + cs * radius * (1 - math.cos(a)),
                 wrap(start[2] + a)) for a in np.linspace(0, turn, steps + 1)]

    best, best_score = None, None
    for advance in (0.0, 0.04, 0.08):
        for lateral in (-0.09, -0.08, -0.04, 0.0, 0.04, 0.08, 0.09):
            if math.hypot(advance, lateral) > via_radius + 1e-9 or advance >= distance:
                continue
            end = first + outgoing * advance + normal * lateral
            heading = math.atan2(following[1] - end[1], following[0] - end[0])
            total = wrap(heading - yaw)
            if not math.radians(10) <= abs(total) <= math.radians(135):
                continue
            tail, _, _ = plan([tuple(end)] + list(remaining[1:]), fits[0])
            if len(tail) < 2 or abs(wrap(tail[0][2] - heading)) > math.radians(3):
                continue
            delta = rotation.T @ (end - (x, y))
            for degrees in range(7, 88, 6):
                a = math.copysign(math.radians(degrees), total)
                b = total - a
                if a * b <= 0:
                    continue
                col1 = (math.sin(a), 1 - math.cos(a))
                col2 = (math.cos(a) * math.sin(b) - math.sin(a) * (1 - math.cos(b)),
                        math.sin(a) * math.sin(b) + math.cos(a) * (1 - math.cos(b)))
                matrix = np.column_stack((col1, col2))
                if abs(float(np.linalg.det(matrix))) < 1e-9:
                    continue
                r1, r2 = np.linalg.solve(matrix, delta)
                if any(r * total <= 0 or not 0.04 <= abs(r) <= 2.0 for r in (r1, r2)):
                    continue
                path = arc(pose, r1, a)
                path.extend(arc(path[-1], r2, b)[1:])
                path.extend(tail[1:])
                if not all(f.fits_path(path[::4]) for f in fits):
                    continue
                candidate = checked(path)
                if candidate is None:
                    continue
                clearance = min(f.clearance(candidate) for f in fits)
                if clearance < margin:
                    continue
                score = clearance, -length(candidate)
                if best_score is None or score > best_score:
                    best, best_score = candidate, score
    return best


def plan_forward_exit(pose, remaining, fit, *, extra_fit=None, via_radius=0.09, margin=0.01,
                      heading_tolerance=3.0):
    """Join an exit to its remaining graph nodes while driving forward.

    Preserve the measured start heading. Every interpolated body pose must fit
    the map. A tangent arc may join the first node only when its final heading
    also joins the rest of the path. Return (poses, note), or None if an exit
    cannot be checked. The caller must stop rather than fall back to reversing.
    """
    if fit is None or pose is None or not remaining:
        return None
    x, y, yaw = pose
    forward = math.cos(yaw), math.sin(yaw)
    fits = (fit,) if extra_fit is None else (fit, extra_fit)

    def checked(poses):
        if len(poses) < 2 or abs(wrap(poses[0][2] - yaw)) > math.radians(heading_tolerance):
            return None
        poses = [(x, y, yaw)] + list(poses[1:])
        for a, b in zip(poses, poses[1:]):
            distance = math.dist(a[:2], b[:2])
            if distance < 1e-9:
                if abs(wrap(b[2] - a[2])) > 1e-6:
                    return None                 # 방향만 바꾸는 숨은 제자리 회전도 금지
                continue
            direction = math.atan2(b[1] - a[1], b[0] - a[0])
            if any(abs(wrap(direction - heading)) >= math.pi / 2
                   for heading in (a[2], b[2])):
                return None                     # 모든 구간의 이동 방향이 차량 앞 방향과 이어져야 함
        dense = [poses[0]]
        for a, b in zip(poses, poses[1:]):
            turn = wrap(b[2] - a[2])
            steps = max(1, math.ceil(math.dist(a[:2], b[:2]) / 0.005),
                        math.ceil(abs(turn) / math.radians(2)))
            for k in range(1, steps + 1):
                fraction = k / steps
                dense.append((a[0] + fraction * (b[0] - a[0]),
                              a[1] + fraction * (b[1] - a[1]),
                              wrap(a[2] + fraction * turn)))
        first_goal = remaining[0]
        join = min(range(len(dense)), key=lambda k: math.dist(dense[k][:2], first_goal))
        if any((px - x) * forward[0] + (py - y) * forward[1] < -1e-6
               for px, py, _ in dense[:join + 1]):
            return None
        if not all(f.fits_path(dense) for f in fits):
            return None
        return dense if min(f.clearance(dense) for f in fits) >= margin else None

    poses, _, _ = plan([(x, y)] + list(remaining), fit)
    candidate = checked(poses)
    if candidate:
        return candidate, '전진 출차'

    joined = _forward_join(pose, remaining, fits, checked, via_radius, margin)
    if joined is not None:
        return joined, '전진 두 원호 출차 (충전소 접근 공간 보호)'

    gx, gy = remaining[0]
    dx, dy = gx - x, gy - y
    along = forward[0] * dx + forward[1] * dy
    across = -forward[1] * dx + forward[0] * dy
    if along <= 1e-6:
        return None
    if abs(across) < 1e-6:
        arc = [(px, py, yaw) for px, py in _line((x, y), (gx, gy), 0.005)]
    else:
        angle = 2 * math.atan2(across, along)
        if abs(angle) > math.radians(120):
            return None
        radius = (along * along + across * across) / (2 * across)
        steps = max(2, math.ceil(abs(radius * angle) / 0.005))
        arc = []
        for k in range(steps + 1):
            turn = angle * k / steps
            u, v = radius * math.sin(turn), radius * (1 - math.cos(turn))
            arc.append((x + forward[0] * u - forward[1] * v,
                        y + forward[1] * u + forward[0] * v,
                        wrap(yaw + turn)))
    if len(remaining) > 1:
        tail, _, _ = plan(list(remaining), fit)
        if len(tail) < 2 or abs(wrap(tail[0][2] - arc[-1][2])) > math.radians(5):
            return None
        arc.extend(tail[1:])
    candidate = checked(arc)
    return (candidate, '접선 원호 전진 출차') if candidate else None


# ---------- Legacy reverse exit planner ----------

def _rev_arc(fit, x, y, h, goal, r, sgn, step=0.01, max_len=1.5):
    """(x, y, h) 에서 반지름 r 로 후진하며 돌다가 꼬리가 goal 을 향하면 곧게 goal 까지. [(x, y, 바라보는 방향)] 또는 None"""
    pts, L = [(x, y, h)], 0.0
    while True:
        if abs(wrap(math.atan2(goal[1] - y, goal[0] - x) + math.pi - h)) < 0.03:
            break
        if L >= max_len:
            return None
        h += sgn * step / r
        x -= step * math.cos(h)
        y -= step * math.sin(h)
        L += step
        if fit is not None and not fit.fits(x, y, h):
            return None
        pts.append((x, y, h))
    d = math.hypot(goal[0] - x, goal[1] - y)
    n = max(1, int(d / 0.02))
    for k in range(1, n + 1):
        px, py = x + (goal[0] - x) * k / n, y + (goal[1] - y) * k / n
        if fit is not None and not fit.fits(px, py, h):
            return None
        pts.append((px, py, h))
    return pts


def plan_exit(pose, goal, fit, radii=(0.08, 0.12, 0.18, 0.25), max_turn_deg=60, step_deg=5):
    """(조금 돌고) 후진 호로 goal 까지. → dict(turn_to, path, turn_deg) 또는 None. 도는 각이 작은 것 → 경로가 짧은 것.
    path 점 방향 = 로봇이 바라보는 쪽 (FollowPathReverse)"""
    x, y, yaw = pose
    for k in range(0, max_turn_deg + 1, step_deg):
        found = []
        for d in ((0,) if k == 0 else (k, -k)):
            y0 = wrap(yaw + math.radians(d))
            if not sweep_ok(fit, x, y, yaw, y0):
                continue
            for r in radii:
                for sgn in (1, -1):
                    p = _rev_arc(fit, x, y, y0, goal, r, sgn)
                    if p:
                        found.append((len(p), y0, p))
        if found:
            n, y0, p = min(found, key=lambda f: f[0])
            return dict(turn_to=y0, path=p, turn_deg=round(math.degrees(wrap(y0 - yaw)), 1))
    return None

