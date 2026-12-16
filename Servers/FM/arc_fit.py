"""041: 모퉁이마다 통로 폭에 맞는 호 반지름 고르기.

모퉁이 (들어오는 노드, 꺾는 노드, 나가는 노드) 마다 반지름 후보로 2 cm 점 경로를 만들어
바구니형 몸(꼬리 17 cm 포함) 둘레가 벽에서 가장 멀리 떨어지는 반지름을 고른다.
여유가 거의 같으면(5 mm 안) 큰 반지름 — 큰 호일수록 Nav2 RPP 가 잘 따라감.
12-16 T2(TM → T2 → E1): 반지름 8.5 cm 여유 약 2 cm · 16 cm 여유 약 3 cm.
지도 거리 변환은 한 번만 계산하고, 모퉁이 결과는 저장해 두고 다시 쓴다.
"""

from __future__ import annotations

import math

import numpy as np

import graph_path
from footprint import FOOT, PAD, _grow

RADII = tuple(round(0.04 + 0.02 * k, 2) for k in range(14))     # 4 ~ 30 cm
REACH = 0.5                                                       # 모퉁이 앞뒤로 볼 거리 (m)
TIE = 0.005


class ArcFit:
    def __init__(self, fit):
        from scipy.ndimage import distance_transform_edt
        wall = np.zeros((fit.h, fit.w), dtype=bool)
        for j in range(fit.h):
            for i in range(fit.w):
                v = fit.px[i, j]
                if fit.neg:
                    v = 255 - v
                wall[j, i] = v < 250
        self.dt = distance_transform_edt(~wall) * fit.res          # 벽까지 거리 (m), 행 = 위에서부터
        self.res, self.ox, self.oy, self.h = fit.res, fit.ox, fit.oy, fit.h
        poly = _grow(FOOT, PAD)
        out = []
        for (x0, y0), (x1, y1) in zip(poly, poly[1:] + poly[:1]):   # 몸 둘레 1 cm 간격
            n = max(1, int(math.dist((x0, y0), (x1, y1)) / 0.01))
            out += [(x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n) for k in range(n)]
        self.outline = np.array(out).T
        self.cache = {}

    def clearance(self, poses) -> float:
        """[(x, y, yaw)] 모두에서 몸 둘레가 벽에서 떨어진 가장 작은 거리 (m). 지도 밖 = 0"""
        if not poses:
            return 0.0
        p = np.asarray(poses, dtype=float)
        c, s = np.cos(p[:, 2])[:, None], np.sin(p[:, 2])[:, None]
        bx, by = self.outline
        mx = p[:, 0][:, None] + c * bx - s * by
        my = p[:, 1][:, None] + s * bx + c * by
        fx = (mx - self.ox) / self.res - 0.5                     # 칸 가운데 기준 → 사이 값은 이웃 4칸으로 (1 cm 계단 없앰)
        fy = (my - self.oy) / self.res - 0.5
        i0, j0 = np.floor(fx).astype(int), np.floor(fy).astype(int)
        tx, ty = fx - i0, fy - j0
        H, W = self.dt.shape
        if i0.min() < 0 or j0.min() < 0 or i0.max() + 1 >= W or j0.max() + 1 >= H:
            return 0.0
        def at(ii, jj):
            return self.dt[self.h - 1 - jj, ii]
        d = (at(i0, j0) * (1 - tx) * (1 - ty) + at(i0 + 1, j0) * tx * (1 - ty)
             + at(i0, j0 + 1) * (1 - tx) * ty + at(i0 + 1, j0 + 1) * tx * ty)
        return float(d.min())

    @staticmethod
    def _trim(b, a):
        L = math.dist(a, b)
        if L <= REACH:
            return tuple(a)
        return (b[0] + (a[0] - b[0]) * REACH / L, b[1] + (a[1] - b[1]) * REACH / L)

    def best_radius(self, a, b, c):
        """→ (반지름 m, 여유 m). 곧게 지나가는 노드면 (None, None)"""
        u = math.atan2(b[1] - a[1], b[0] - a[0]); v = math.atan2(c[1] - b[1], c[0] - b[0])
        if abs(math.remainder(v - u, math.tau)) < 0.15:
            return None, None
        key = tuple(round(t, 3) for t in (*a, *b, *c))
        if key in self.cache:
            return self.cache[key]
        a2, c2 = self._trim(b, a), self._trim(b, c)
        best = None
        for r in RADII:
            d = graph_path.dense_path([a2, tuple(b), c2], radii=[r] * 3, long_arc=True)
            m = self.clearance([(x, y, t) for (x, y), t in zip(d, graph_path.yaws(d))])
            if best is None or m > best[1] + TIE or (abs(m - best[1]) <= TIE and r > best[0]):
                best = (r, m)
        self.cache[key] = best
        return best
