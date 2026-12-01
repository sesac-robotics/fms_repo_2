#!/usr/bin/env python3
"""
라이다 스캔 공통 기하 함수 (numpy만 사용 — PC/로봇 공통)
V 인식(vdock_core.py)과 선반 인식(sdock_core.py)이 같이 쓴다.

좌표: 라이다 원래 각도 + angle_offset_deg. 이 로봇은 라이다가 180° 반대로 달려 있어
      라이다 +x = 로봇 뒤쪽 (후면 도킹 대상은 +x 쪽).
"""
import math

import numpy as np


def wrap(x):
    """각도를 −π~π 로"""
    return (x + math.pi) % (2 * math.pi) - math.pi


def scan_to_points(ranges, angle_min, angle_inc, angle_offset_deg, roi_deg, r_min, r_max):
    """ROI(+x 기준 ±roi_deg, r_min~r_max) 안의 점을 각도 순으로.
    반환: P (N×2 xy), r (거리), a (각도), dth (각도 간격 크기)"""
    r = np.asarray(ranges, dtype=np.float64)
    a = angle_min + np.arange(len(r)) * angle_inc + math.radians(angle_offset_deg)
    a = (a + math.pi) % (2 * math.pi) - math.pi
    ok = np.isfinite(r) & (r > r_min) & (r < r_max) & (np.abs(a) < math.radians(roi_deg))
    r, a = r[ok], a[ok]
    o = np.argsort(a)
    r, a = r[o], a[o]
    return np.c_[r * np.cos(a), r * np.sin(a)], r, a, abs(angle_inc)


def split_clusters(P, r, dth, gap_abs, gap_k, min_len):
    """이웃 점 간격이 max(gap_abs, r·dθ·gap_k)보다 크면 끊어서 덩어리로. min_len 점 미만 덩어리는 버림"""
    if len(P) == 0:
        return []
    d = np.linalg.norm(np.diff(P, axis=0), axis=1)
    thr = np.maximum(gap_abs, r[1:] * dth * gap_k)
    cuts = np.where(d > thr)[0] + 1
    return [c for c in np.split(np.arange(len(P)), cuts) if len(c) >= min_len]


def split_lines(P, idx, tol, out):
    """재귀 분할: 끝점 잇는 선에서 가장 먼 점에서 자름 → 직선 구간 index 목록"""
    if len(idx) < 3:
        out.append(idx)
        return
    a, b = P[idx[0]], P[idx[-1]]
    ab = b - a
    n = np.linalg.norm(ab)
    if n < 1e-9:
        out.append(idx)
        return
    Q = P[idx] - a
    dist = np.abs(ab[0] * Q[:, 1] - ab[1] * Q[:, 0]) / n
    k = int(np.argmax(dist))
    if dist[k] > tol and 0 < k < len(idx) - 1:
        split_lines(P, idx[:k + 1], tol, out)
        split_lines(P, idx[k:], tol, out)
    else:
        out.append(idx)


def fit_line(Q):
    """주성분 직선 피팅 → (중심 c, 방향 d, 잔차 rms)"""
    c = Q.mean(axis=0)
    _, _, vt = np.linalg.svd(Q - c)
    d = vt[0]
    res = (Q - c) @ vt[1]
    return c, d, float(np.sqrt((res ** 2).mean()))


def merge_collinear(P, segs, tol):
    """잡음 때문에 잘게 쪼개진 이웃 구간을, 합쳐도 직선이면 다시 합친다"""
    out = [np.asarray(segs[0])]
    for s in segs[1:]:
        s = np.asarray(s)
        cand = np.unique(np.r_[out[-1], s])
        if len(cand) >= 3:
            _, _, rms = fit_line(P[cand])
            c, d, _ = fit_line(P[cand])
            n = np.array([-d[1], d[0]])
            if rms < tol * 0.5 and np.max(np.abs((P[cand] - c) @ n)) < tol:
                out[-1] = cand
                continue
        out.append(s)
    return out


def intersect(c1, d1, c2, d2):
    """두 직선(점 c, 방향 d)의 교점. 거의 평행이면 None"""
    M = np.c_[d1, -d2]
    if abs(np.linalg.det(M)) < 1e-6:
        return None
    t = np.linalg.solve(M, c2 - c1)
    return c1 + t[0] * d1
