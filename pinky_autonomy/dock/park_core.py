#!/usr/bin/env python3
"""
주차장 V 여러 개가 가로로 붙어 있을 때 (2026-12-04, numpy만)

배치: 한 변 12.5cm·90° V 4개를 1~2cm 틈으로 나란히 (꼭짓점 간격 약 18cm, 실측 스캔 12-04 11:44~11:53).
라이다에는 V 가 '/\\/\\/\\/\\' 처럼 이어진 지그재그로 보임 → 오목한 꺾임 = V 꼭짓점, 볼록한 꺾임 = V 사이 이음.

vdock_core.detect_v(꼭짓점에서 한 점씩 변을 키움)는 붙은 V 에서 한쪽 변이 3~4cm 에서 멈춰 V 를 자주 놓침
(12-04 스캔 13장 중 여러 장) → 여기서는 덩어리를 직선 구간으로 나눈 뒤 이웃한 두 구간이 오목하게 만나면 V 로 봄.

  - 360° 를 한 번에 봄 (로봇이 어느 방향이든)
  - 처음 찾을 때: **빈 V 중 라이다 → V 입구 가운데가 가장 가까운 것**.
    빈 V = V 안쪽(두 변 사이, 변에서 1cm 넘게 떨어진 곳)과 입구 앞 12cm 에 물체 없음 (텀블러·주차된 로봇)
  - 도킹 중(prev_apex): 직전 꼭짓점 6cm 안의 V 만 (우리가 들어가는 V 라 빈 V 검사 안 함)

출력은 vdock_core.VResult 와 같음 (dist = 라이다 → 꼭짓점, V 축 방향 / lateral / yaw_err 부호 규칙도 같음)
"""
import math
from dataclasses import dataclass

import numpy as np

import scan_geom as geom
from vdock_core import VResult


@dataclass
class RowParams:
    angle_offset_deg: float = 0.0
    r_min: float = 0.06
    r_max: float = 1.2
    gap_abs: float = 0.03
    gap_k: float = 4.0
    min_pts: int = 5             # 한 변 최소 점 수
    split_tol: float = 0.006     # 직선 분할 허용 오차 [m]
    arm_nom: float = 0.125       # 만든 V 한 변 [m] (빈 V 검사·입구 위치 계산용)
    arm_min: float = 0.07        # 긴 쪽 변 최소 보이는 길이 [m] (실측 9~13cm)
    arm_short: float = 0.04      # 짧은 쪽 변 최소 (비스듬히 보거나 한쪽이 가려질 때)
    arm_max: float = 0.17
    open_expected: float = 89.0  # 90° 로 만든 V 가 실측 83~94° (12-04)
    open_tol: float = 10.0
    rms_max: float = 0.004
    near: float = 0.025          # 꼭짓점(두 직선 교점)이 실제 점에서 이 거리 안
    occ_margin: float = 0.01     # 빈 V 검사: 변에서 이만큼 안쪽부터
    occ_front: float = 0.12      # 빈 V 검사: 입구 앞 이 거리까지
    occ_pts: int = 3             # 이 점 수 이상이면 찬 V
    track_r: float = 0.06
    track_crop: float = 0.30
    # 지정 V (12-14 충전 칸): 'near' = 빈 V 중 입구가 가장 가까운 것 (예전) / 'lateral' = 로봇이 V 축에서 옆으로
    # 가장 적게 벗어난 것 (충전 칸 앞 CA 줄에 맞춰 선 뒤 바로 뒤의 V). max_lat 넘게 옆 · max_yaw 넘게 틀어진 V 는 버림
    pick: str = 'near'
    max_lat: float = None        # [m] 충전 칸 간격 17 ~ 18cm 의 절반 아래 (옆 칸 V 를 고르느니 못 찾음)
    max_yaw: float = None        # [도] V 가 로봇 바로 뒤에 있어야 (정렬 뒤 도킹)


def _points(ranges, angle_min, angle_inc, p):
    """360° 점을 각도 순으로. ±180° 에서 끊으면 로봇 정면(라이다 180°)의 V 가 두 덩어리로 갈라짐 (12-04 스캔 6)
    → 이웃 점 사이가 가장 먼 곳에서 끊도록 돌림"""
    P, r, _, dth = geom.scan_to_points(ranges, angle_min, angle_inc, p.angle_offset_deg, 180.0, p.r_min, p.r_max)
    if len(P) > 2:
        d = np.linalg.norm(np.diff(np.r_[P, P[:1]], axis=0), axis=1)   # 마지막 → 처음 (감음) 포함
        k = int(np.argmax(d)) + 1
        P, r = np.roll(P, -k, axis=0), np.roll(r, -k)
    return P, r, dth


def _segments(P, cl, p):
    segs = []
    geom.split_lines(P, cl, p.split_tol, segs)
    segs = geom.merge_collinear(P, segs, p.split_tol * 1.5)
    out = []
    for j, s in enumerate(segs):           # 꺾임 점은 양쪽에 다 들어 있음 → 한 점씩 뺌 (모서리 둥근 부분)
        s = np.asarray(s)
        if len(s) > p.min_pts + 1 and j > 0:
            s = s[1:]
        if len(s) > p.min_pts + 1 and j < len(segs) - 1:
            s = s[:-1]
        out.append(s)
    return out


def _pair(P, A_idx, B_idx, p):
    """이웃한 두 직선 구간이 라이다 쪽으로 열린 V 인지"""
    if len(A_idx) < p.min_pts or len(B_idx) < p.min_pts:
        return None
    A, B = P[A_idx], P[B_idx]
    c1, d1, e1 = geom.fit_line(A)
    c2, d2, e2 = geom.fit_line(B)
    if e1 > p.rms_max or e2 > p.rms_max:
        return None
    apex = geom.intersect(c1, d1, c2, d2)
    if apex is None:
        return None
    far1 = A[0] if np.linalg.norm(A[0] - apex) > np.linalg.norm(A[-1] - apex) else A[-1]
    far2 = B[-1] if np.linalg.norm(B[-1] - apex) > np.linalg.norm(B[0] - apex) else B[0]
    u1, u2 = far1 - apex, far2 - apex
    l1, l2 = float(np.linalg.norm(u1)), float(np.linalg.norm(u2))
    if min(l1, l2) < p.arm_short or max(l1, l2) < p.arm_min or max(l1, l2) > p.arm_max:
        return None
    u1, u2 = u1 / l1, u2 / l2
    open_deg = math.degrees(math.acos(np.clip(u1 @ u2, -1, 1)))
    if abs(open_deg - p.open_expected) > p.open_tol:
        return None
    if np.min(np.linalg.norm(np.r_[A, B] - apex, axis=1)) > p.near:
        return None
    bis = u1 + u2
    bis /= np.linalg.norm(bis)
    if (-apex) @ bis <= 0:                 # 라이다가 열린 쪽에 있어야 (오목)
        return None
    to_lidar = -apex
    dist = float(to_lidar @ bis)
    lateral = float(bis[0] * to_lidar[1] - bis[1] * to_lidar[0])
    yaw_err = geom.wrap(math.atan2(-bis[1], -bis[0]))
    rms = 0.5 * (e1 + e2)
    score = (l1 + l2) - 0.02 * abs(open_deg - p.open_expected) - 20.0 * rms
    res = VResult(apex=(float(apex[0]), float(apex[1])), dist=dist, lateral=lateral, yaw_err=yaw_err,
                  open_deg=open_deg, len1=l1, len2=l2, rms=rms, score=score,
                  seg1=(tuple(apex), tuple(apex + u1 * l1)), seg2=(tuple(apex), tuple(apex + u2 * l2)))
    return res, apex, u1, u2, bis


def occupied(P_all, apex, u1, u2, bis, p):
    """V 안쪽 또는 입구 앞 occ_front 안에 물체 점이 occ_pts 개 이상이면 True"""
    half = math.radians(45.0)
    # 실제 열린 각으로 입구 깊이·반폭
    cos_h = float(np.clip(u1 @ bis, -1, 1))
    depth = p.arm_nom * cos_h
    half_w = p.arm_nom * math.sqrt(max(0.0, 1 - cos_h * cos_h))
    Q = P_all - apex
    ax = Q @ bis                                   # 꼭짓점 → 입구 쪽 거리
    side = Q @ np.array([-bis[1], bis[0]])         # 축에서 옆
    n1 = np.array([-u1[1], u1[0]])
    n2 = np.array([-u2[1], u2[0]])
    if n1 @ bis < 0:
        n1 = -n1
    if n2 @ bis < 0:
        n2 = -n2
    inside = (Q @ n1 > p.occ_margin) & (Q @ n2 > p.occ_margin) & (ax < depth)
    front = (ax >= depth) & (ax < depth + p.occ_front) & (np.abs(side) < half_w - p.occ_margin)
    return int((inside | front).sum()) >= p.occ_pts


def detect_v_row(ranges, angle_min, angle_inc, p: RowParams = None, prev_apex=None):
    """V 하나 (VResult) 와 디버그 선분. 없으면 (None, segs)"""
    p = p or RowParams()
    P, r, dth = _points(ranges, angle_min, angle_inc, p)
    P_all = P
    if prev_apex is not None and len(P):
        keep = np.hypot(P[:, 0] - prev_apex[0], P[:, 1] - prev_apex[1]) < p.track_crop
        P, r = P[keep], r[keep]
    segs_draw = []
    cands = []
    for cl in geom.split_clusters(P, r, dth, p.gap_abs, p.gap_k, 2 * p.min_pts):
        segs = _segments(P, cl, p)
        for s in segs:
            if len(s) >= 2:
                segs_draw.append((tuple(P[s[0]]), tuple(P[s[-1]])))
        for j in range(len(segs) - 1):
            got = _pair(P, segs[j], segs[j + 1], p)
            if got is None:
                continue
            res = got[0]
            if any(math.hypot(q[0].apex[0] - res.apex[0], q[0].apex[1] - res.apex[1]) < 0.03 for q in cands):
                continue
            cands.append(got)
    best = None
    if prev_apex is not None:
        for res, *_ in cands:
            jump = math.hypot(res.apex[0] - prev_apex[0], res.apex[1] - prev_apex[1])
            if jump <= p.track_r and (best is None or jump < best[1]):
                best = (res, jump)
        return (best[0] if best else None), segs_draw
    for res, apex, u1, u2, bis in cands:
        if p.max_lat is not None and abs(res.lateral) > p.max_lat:
            continue
        if p.max_yaw is not None and abs(math.degrees(res.yaw_err)) > p.max_yaw:
            continue
        if occupied(P_all, apex, u1, u2, bis, p):
            continue
        if p.pick == 'lateral':
            d = abs(res.lateral)
        else:
            cos_h = float(np.clip(u1 @ bis, -1, 1))
            mouth = apex + bis * p.arm_nom * cos_h           # 입구 가운데
            d = float(np.hypot(*mouth))
        if best is None or d < best[1]:
            best = (res, d)
    return (best[0] if best else None), segs_draw


def all_v(ranges, angle_min, angle_inc, p: RowParams = None):
    """시험·화면용: 찾은 V 모두 [(VResult, 찬 V 여부)]"""
    p = p or RowParams()
    P, r, dth = _points(ranges, angle_min, angle_inc, p)
    out = []
    for cl in geom.split_clusters(P, r, dth, p.gap_abs, p.gap_k, 2 * p.min_pts):
        segs = _segments(P, cl, p)
        for j in range(len(segs) - 1):
            got = _pair(P, segs[j], segs[j + 1], p)
            if got is None:
                continue
            res, apex, u1, u2, bis = got
            if any(math.hypot(q[0].apex[0] - res.apex[0], q[0].apex[1] - res.apex[1]) < 0.03 for q in out):
                continue
            out.append((res, occupied(P, apex, u1, u2, bis, p)))
    return out
