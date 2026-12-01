#!/usr/bin/env python3
"""
V자 인식 핵심 함수 (numpy만 사용 — PC/로봇 공통)
공통 기하 함수는 scan_geom.py (2026-11-27 병합)

좌표계 ("도킹 좌표계"):
  라이다 원래 각도를 그대로 쓴다. 이 로봇은 라이다가 180° 반대로 달려 있어
  라이다 +x = 로봇 뒤쪽. 후면 주차에서는 +x 방향(로봇 뒤)에 V가 있다.
  angle_offset_deg 로 다른 장착에도 맞출 수 있다.

출력 (VResult):
  apex        : 꼭짓점 (x, y) [m]
  dist        : 라이다 중심에서 V 축을 따라 꼭짓점까지 거리 [m] (+)
  lateral     : V 축에서 라이다 중심이 옆으로 벗어난 거리 [m] (+ = 라이다 +y 쪽)
  yaw_err     : 라이다 +x 방향과 'V 안쪽으로 들어가는 방향'의 각도 차 [rad]
                (+ = V 안쪽 방향이 +y 쪽으로 돌아가 있음)
  open_deg    : V 열린 각 [deg]
  len1, len2  : 두 변의 보이는 길이 [m]
  rms         : 직선 피팅 잔차 평균 [m]
"""
import math
from dataclasses import dataclass, field

import numpy as np

import scan_geom as geom


@dataclass
class VParams:
    angle_offset_deg: float = 0.0   # 라이다 각도에 더할 보정
    roi_deg: float = 60.0           # +x 기준 ±roi_deg 안만 봄
    r_min: float = 0.06
    r_max: float = 1.2
    gap_abs: float = 0.03           # 이웃 점 간격이 이보다 크면 다른 덩어리
    gap_k: float = 4.0              # 또는 r*dθ*gap_k 보다 클 때
    split_tol: float = 0.008        # 직선 분할 허용 오차 [m]
    min_pts: int = 6                # 한 변 최소 점 수
    arm_min: float = 0.08           # 한 변 최소 길이 [m]
    arm_max: float = 0.26           # 한 변 최대 길이 [m] (방 모서리·긴 벽 거르기) — V2: 변 18cm
    open_expected: float = 87.0     # 만든 V의 각도 [deg] — V2: 90°로 제작, 라이다 실측 85~88°
    open_tol: float = 8.0           # 허용 차 [deg]
    rms_max: float = 0.006          # 직선 잔차 상한 [m]
    corner_skip: int = 1            # 꼭짓점 근처 점 제외 개수(양쪽)
    grow_tol: float = 0.010         # 변에 붙일 점의 직선 거리 허용 [m]
    # 여러 V 가 나란히 있을 때 (2026-11-30 추가, 충전소 V 4개)
    pick: str = 'score'             # 'score' = 점수 가장 높은 V (예전 동작) / 'lateral' = 옆 오차(|lateral|)가 가장 작은 V
    track_r: float = 0.06           # prev_apex 를 주면 그 근처(이 거리 이내) 꼭짓점만 (도킹 중 옆 V 로 안 바뀌게)
    end_skip: int = 0               # 변 바깥 끝에서 버릴 점 수 (끝에 붙은 벽·옆 V 점이 섞이지 않게)
    max_lat: float = None           # |lateral| 이 이보다 큰 V 는 버림 (옆 칸 V 를 고르느니 못 찾음으로) [m]
    track_crop: float = 0.22        # prev_apex 를 주면 그 꼭짓점에서 이 거리 안의 점만 씀 (가까이 가면 점이 많아져 계산이 튐)
    track_cand: float = 0.03        # prev_apex 를 주면 꼭짓점 후보도 그 3cm 이내 점만 (한 프레임에 꼭짓점은 1cm 도 안 움직임)


@dataclass
class VResult:
    apex: tuple
    dist: float
    lateral: float
    yaw_err: float
    open_deg: float
    len1: float
    len2: float
    rms: float
    score: float
    seg1: tuple = field(default=None)  # ((x0,y0),(x1,y1)) 그리기용
    seg2: tuple = field(default=None)


def scan_to_points(ranges, angle_min, angle_inc, p: VParams):
    P, r, _, dth = geom.scan_to_points(ranges, angle_min, angle_inc, p.angle_offset_deg, p.roi_deg, p.r_min, p.r_max)
    return P, r, dth


def split_clusters(P, r, dth, p: VParams):
    return geom.split_clusters(P, r, dth, p.gap_abs, p.gap_k, 2 * p.min_pts)


split_lines = geom.split_lines
fit_line = geom.fit_line
_wrap = geom.wrap


def eval_pair(P, i1, i2, p: VParams, skip=None):
    """연속한 두 직선 구간(i1 → 꼭짓점 → i2)이 V인지 검사"""
    s = p.corner_skip if skip is None else skip
    A = P[i1[:-s] if s else i1]
    B = P[i2[s:]]
    if len(A) < p.min_pts or len(B) < p.min_pts:
        return None
    c1, d1, e1 = fit_line(A)
    c2, d2, e2 = fit_line(B)
    apex = geom.intersect(c1, d1, c2, d2)
    if apex is None:
        return None

    # 꼭짓점에서 각 변 바깥 끝으로 향하는 방향
    far1 = A[0] if np.linalg.norm(A[0] - apex) > np.linalg.norm(A[-1] - apex) else A[-1]
    far2 = B[-1] if np.linalg.norm(B[-1] - apex) > np.linalg.norm(B[0] - apex) else B[0]
    u1 = far1 - apex
    u2 = far2 - apex
    l1, l2 = np.linalg.norm(u1), np.linalg.norm(u2)
    if l1 < 1e-6 or l2 < 1e-6:
        return None
    u1 /= l1
    u2 /= l2
    open_deg = math.degrees(math.acos(np.clip(u1 @ u2, -1, 1)))

    # 꼭짓점이 실제 점 근처에 있어야 함 (외삽된 가짜 교점 거르기)
    if np.min(np.linalg.norm(P[np.r_[i1, i2]] - apex, axis=1)) > 0.03:
        return None
    if not (p.arm_min <= l1 <= p.arm_max and p.arm_min <= l2 <= p.arm_max):
        return None
    if abs(open_deg - p.open_expected) > p.open_tol:
        return None
    rms = 0.5 * (e1 + e2)
    if rms > p.rms_max:
        return None

    bis = u1 + u2                     # V가 열린 쪽(로봇 쪽) 방향
    bis /= np.linalg.norm(bis)
    # 오목한 V가 라이다를 향해야 함: 라이다는 열린 쪽에 있어야 한다
    if (np.zeros(2) - apex) @ bis <= 0:
        return None

    into = -bis                       # V 안쪽으로 들어가는 방향
    to_lidar = -apex
    dist = float(to_lidar @ bis)
    lateral = float(bis[0] * to_lidar[1] - bis[1] * to_lidar[0])
    yaw_err = _wrap(math.atan2(into[1], into[0]))

    score = (l1 + l2) - 0.02 * abs(open_deg - p.open_expected) - 20.0 * rms
    return VResult(
        apex=(float(apex[0]), float(apex[1])), dist=dist, lateral=lateral, yaw_err=yaw_err,
        open_deg=open_deg, len1=float(l1), len2=float(l2), rms=rms, score=score,
        seg1=(tuple(apex), tuple(apex + u1 * l1)), seg2=(tuple(apex), tuple(apex + u2 * l2)),
    )


def grow_side(P, order, p: VParams):
    """꼭짓점에서 바깥으로 점을 하나씩 붙여가며 같은 직선 위에 있는 점만 모은다"""
    order = order[p.corner_skip:]
    if len(order) < p.min_pts:
        return None
    keep = list(order[:p.min_pts])
    c, d, _ = fit_line(P[keep])
    n = np.array([-d[1], d[0]])
    miss = 0
    for k, i in enumerate(order[p.min_pts:]):
        if abs((P[i] - c) @ n) < p.grow_tol:
            keep.append(i)
            miss = 0
            if len(keep) % 5 == 0:
                c, d, _ = fit_line(P[keep])
                n = np.array([-d[1], d[0]])
        else:
            miss += 1
            if miss >= 2:
                break
    if p.end_skip and len(keep) - p.end_skip >= p.min_pts:
        keep = keep[:-p.end_skip]
    return np.array(keep)


def eval_corner(P, idx, ci, p: VParams):
    """cluster 안 위치 ci 를 꼭짓점으로 보고 V인지 검사"""
    left = idx[:ci + 1][::-1]     # 꼭짓점 → 한쪽 끝
    right = idx[ci:]              # 꼭짓점 → 다른 쪽 끝
    A = grow_side(P, left, p)
    B = grow_side(P, right, p)
    if A is None or B is None:
        return None
    return eval_pair(P, A[::-1], B, p, skip=0)


def detect_v(ranges, angle_min, angle_inc, p: VParams = None, prev_apex=None):
    """가장 그럴듯한 V 하나를 돌려줌. 없으면 None. (두 번째 값: 디버그용 직선 구간 목록)
    p.pick = 'lateral' 이면 V 마다 가장 좋은 후보를 모은 뒤 |lateral| 가장 작은 V 를 고름.
    prev_apex(라이다 좌표 x, y)를 주면 그 근처 꼭짓점만 봄."""
    p = p or VParams()
    P, r, dth = scan_to_points(ranges, angle_min, angle_inc, p)
    if prev_apex is not None and len(P):
        keep = np.hypot(P[:, 0] - prev_apex[0], P[:, 1] - prev_apex[1]) < p.track_crop
        P, r = P[keep], r[keep]
    best = None
    per_v = []                      # pick='lateral': V(꼭짓점 위치)별 최고 점수 후보
    segs_all = []
    for c in split_clusters(P, r, dth, p):
        rc = r[c]
        n = len(c)
        w = 3
        # 오목한 V의 꼭짓점 = 주변보다 거리가 먼 점(국소 최대)
        cands = [i for i in range(p.min_pts, n - p.min_pts)
                 if rc[i] >= rc[max(0, i - w):i + w + 1].max() - 1e-4]
        tried = set()
        for i in cands:
            for j in range(i - 2, i + 3):
                if j in tried or j < p.min_pts or j >= n - p.min_pts:
                    continue
                tried.add(j)
                # 도킹 중(prev_apex 있음): 고른 V 근처가 아닌 후보는 계산 전에 거름 (가까이 가면 점이 많아져 계산이 길어짐)
                if prev_apex is not None and math.hypot(P[c[j]][0] - prev_apex[0],
                                                        P[c[j]][1] - prev_apex[1]) > p.track_cand:
                    continue
                res = eval_corner(P, c, j, p)
                if res is None:
                    continue
                if p.max_lat is not None and abs(res.lateral) > p.max_lat:
                    continue
                if prev_apex is not None and math.hypot(res.apex[0] - prev_apex[0],
                                                        res.apex[1] - prev_apex[1]) > p.track_r:
                    continue
                if p.pick == 'lateral':
                    for k, q in enumerate(per_v):          # 같은 꼭짓점(3cm 이내)이면 점수 높은 쪽만
                        if math.hypot(q.apex[0] - res.apex[0], q.apex[1] - res.apex[1]) < 0.03:
                            if res.score > q.score:
                                per_v[k] = res
                            break
                    else:
                        per_v.append(res)
                elif best is None or res.score > best.score:
                    best = res
        segs_all.append((P[c[0]], P[c[-1]]))
    if p.pick == 'lateral' and per_v:
        best = min(per_v, key=lambda q: abs(q.lateral))
    return best, segs_all
