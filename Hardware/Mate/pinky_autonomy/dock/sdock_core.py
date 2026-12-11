#!/usr/bin/env python3
"""
선반 앞면 인식 핵심 함수 (numpy만 사용 — PC/로봇 공통)

vdock_core.py 와 같은 좌표계·같은 출력 의미를 쓴다 → vdock_ctrl.py 를 그대로 재사용.
  라이다 원래 각도 그대로 (이 로봇은 라이다 +x = 로봇 뒤). 후면 주차에서 선반은 +x 쪽.

인식 방법:
  1) 뒤쪽 ±roi_deg 안의 점 → 거리 끊김으로 덩어리 → 덩어리마다 직선 구간으로 분할
  2) 길이가 선반 폭(30cm)에 맞고, 라이다를 향하고, 직선 잔차가 작은 구간 = 앞면 후보
  3) 앞면 양 끝 바깥 점이 '앞면보다 뒤'에 있어야 함 (튀어나온 면 = 선반 앞면, 오목한 곳은 제외)
  4) 꼭지점: 옆면이 보이면 앞면·옆면 직선 교점, 안 보이면 앞면 직선 위 끝점
  5) 두 꼭지점 간격(측정 폭)도 폭 조건 검사

출력 (ShelfResult) — VResult 와 같은 이름:
  apex     : 앞면 가운데 (x, y) [m]  (= 두 꼭지점의 중점)
  dist     : 라이다 중심 → 앞면 직선까지 수직 거리 [m]
  lateral  : 선반 중심축(앞면 가운데에서 수직으로 나온 선)에서 라이다가 옆으로 벗어난 거리 [m]
             (+ = 로봇 기준 왼쪽 — vdock 과 같은 부호)
  yaw_err  : 라이다 +x 와 '선반 쪽으로 들어가는 방향'의 각도 차 [rad] (vdock 과 같은 부호)
  width    : 측정한 앞면 폭 [m]
  corners  : ((x1,y1), (x2,y2)) 꼭지점 두 개
  corner_src : 꼭지점을 구한 방법 ('LL' = 양쪽 다 옆면 교점, 'EE' = 양쪽 다 끝점, 'LE'/'EL')
"""
import math
from dataclasses import dataclass, field

import numpy as np

import scan_geom as geom


@dataclass
class ShelfParams:
    angle_offset_deg: float = 0.0   # 라이다 각도에 더할 보정 (후면 주차 = 0)
    roi_deg: float = 70.0           # +x 기준 ±roi_deg 안만 봄
    r_min: float = 0.06
    r_max: float = 1.2
    gap_abs: float = 0.03           # 이웃 점 간격이 이보다 크면 다른 덩어리
    gap_k: float = 4.0              # 또는 r*dθ*gap_k 보다 클 때
    split_tol: float = 0.008        # 직선 분할 허용 오차 [m]
    min_pts: int = 6                # 앞면 최소 점 수
    side_min_pts: int = 4           # 옆면을 꼭지점 계산에 쓸 최소 점 수
    width: float = 0.30             # 선반 폭 [m]
    width_tol: float = 0.04         # 허용 차 [m]
    depth: float = 0.15             # 선반 깊이 [m] (그리기·옆면 길이 검사용)
    rms_max: float = 0.006          # 앞면 직선 잔차 상한 [m]
    front_tol: float = 0.012        # 앞면 끝 바깥 점이 앞면보다 이만큼 이상 앞(라이다 쪽)이면 탈락
    look_out: int = 6               # 앞면 끝 바깥 몇 점을 검사할지
    max_view_deg: float = 75.0      # 앞면을 너무 비스듬히 보면(법선과 시선 각) 탈락
    max_lat: float = 0.20           # 선반 중심축에서 이보다 멀리 벗어난 후보는 무시 (다른 물체·이웃 선반 거르기)
    edge_margin_deg: float = 3.0    # 앞면 끝이 ROI 경계에 붙어 있으면(잘린 면) 탈락
    open_front: bool = False        # 앞이 열린 선반(라이다 높이에 앞판 없음) → detect_open_shelf 사용
    side_t: float = 0.01            # 열린 선반: 옆판 두께 [m] (옆판 중심 간격 = width - side_t)
    divider_t: float = 0.0          # 가운데 가림막 두께 [m]. 0 = 가림막 없음 → 예전 열린 선반 인식 (2026-12-02 추가)
    bay: str = 'left'               # 가림막 있을 때 도킹할 칸: 'left' | 'right' (선반을 정면에서 바라볼 때)


@dataclass
class ShelfResult:
    apex: tuple
    dist: float
    lateral: float
    yaw_err: float
    width: float
    rms: float
    score: float
    corners: tuple = field(default=None)
    corner_src: str = ''
    n_pts: int = 0
    seg1: tuple = field(default=None)   # 앞면 (그리기용)
    seg2: tuple = field(default=None)   # 중심축 (그리기용)


def scan_to_points(ranges, angle_min, angle_inc, p: ShelfParams):
    return geom.scan_to_points(ranges, angle_min, angle_inc, p.angle_offset_deg, p.roi_deg, p.r_min, p.r_max)


def split_clusters(P, r, dth, p: ShelfParams):
    return geom.split_clusters(P, r, dth, p.gap_abs, p.gap_k, 3)


_wrap = geom.wrap
split_lines = geom.split_lines
merge_collinear = geom.merge_collinear
fit_line = geom.fit_line
_intersect = geom.intersect


def _corner_from_side(P, side_idx, c, d, end_pt, p: ShelfParams):
    """옆면 구간이 앞면과 거의 수직이면 두 직선 교점을 꼭지점으로"""
    if side_idx is None or len(side_idx) < p.side_min_pts:
        return None
    Q = P[side_idx]
    c2, d2, e2 = fit_line(Q)
    if e2 > p.rms_max:
        return None
    ang = math.degrees(math.acos(min(1.0, abs(float(d @ d2)))))
    if ang < 65.0:
        return None
    x = _intersect(c, d, c2, d2)
    if x is None or np.linalg.norm(x - end_pt) > 0.025:
        return None
    return x


def eval_face(P, segs, k, p: ShelfParams):
    idx = segs[k]
    if len(idx) < p.min_pts:
        return None
    Q = P[idx]
    c, d, rms = fit_line(Q)
    if rms > p.rms_max:
        return None
    # 법선은 라이다 쪽을 향하게
    n = np.array([-d[1], d[0]])
    if (-c) @ n < 0:
        n = -n
    # 너무 비스듬히 보이는 면은 제외
    view = math.degrees(math.acos(np.clip((-c) @ n / (np.linalg.norm(c) + 1e-9), -1, 1)))
    if view > p.max_view_deg:
        return None
    # ROI 경계에서 잘린 면은 진짜 끝이 아님
    lim = math.radians(p.roi_deg - p.edge_margin_deg)
    for i_end in (idx[0], idx[-1]):
        if abs(math.atan2(P[i_end][1], P[i_end][0])) > lim:
            return None
    t = (Q - c) @ d
    e1 = c + d * t.min()
    e2 = c + d * t.max()
    length = float(t.max() - t.min())
    if not (p.width - p.width_tol - 0.03 <= length <= p.width + p.width_tol):
        return None

    # 앞면 양 끝 바깥 점 검사 (각도 순서상 이웃 점들)
    i0, i1 = idx[0], idx[-1]
    for lo, hi in ((max(0, i0 - p.look_out), i0), (i1 + 1, min(len(P), i1 + 1 + p.look_out))):
        if hi <= lo:
            continue
        s = (P[lo:hi] - c) @ n      # + = 앞면보다 라이다 쪽(앞)
        along = (P[lo:hi] - c) @ d
        # 앞면 연장선 바로 바깥에 '앞에 있는' 점이 있으면 = 오목/다른 물체 → 탈락
        near = np.abs(along) < (length / 2 + 0.10)
        if np.any((s > p.front_tol) & near):
            return None

    # 꼭지점: 이웃 구간이 옆면이면 교점, 아니면 끝점
    # 끝점은 마지막으로 맞은 점이라 실제 모서리보다 평균 '점 간격의 절반'만큼 안쪽 → 그만큼 바깥으로 보정
    ts = np.sort(t)
    e1 = e1 - d * 0.5 * float(ts[1] - ts[0])
    e2 = e2 + d * 0.5 * float(ts[-1] - ts[-2])
    first_pt = P[i0]
    last_pt = P[i1]
    # t.min/t.max 끝이 각도 순서 첫/마지막 점 중 어느 쪽인지
    tf = float((first_pt - c) @ d)
    end_first = e1 if abs(tf - t.min()) < abs(tf - t.max()) else e2
    end_last = e2 if end_first is e1 else e1
    side_prev = segs[k - 1] if k - 1 >= 0 else None
    side_next = segs[k + 1] if k + 1 < len(segs) else None
    cf = _corner_from_side(P, side_prev, c, d, end_first, p)
    cl = _corner_from_side(P, side_next, c, d, end_last, p)
    src = ('L' if cf is not None else 'E') + ('L' if cl is not None else 'E')
    cf = end_first if cf is None else cf
    cl = end_last if cl is None else cl
    width = float(np.linalg.norm(cl - cf))
    if abs(width - p.width) > p.width_tol:
        return None

    mid = 0.5 * (cf + cl)
    into = -n
    to_lidar = -mid
    dist = float((-c) @ n)
    lateral = float(n[0] * to_lidar[1] - n[1] * to_lidar[0])
    yaw_err = _wrap(math.atan2(into[1], into[0]))
    if abs(lateral) > p.max_lat:
        return None
    # 여러 선반이 보이면 '자기 축에서 가장 덜 벗어난' 선반 = 로봇이 마주한 선반
    score = -abs(lateral) - 0.1 * dist - 5.0 * abs(width - p.width) - 20.0 * rms
    return ShelfResult(
        apex=(float(mid[0]), float(mid[1])), dist=dist, lateral=lateral, yaw_err=yaw_err,
        width=width, rms=rms, score=score,
        corners=((float(cf[0]), float(cf[1])), (float(cl[0]), float(cl[1]))), corner_src=src,
        n_pts=len(idx),
        seg1=(tuple(cf), tuple(cl)), seg2=(tuple(mid), tuple(mid + n * (dist + 0.1))),
    )


def _segments(P, r, dth, p):
    out = []
    for cl in split_clusters(P, r, dth, p):
        segs = []
        split_lines(P, cl, p.split_tol, segs)
        out += merge_collinear(P, segs, p.split_tol * 1.5)
    return out


def detect_open_shelf(ranges, angle_min, angle_inc, p: ShelfParams, prev_apex=None, track_max=0.10):
    """앞이 열린 선반.

    라이다 높이에서 보이는 것: 뒤판(또는 뒤판에 붙은 벽) 직선 + 양쪽 옆판(안쪽 면·앞 모서리).
      1) 라이다를 향한 긴 직선(20cm 이상) = 뒤판 후보 → 각도(yaw)와 뒤판 거리
      2) 그 직선보다 3cm~(깊이+2.5cm) 앞에 있는 점 = 옆판 점 → 직선 방향 위치로 묶음
      3) 간격이 (폭 − 옆판 두께)인 묶음 한 쌍 = 이 선반의 두 옆판 → 가운데 = 선반 중심축
         (도킹 중 prev_apex 가 있으면 옆판 하나만 보여도 폭으로 중심 추정)
      4) 앞면 = 뒤판에서 깊이(p.depth = 앞 모서리→뒤판 안쪽 면)만큼 라이다 쪽
    """
    P, r, a, dth = scan_to_points(ranges, angle_min, angle_inc, p)
    if len(P) < p.min_pts:
        return None, []
    best = None
    segs_draw = []
    gap_w = p.width - p.side_t
    for seg in _segments(P, r, dth, p):
        seg = np.asarray(seg)
        if len(seg) >= 2:
            segs_draw.append((tuple(P[seg[0]]), tuple(P[seg[-1]])))
        if len(seg) < p.min_pts:
            continue
        c, d, rms = fit_line(P[seg])
        if rms > p.rms_max:
            continue
        tq = (P[seg] - c) @ d
        if np.ptp(tq) < 0.20:
            continue
        n = np.array([-d[1], d[0]])
        if (-c) @ n < 0:
            n = -n
        s_all = (P - c) @ n
        t_all = (P - c) @ d
        on_line = np.abs(s_all) < 0.012
        side = (s_all > 0.03) & (s_all < p.depth + 0.025) & (t_all > tq.min() - 0.05) & (t_all < tq.max() + 0.05)
        if side.sum() < 2:
            continue
        ts = np.sort(t_all[side])
        groups = np.split(ts, np.where(np.diff(ts) > 0.05)[0] + 1)
        cents = [float(np.median(g)) for g in groups if np.ptp(g) < 0.04]   # 옆판은 직선 방향으로 얇아야 함
        cand = []
        for i in range(len(cents)):
            for j in range(i + 1, len(cents)):
                if abs(abs(cents[j] - cents[i]) - gap_w) < 0.03:
                    cand.append((0.5 * (cents[i] + cents[j]), 2))
        if prev_apex is not None:
            for ci in cents:
                for sgn in (-1, 1):
                    cand.append((ci + sgn * gap_w / 2, 1))
        for tm, nsides in cand:
            # 두 옆판 사이에 뒤판이 실제로 있어야 함 (절반 이상 덮임)
            inside = on_line & (np.abs(t_all - tm) < gap_w / 2 - 0.01)
            if inside.sum() < p.min_pts:
                continue
            cover = np.ptp(t_all[inside]) / (gap_w - 0.02)
            if cover < 0.5:
                continue
            # 선반 안(옆판 사이, 뒤판 앞 ~ 앞면)에 다른 물체가 있으면 안 됨
            inner = (np.abs(t_all - tm) < gap_w / 2 - 0.02) & (s_all > 0.02) & (s_all < p.depth - 0.01)
            if inner.sum() > 1:
                continue
            back_mid = c + d * tm
            mid = back_mid + n * p.depth
            into = -n
            to_lidar = -mid
            dist = float((-c) @ n) - p.depth
            lateral = float(n[0] * to_lidar[1] - n[1] * to_lidar[0])
            if abs(lateral) > p.max_lat or dist < -0.02:
                continue
            yaw_err = _wrap(math.atan2(into[1], into[0]))
            cf = mid - d * p.width / 2
            cl = mid + d * p.width / 2
            if prev_apex is not None:
                jump = math.hypot(mid[0] - prev_apex[0], mid[1] - prev_apex[1])
                if jump > track_max:
                    continue
                score = -jump + 0.01 * nsides
            else:
                if nsides < 2:
                    continue
                score = -abs(lateral) - 0.1 * dist - 20.0 * rms
            if best is None or score > best.score:
                best = ShelfResult(
                    apex=(float(mid[0]), float(mid[1])), dist=dist, lateral=lateral, yaw_err=yaw_err,
                    width=p.width, rms=rms, score=score,
                    corners=((float(cf[0]), float(cf[1])), (float(cl[0]), float(cl[1]))),
                    corner_src=f'U{nsides}', n_pts=int(inside.sum()),
                    seg1=(tuple(cf), tuple(cl)), seg2=(tuple(mid), tuple(mid + n * (dist + 0.1))),
                )
    return best, segs_draw


def detect_open_bay(ranges, angle_min, angle_inc, p: ShelfParams, prev_apex=None, track_max=0.10,
                    hint=None, hint_max=0.07, info=None, relax=False):
    """앞이 열리고 가운데 가림막이 있는 선반의 한 칸 (2026-12-02).

    선반 = 옆판 | 칸 | 가림막 | 칸 | 옆판. 결과(apex·dist·lateral·corners)는 p.bay 칸 기준.
      1) 라이다를 향한 직선 = 뒤판 후보. 가림막이 뒤판을 두 토막으로 나누므로 같은 직선 위(±5mm) 점을 다시 모음
      2) 그 직선보다 3cm~(깊이+2.5cm) 앞의 얇은 점 묶음 = 옆판·가림막
      3) 처음 잡을 때: 양 옆판 쌍(간격 = 폭 − 옆판 두께) → 선반 가운데 → p.bay 쪽으로 (가림막 반 + 칸 반)
         p.bay == 'auto': 양쪽 칸 모두 후보, 빈 칸(칸 안·입구 앞 12cm 에 물체 없음) 중 라이다에서 가장 가까운 것 (12-04)
         바깥 옆판 하나가 가려져도(옆 칸·옆 선반에 로봇, 12-04): '옆판-가림막' 쌍(간격 = 피치) 중 뒤판이 끝나는 쪽이
         바깥 옆판, 너머로 이어지는 쪽이 가림막 → 선반 가운데. 둘 다 끝나거나 둘 다 이어지면 안 정함 (B4)
         도킹 중(prev_apex): 칸 안까지 들어가면 이웃 칸·바깥 옆판이 가려지므로
         '옆판-가림막' 쌍(간격 = 칸 피치)이나 묶음 하나(± 피치/2)로도 칸 가운데를 잡고, 직전 칸에 가장 가까운 것
      4) 앞면 = 뒤판에서 깊이만큼 라이다 쪽. 정면에서 볼 때 왼쪽 = 라이다 +y 쪽 (라이다 180° 장착)
      hint (2026-12-09, --bay-id): 처음 잡을 때 지도에서 계산한 '지정 칸' 위치 (hx, hy, ox, oy) = 칸 입구 가운데 +
         칸이 열린 방향(단위 벡터), 이 함수 좌표. 주면 입구 가운데가 hint_max 안 + 열린 방향이 40° 안인 칸만 후보,
         그중 hint 에 가장 가까운 것. 그 자리 칸이 차 있으면(칸 안·입구 앞 물체) info['blocked'] 에 이유
      relax (12-09, --bay-id): 지정 칸은 지도·관제가 정해 주므로 뒤판이 덜 보여도(비스듬히 봐서 칸막이가 가림) 칸으로 인정.
         처음 잡을 때(hint 근처)와 도킹 중 추적 모두. 칸 안·입구 앞에 실제로 보이는 물체 검사는 그대로
    """
    P, r, a, dth = scan_to_points(ranges, angle_min, angle_inc, p)
    if len(P) < p.min_pts:
        return None, []
    bay_in = (p.width - 2 * p.side_t - p.divider_t) / 2          # 칸 안쪽 폭
    pitch = bay_in + (p.side_t + p.divider_t) / 2                 # 옆판 중심 ↔ 가림막 중심
    full = p.width - p.side_t                                     # 양 옆판 중심 간격
    off = p.divider_t / 2 + bay_in / 2                            # 선반 가운데 → 칸 가운데
    best = None
    segs_draw = []
    coast = []
    for seg in _segments(P, r, dth, p):
        seg = np.asarray(seg)
        if len(seg) >= 2:
            segs_draw.append((tuple(P[seg[0]]), tuple(P[seg[-1]])))
        if len(seg) < p.min_pts:
            continue
        c, d, rms = fit_line(P[seg])
        if rms > p.rms_max or np.ptp((P[seg] - c) @ d) < 0.6 * bay_in:
            continue
        nn = np.array([-d[1], d[0]])
        band = (np.abs((P - c) @ nn) < 0.005) & (np.abs((P - c) @ d) < p.width)
        if band.sum() > len(seg):
            c, d, rms = fit_line(P[band])
            if rms > p.rms_max:
                continue
        n = np.array([-d[1], d[0]])
        if (-c) @ n < 0:
            n = -n
        s_all = (P - c) @ n
        t_all = (P - c) @ d
        on_line = np.abs(s_all) < 0.012
        tq = t_all[on_line & (np.abs(t_all) < p.width)]
        if len(tq) < p.min_pts:
            continue
        # 처음엔 뒤판 20cm 이상. 도킹 중·지정 칸(hint)은 칸 하나 폭의 60% (옆 칸 로봇이 뒤판 일부를 가려도, 12-09)
        need = 0.20 if (prev_apex is None and hint is None) else 0.6 * bay_in
        if np.ptp(tq) < need:
            continue
        side = (s_all > 0.03) & (s_all < p.depth + 0.025) & (t_all > tq.min() - 0.05) & (t_all < tq.max() + 0.05)
        if side.sum() < 2:
            continue
        ts = np.sort(t_all[side])
        groups = np.split(ts, np.where(np.diff(ts) > 0.05)[0] + 1)
        cents = [float(np.median(g)) for g in groups if np.ptp(g) < 0.04]
        # 바깥 옆판 밖의 벽 점이 뒤판 직선에 섞이지 않게: 묶음 범위 안 점으로 다시 피팅
        if len(cents) >= 2:
            keep = on_line & (t_all > min(cents) - 0.005) & (t_all < max(cents) + 0.005)
            if keep.sum() >= p.min_pts:
                c2, d2, rms2 = fit_line(P[keep])
                if rms2 <= p.rms_max:
                    if d2 @ d < 0:
                        d2 = -d2
                    c, d, rms = c2, d2, rms2
                    n = np.array([-d[1], d[0]])
                    if (-c) @ n < 0:
                        n = -n
                    s_all = (P - c) @ n
                    t_all = (P - c) @ d
                    on_line = np.abs(s_all) < 0.012
                    tq = t_all[keep]
                    side = ((s_all > 0.03) & (s_all < p.depth + 0.025)
                            & (t_all > tq.min() - 0.05) & (t_all < tq.max() + 0.05))
                    if side.sum() < 2:
                        continue
                    ts = np.sort(t_all[side])      # 새 직선 좌표로 묶음 다시
                    groups = np.split(ts, np.where(np.diff(ts) > 0.05)[0] + 1)
                    cents = [float(np.median(g)) for g in groups if np.ptp(g) < 0.04]
        into = -n
        left_v = np.array([-into[1], into[0]])
        flip = 1.0 if left_v @ d > 0 else -1.0
        sides = [('L', 1.0), ('R', -1.0)] if p.bay == 'auto' else [('L' if p.bay == 'left' else 'R',
                                                                      1.0 if p.bay == 'left' else -1.0)]
        cand = []
        tq_on = t_all[on_line & (np.abs(t_all) < p.width)]
        t_lo, t_hi = float(tq_on.min()), float(tq_on.max())
        for i in range(len(cents)):
            for j in range(i + 1, len(cents)):
                g = abs(cents[j] - cents[i])
                if abs(g - full) < 0.03:
                    for sd, sg in sides:
                        cand.append((0.5 * (cents[i] + cents[j]) + sg * flip * off, 3, sd))
                elif abs(g - pitch) < 0.015:
                    if prev_apex is not None or hint is not None:
                        # 도킹 중이거나 지정 칸(hint): 칸 두 벽(옆판·가림막 쌍)이면 그 가운데. 지정 칸은 어느 칸인지를 지도가
                        # 정해 주므로 '바깥 옆판인지 가림막인지'를 몰라도 됨 (칸이 줄지어 있어 뒤판이 양쪽으로 이어지는 창고, 12-09)
                        cand.append((0.5 * (cents[i] + cents[j]), 2, ''))
                    else:
                        # 처음 잡을 때 바깥 옆판 하나가 가려진 경우 (이웃 칸·이웃 선반의 로봇·텀블러, 12-04):
                        # '옆판-가림막' 쌍에서 뒤판이 끝나는 쪽 = 바깥 옆판, 뒤판이 너머로 이어지는 쪽 = 가림막(= 선반 가운데)
                        a_, b_ = sorted((cents[i], cents[j]))
                        past_a, past_b = a_ - t_lo, t_hi - b_
                        if past_a < 0.02 and past_b > 0.04:
                            centre, outer = b_, a_
                        elif past_b < 0.02 and past_a > 0.04:
                            centre, outer = a_, b_
                        else:
                            continue
                        for sd, sg in sides:
                            sgn_t = sg * flip
                            if (outer - centre) * sgn_t > 0:
                                tb = 0.5 * (a_ + b_)       # 이 쌍이 우리 칸의 두 벽 → 그 가운데 (가림막이 손으로 만들어 살짝 치우쳐도 맞음)
                            else:
                                tb = centre + sgn_t * off  # 우리 칸은 가려진 쪽 → 가림막에서 (가림막 반 + 칸 반)
                            cand.append((tb, 4, sd))   # nk 4 = 쌍 하나 + 뒤판 끝으로 정함
        if prev_apex is not None:
            for ci in cents:
                cand += [(ci - pitch / 2, 1, ''), (ci + pitch / 2, 1, '')]
        if prev_apex is not None:
            # 옆판·가림막 점이 한 프레임 안 찍혀도(얇아서 자주 그럼) 뒤판 직선은 보임 → 직전 칸 자리를 이 직선 위로 옮겨
            # '추정' 후보(nk=0)로 둔다. 실제로 잰 후보가 하나도 없을 때만 씀. 노드가 연속 사용 횟수를 제한 (2026-12-03)
            back_prev = np.asarray(prev_apex) - n * p.depth
            if abs((back_prev - c) @ n) < 0.02:
                coast.append((float((back_prev - c) @ d), c.copy(), d.copy(), n.copy(), rms, s_all, t_all, on_line))
        for tb, nk, sd in cand:
            mid = c + d * tb + n * p.depth
            near = False
            if hint is not None and prev_apex is None:
                # 지정 칸 (--bay-id): 지도에서 계산한 입구 가운데 근처 + 열린 방향이 맞는 칸만
                jump_h = math.hypot(mid[0] - hint[0], mid[1] - hint[1])
                if jump_h > hint_max or n[0] * hint[2] + n[1] * hint[3] < math.cos(math.radians(40.0)) or nk < 2:
                    continue
                near = True
            inside = on_line & (np.abs(t_all - tb) < bay_in / 2 - 0.01)
            weak = inside.sum() < p.min_pts or np.ptp(t_all[inside]) / (bay_in - 0.02) < 0.5
            if weak and relax and (near or prev_apex is not None):
                weak = False             # 지정 칸: 뒤판 직선(옆 칸까지 이어진 같은 판)과 칸막이로 칸 자리는 정해짐
            if weak:
                if near and info is not None:
                    # 뒤판이 덜 보임: 물체가 가린 건지, 비스듬히 봐서 칸막이가 가린 건지 여기선 모름 → '사용 중'이 아니라 따로 (12-09 S11)
                    info.setdefault('hidden', f'뒤판 점 {int(inside.sum())}개·폭 {np.ptp(t_all[inside]) * 100 if inside.any() else 0:.1f}cm')
                continue
            inner = (np.abs(t_all - tb) < bay_in / 2 - 0.015) & (s_all > 0.02) & (s_all < p.depth - 0.01)
            if inner.sum() > 1:
                if near:
                    info is not None and info.setdefault('blocked', '칸 안에 물체')
                continue
            if prev_apex is None:
                # 빈 칸만: 칸 입구 앞(앞면에서 12cm 까지)에 물체 = 도킹해 있는 로봇 앞부분·텀블러 등 → 그 칸은 안 고름 (12-04).
                # 도킹 중(prev)에는 이 칸으로 우리가 들어가는 중이라 검사 안 함
                front = ((np.abs(t_all - tb) < bay_in / 2 - 0.01) & (s_all > p.depth + 0.01) & (s_all < p.depth + 0.12))
                if front.sum() > 2:
                    if near:
                        info is not None and info.setdefault('blocked', '입구 앞에 물체')
                    continue
            to_lidar = -mid
            dist = float((-c) @ n) - p.depth
            lateral = float(n[0] * to_lidar[1] - n[1] * to_lidar[0])
            if abs(lateral) > p.max_lat or dist < -0.02:
                continue
            yaw_err = _wrap(math.atan2(into[1], into[0]))
            if prev_apex is not None:
                jump = math.hypot(mid[0] - prev_apex[0], mid[1] - prev_apex[1])
                if jump > track_max:
                    continue
                score = -jump + 0.01 * nk
            else:
                if nk < (2 if near else 3):
                    continue
                if near:                 # 지정 칸: hint 에 가장 가까운 것
                    score = -jump_h - 20.0 * rms - (0.005 if nk == 4 else 0.0)
                elif p.bay == 'auto':    # 가장 가까운 빈 칸 (라이다 → 칸 입구 가운데)
                    score = -math.hypot(mid[0], mid[1]) - 20.0 * rms - (0.005 if nk == 4 else 0.0)
                else:
                    score = -abs(lateral) - 0.1 * dist - 20.0 * rms - (0.005 if nk == 4 else 0.0)
            if best is None or score > best.score:
                cf = mid - d * bay_in / 2
                cl = mid + d * bay_in / 2
                best = ShelfResult(
                    apex=(float(mid[0]), float(mid[1])), dist=dist, lateral=lateral, yaw_err=yaw_err,
                    width=bay_in, rms=rms, score=score,
                    corners=((float(cf[0]), float(cf[1])), (float(cl[0]), float(cl[1]))),
                    corner_src=f'B{nk}{sd}', n_pts=int(inside.sum()),
                    seg1=(tuple(cf), tuple(cl)), seg2=(tuple(mid), tuple(mid + n * (dist + 0.1))),
                )
    if best is None and hint is not None and prev_apex is None and info is not None and 'blocked' not in info:
        # 지정 칸 모양을 못 찾았을 때: 지도에서 계산한 입구 바로 앞(1~12cm, 가운데 ±3cm)에 물체가 있으면 '사용 중'으로 알림
        # (도킹해 있는 로봇 몸체가 칸 벽·뒤판을 가려 칸 모양 자체가 안 보임). 가운데 ±3cm 만 봐서 위치 오차 5cm 에도 옆 칸 로봇은 안 걸림
        ho = np.array(hint[2:4])
        rel = P - np.array(hint[:2])
        s_h, t_h = rel @ ho, rel @ np.array([-ho[1], ho[0]])
        if ((s_h > 0.01) & (s_h < 0.12) & (np.abs(t_h) < 0.03)).sum() > 2:
            info['blocked'] = '입구 앞에 물체'
    if best is None and coast:
        for tb, c, d, n, rms, s_all, t_all, on_line in coast:
            inside = on_line & (np.abs(t_all - tb) < bay_in / 2 - 0.01)
            if inside.sum() < p.min_pts:
                continue
            into = -n
            mid = c + d * tb + n * p.depth
            jump = math.hypot(mid[0] - prev_apex[0], mid[1] - prev_apex[1])
            if jump > 0.03:
                continue
            to_lidar = -mid
            score = -1.0 - jump
            if best is None or score > best.score:
                cf = mid - d * bay_in / 2
                cl = mid + d * bay_in / 2
                best = ShelfResult(
                    apex=(float(mid[0]), float(mid[1])), dist=float((-c) @ n) - p.depth,
                    lateral=float(n[0] * to_lidar[1] - n[1] * to_lidar[0]),
                    yaw_err=_wrap(math.atan2(into[1], into[0])), width=bay_in, rms=rms, score=score,
                    corners=((float(cf[0]), float(cf[1])), (float(cl[0]), float(cl[1]))),
                    corner_src='B0', n_pts=int(inside.sum()),
                    seg1=(tuple(cf), tuple(cl)), seg2=(tuple(mid), tuple(mid + n * 0.3)),
                )
    return best, segs_draw


def detect_shelf(ranges, angle_min, angle_inc, p: ShelfParams = None, prev_apex=None, track_max=0.10, **bay_kw):
    """가장 그럴듯한 선반 앞면 하나. 없으면 None. (두 번째 값: 디버그용 직선 구간 목록)

    prev_apex: 직전 프레임에서 고른 선반 가운데 (x, y). 주면 그 근처(track_max 이내) 후보만 고름
               → 도킹 중 이웃 선반으로 목표가 바뀌는 것 방지
    """
    p = p or ShelfParams()
    if p.open_front and p.divider_t > 0:
        return detect_open_bay(ranges, angle_min, angle_inc, p, prev_apex, track_max, **bay_kw)
    if p.open_front:
        return detect_open_shelf(ranges, angle_min, angle_inc, p, prev_apex, track_max)
    P, r, a, dth = scan_to_points(ranges, angle_min, angle_inc, p)
    best = None
    segs_draw = []
    for cl in split_clusters(P, r, dth, p):
        segs = []
        split_lines(P, cl, p.split_tol, segs)
        segs = merge_collinear(P, segs, p.split_tol * 1.5)
        # 분할 경계 점은 양쪽 구간에 다 들어가 있음 → 앞면 피팅에서는 경계점 1개씩 뺌
        trimmed = []
        for j, s in enumerate(segs):
            s = np.asarray(s)
            if len(s) > 4 and j > 0:
                s = s[1:]
            if len(s) > 4 and j < len(segs) - 1:
                s = s[:-1]
            trimmed.append(s)
        for k in range(len(trimmed)):
            res = eval_face(P, trimmed, k, p)
            if res is None:
                continue
            if prev_apex is not None:
                jump = math.hypot(res.apex[0] - prev_apex[0], res.apex[1] - prev_apex[1])
                if jump > track_max:
                    continue
                res.score = -jump
            if best is None or res.score > best.score:
                best = res
        for s in trimmed:
            if len(s) >= 2:
                segs_draw.append((tuple(P[s[0]]), tuple(P[s[-1]])))
    return best, segs_draw
