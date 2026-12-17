"""041 → 로봇 (12-16, 043 R4, won5 041 관제 turn_check.py 그대로): 제자리 회전 뒤 라이다로 실제 방향 확인 (12-16 mate4: 바퀴 미끄러짐으로 AMCL 92° · 실제 약 60°).

스캔을 지도 벽(4cm 넓힘)에 겹쳐, 로봇이 아는 방향(AMCL)에서 ±MAX_DEG 범위를 1°씩 돌려 본다.
지금 방향보다 확실히 잘 맞는 방향이 따로 있을 때만 그 차이를 돌려준다. 애매하면 None (고치지 않음).
ROS 없이 시험할 수 있게 계산만 둔다.
"""

from __future__ import annotations

import math

import numpy as np

MAX_DEG = 50          # 찾는 범위
MIN_FIX_DEG = 8.0     # 이보다 작은 차이는 고치지 않음
MIN_SCORE = 0.55      # 고칠 방향에서 벽에 맞는 점 비율
MIN_GAIN = 0.15       # 지금 방향보다 이만큼 더 맞아야 함
MAX_RANGE = 2.5       # 이보다 먼 점은 안 씀 (작은 각도 오차가 크게 커짐)
MIN_POINTS = 40


def body_points(scan: dict, bounds) -> np.ndarray | None:
    """스캔 → 로봇 몸 좌표 점 (자기 몸 · 먼 점 뺌). scan 은 ScanPathMonitor.scan_data"""
    r = scan["ranges"]
    ok = np.isfinite(r) & (r >= scan["range_min"]) & (r <= min(scan["range_max"], MAX_RANGE))
    if np.count_nonzero(ok) < MIN_POINTS:
        return None
    th = scan["angle_min"] + np.flatnonzero(ok) * scan["angle_increment"]
    px, py = r[ok] * np.cos(th), r[ok] * np.sin(th)
    sx, sy, syaw = scan["sensor_offset"]
    c, s = math.cos(syaw), math.sin(syaw)
    bx, by = sx + c * px - s * py, sy + s * px + c * py
    xmin, xmax, ymin, ymax = bounds
    own = (bx >= xmin) & (bx <= xmax) & (by >= ymin) & (by <= ymax)
    return np.stack([bx[~own], by[~own]])


def score(pts: np.ndarray, pose, known) -> float:
    """pose (x, y, yaw) 에서 본 점들이 지도 벽(넓힌 것)에 떨어지는 비율"""
    grown, res, ox, oy = known
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    mx, my = x + c * pts[0] - s * pts[1], y + s * pts[0] + c * pts[1]
    col = np.floor((mx - ox) / res).astype(int)
    row = np.floor((my - oy) / res).astype(int)
    inside = (col >= 0) & (col < grown.shape[1]) & (row >= 0) & (row < grown.shape[0])
    hit = np.zeros(mx.shape, dtype=bool)
    hit[inside] = grown[row[inside], col[inside]]
    return float(hit.mean()) if hit.size else 0.0


def heading_error(scan: dict, bounds, known):
    """→ (고칠 각 rad 또는 None, 지금 점수, 최고 점수, 최고 각 deg). 고칠 각 = 실제 방향 − 로봇이 아는 방향"""
    pts = body_points(scan, bounds)
    if pts is None or pts.shape[1] < MIN_POINTS:
        return None, None, None, None
    x, y, yaw = scan["capture_map_pose"]
    now = score(pts, (x, y, yaw), known)
    best, best_d = now, 0
    for d in range(-MAX_DEG, MAX_DEG + 1):
        v = score(pts, (x, y, yaw + math.radians(d)), known)
        if v > best + 1e-9 or (abs(v - best) <= 1e-9 and abs(d) < abs(best_d)):
            best, best_d = v, d
    fix = (abs(best_d) >= MIN_FIX_DEG and best >= MIN_SCORE and best - now >= MIN_GAIN)
    return (math.radians(best_d) if fix else None), round(now, 3), round(best, 3), best_d
