"""카메라가 본 장애물이 벽 밑 그림자인지 확인한다: 색은 카메라로, 빈 자리는 LiDAR로. 둘 다 맞아야 그림자다."""
from dataclasses import replace

import cv2
import numpy as np

import path_follow_core as core

# 저장된 장애물 화면 176장: 병·로봇은 가장 어두운 곳이 바닥의 0.4배 이하, 색 있는 상자는 색 차이가 대부분 43 이상.
# 상자의 흰 면·글자 면은 색으로 못 거르지만 높아서 LiDAR가 본다.
# 벽 밑 그림자는 밝기 0.8배 이상(흰 통로), 골판지 벽의 짙은 그림자는 0.5배 · 색 차이 11~15(2026-12-13 mate3).
MIN_LIGHT, MAX_LIGHT = 0.45, 1.15
MAX_CHROMA = 18.0
CAMERA_AHEAD_OF_LIDAR_M = 0.052
BEHIND_M = 0.15


def looks_like_floor(img, mask, splits):
    """갈라진 줄의 빈 구간이 같은 줄 바닥과 색이 같고 조금 어두울 뿐이면 True."""
    lab = cv2.cvtColor(cv2.GaussianBlur(img, (0, 0), 1.5 * img.shape[1] / 640.0), cv2.COLOR_BGR2LAB).astype(np.float32)
    chroma, light = [], []
    for split in splits:
        row = lab[split.y]
        base = np.median(row[mask[split.y] > 0], axis=0)
        inside = row[split.hole[0]:split.hole[1] + 1]
        chroma.append(np.hypot(inside[:, 1] - base[1], inside[:, 2] - base[2]))
        light.append(inside[:, 0] / max(base[0], 1.0))
    chroma, light = np.concatenate(chroma), np.concatenate(light)
    return bool(np.percentile(chroma, 95) <= MAX_CHROMA
                and np.percentile(light, 5) >= MIN_LIGHT and np.percentile(light, 95) <= MAX_LIGHT)


def drop_wall_shadow(img, mask, m, center, now):
    """(측정, 그림자로 봤는지). center = AisleCenter."""
    if not m.splits or center is None or not looks_like_floor(img, mask, m.splits):
        return m, False
    far = max(core.FX_PX * (m.width / 640.0) / max(core.px_per_cm(s.y, m.height, m.width), 1e-3) for s in m.splits)
    if not center.clear_until(now, far / 100.0 + CAMERA_AHEAD_OF_LIDAR_M + BEHIND_M):
        return m, False
    return replace(m, splits=[]), True
