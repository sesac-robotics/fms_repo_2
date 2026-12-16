"""바닥 마스크 안의 구멍 중 주변 바닥과 색이 같은 것(그림자, 멀쩡한 바닥)을 바닥으로 메운다."""
import cv2
import numpy as np

# 저장된 화면 376장의 구멍 33개: 색 차이 3.2 이하, 밝기 0.88~1.06배, 경계 세기 4.9 이하였다.
MAX_CHROMA = 5.0     # 주변 바닥과의 색 차이 (Lab a, b)
MIN_LIGHT, MAX_LIGHT = 0.80, 1.12  # 주변 바닥 대비 밝기
MAX_EDGE = 6.0       # 물체 테두리가 있으면 이보다 크다
MAX_AREA = 0.07      # 화면 대비. 더 큰 구멍은 벽까지 걸친 경우가 있었다
MIN_AREA = 0.0002


def fill_shadow_holes(img, mask, top_fraction):
    """(새 마스크, 메운 구멍 수). 벽·화면 끝·윗부분과 이어진 빈 곳은 건드리지 않는다."""
    h, w = mask.shape
    floor = (mask > 0).astype(np.uint8)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(1 - floor, connectivity=4)
    top = int(h * top_fraction) + 1
    out, filled, lab, edge = mask, 0, None, None
    for i in range(1, count):
        x, y, bw, bh, area = stats[i]
        if not MIN_AREA * h * w <= area <= MAX_AREA * h * w:
            continue
        if y <= top or x <= 2 or x + bw >= w - 2 or y + bh >= h - 2:
            continue
        if lab is None:
            smooth = cv2.GaussianBlur(img, (0, 0), 1.5 * w / 640.0)
            lab = cv2.cvtColor(smooth, cv2.COLOR_BGR2LAB).astype(np.float32)
            grey = cv2.cvtColor(smooth, cv2.COLOR_BGR2GRAY).astype(np.float32)
            edge = np.hypot(cv2.Sobel(grey, cv2.CV_32F, 1, 0), cv2.Sobel(grey, cv2.CV_32F, 0, 1)) / 8.0 * w / 640.0
        hole = labels == i
        around = cv2.dilate(hole.astype(np.uint8), np.ones((3, 3), np.uint8), iterations=max(3, w // 80)) > 0
        ring = around & (floor > 0)
        if ring.sum() < 50:
            continue
        base = np.median(lab[ring], axis=0)
        inside = lab[hole]
        chroma = np.percentile(np.hypot(inside[:, 1] - base[1], inside[:, 2] - base[2]), 95)
        dark, light = np.percentile(inside[:, 0], (5, 95)) / max(base[0], 1.0)
        if chroma > MAX_CHROMA or dark < MIN_LIGHT or light > MAX_LIGHT or np.percentile(edge[around], 95) > MAX_EDGE:
            continue
        if out is mask:
            out = mask.copy()
        out[hole] = 1
        filled += 1
    return out, filled
