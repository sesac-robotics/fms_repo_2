"""바닥이 있을 수 없는 화면 윗부분을 가리고 길 인식 모델을 돌린다."""

import cv2
import numpy as np

# 판단에 쓰는 가장 위 줄은 0.45(약 74 cm 앞)이고, 학습 사진 163장의 바닥 라벨도 모두 0.35 아래에 있다.
HIDE_TOP = 0.40
# 흰 바닥이 너무 밝게 찍히면 점수가 0.1까지 떨어진다. 어둡게 바꾸면 0.80~0.86 (2026-12-14 01:43 mate3)
DARK_GAMMA = 2.2
DARK = (255.0 * (np.arange(256) / 255.0) ** DARK_GAMMA).astype(np.uint8)
# 검정이 여백 회색(114)보다 밝기 변화에 덜 흔들렸다.
HIDE_COLOR = 0
# 밝기를 0.6~1.2배로 바꿔도 로봇 장면 바닥은 0.85 이상, 흰 벽만 볼 때는 0.80이었다.
FLOOR_CONF = 0.83


def infer_floor(seg, img, hide_top=HIDE_TOP):
    """seg.infer와 같은 마스크. 가린 윗부분은 항상 바닥 아님(0).

    바닥을 못 찾았는데 LiDAR가 앞이 통로라고 확인한 상태(relaxed_conf)면 어둡게 바꿔 한 번 더 본다.
    원래 사진에서 찾았으면 바꾸지 않는다. 어둡게 하면 오히려 못 찾는 사진도 있다.
    """
    mask = _infer(seg, img, hide_top)
    if mask.any() or seg.relaxed_conf is None:
        return mask
    score = seg.best_score
    mask = _infer(seg, cv2.LUT(img, DARK), hide_top)
    seg.best_score = max(score, seg.best_score)
    return mask


def _infer(seg, img, hide_top):
    rows = int(img.shape[0] * hide_top)
    if rows <= 0:
        return seg.infer(img)
    view = img.copy()
    view[:rows] = HIDE_COLOR
    mask = seg.infer(view)
    mask[:rows] = 0
    return mask
