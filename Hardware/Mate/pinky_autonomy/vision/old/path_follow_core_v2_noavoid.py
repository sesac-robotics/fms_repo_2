#!/usr/bin/env python3
"""
좁은 길 주행 공통 로직 (ROS·YOLO 없이 numpy/OpenCV만 사용)
- path_follow_node.py(실주행)와 offline_test.py(오프라인 테스트)가 같이 씀
  → 오프라인에서 확인한 계산이 실주행과 100% 같음

좌표 약속 (180도 회전 보정 후 화면 기준)
- 화면 아래쪽 = 로봇 바로 앞, 화면 왼쪽 = 로봇 왼쪽
- err > 0 : 통로 중심이 화면 오른쪽 → 오른쪽으로 돌아야 함 → angular.z < 0
- angular.z > 0 : 반시계(좌회전)  ← Pinky에서 확인 완료
"""
import time
from dataclasses import dataclass, field

import cv2
import numpy as np

ROTATIONS = {90: cv2.ROTATE_90_CLOCKWISE, 180: cv2.ROTATE_180, 270: cv2.ROTATE_90_COUNTERCLOCKWISE}

# 화면 높이 대비 몇 % 지점의 줄을 볼지, 각 줄의 가중치 (아래쪽 = 가까움 = 가중치 큼)
# v2: 이 카메라는 화면 아래쪽 줄이 거의 항상 '좌우 끝까지 바닥'(포화)이라 정보가 없음
#     → 포화된 줄은 오차 계산에서 빼고, 위쪽 줄(0.55, 0.45)을 추가
ROW_FRACS = (0.95, 0.85, 0.75, 0.65, 0.55, 0.45)
ROW_WEIGHTS = (0.25, 0.25, 0.2, 0.15, 0.1, 0.05)
EDGE_PX = 3  # 이 픽셀 이내로 양쪽 끝에 닿으면 '포화'로 봄


def rotate(img, deg):
    r = ROTATIONS.get(deg)
    return img if r is None else cv2.rotate(img, r)


def to_bgr(img):
    if img.ndim == 2:
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    return img


def masks_from_result(result, shape_hw, path_class=0, conf=0.5):
    """ultralytics Results → path 클래스 마스크 합집합 (H x W, uint8 0/1). 검출 없으면 전부 0."""
    h, w = shape_hw
    out = np.zeros((h, w), np.uint8)
    if result.masks is None or result.boxes is None or len(result.boxes) == 0:
        return out
    cls = result.boxes.cls.cpu().numpy().astype(int)
    confs = result.boxes.conf.cpu().numpy()
    data = result.masks.data.cpu().numpy()  # (N, mh, mw), 0~1
    for m, c, p in zip(data, cls, confs):
        if c != path_class or p < conf:
            continue
        if m.shape != (h, w):
            m = cv2.resize(m, (w, h), interpolation=cv2.INTER_LINEAR)
        out |= (m > 0.5).astype(np.uint8)
    return out


def _longest_run(row):
    """한 줄에서 가장 긴 연속 path 구간의 (left, right). 없으면 None. 작은 잡음 조각은 무시됨."""
    xs = np.flatnonzero(row)
    if xs.size == 0:
        return None
    breaks = np.flatnonzero(np.diff(xs) > 1)
    starts = np.r_[xs[0], xs[breaks + 1]]
    ends = np.r_[xs[breaks], xs[-1]]
    i = int(np.argmax(ends - starts))
    return int(starts[i]), int(ends[i])


@dataclass
class Measurement:
    ok: bool
    err: float = 0.0                 # -1(왼쪽) ~ +1(오른쪽)
    bottom_width_ratio: float = 0.0  # 가장 아래 유효 줄의 통로 폭 / 화면 폭
    area_ratio: float = 0.0          # 마스크 면적 / 화면 면적
    rows: list = field(default_factory=list)  # [(y, left, right, center, saturated)]


def measure(mask, min_run_ratio=0.05):
    """마스크 → 통로 중심 오차.
    - 각 줄에서 화면 폭의 5% 미만 구간은 잡음으로 보고 버림
    - 좌우 끝까지 꽉 찬(포화) 줄은 오차 계산에서 제외 (중심이 항상 화면 중앙이라 정보 없음)
    - 정보 있는 줄이 1개뿐이면 오차를 절반으로 (한 줄만 믿고 크게 꺾지 않도록)
    """
    h, w = mask.shape
    area = float(mask.mean())
    errs, ws, rows = [], [], []
    for frac, wt in zip(ROW_FRACS, ROW_WEIGHTS):
        y = min(h - 1, int(h * frac))
        run = _longest_run(mask[y])
        if run is None or (run[1] - run[0]) < w * min_run_ratio:
            continue
        left, right = run
        center = (left + right) / 2.0
        saturated = left <= EDGE_PX and right >= w - 1 - EDGE_PX
        rows.append((y, left, right, center, saturated))
        if not saturated:
            errs.append((center - w / 2.0) / (w / 2.0))
            ws.append(wt)
    if not rows:
        return Measurement(ok=False, area_ratio=area)
    if not errs:
        err = 0.0                      # 모든 줄이 포화 = 앞이 넓게 열림 → 직진
    else:
        err = float(np.average(errs, weights=ws))
        if len(errs) == 1:
            err *= 0.5
    bottom = rows[0]
    return Measurement(ok=True, err=err, bottom_width_ratio=(bottom[2] - bottom[1]) / w,
                       area_ratio=area, rows=rows)


@dataclass
class Params:
    v_max: float = 0.06          # m/s, 직진 최고 속도 (좁은 길이라 느리게 시작)
    v_min: float = 0.02          # m/s, 크게 틀어져도 이 정도는 전진
    kp: float = 0.8              # 오차 1.0일 때 0.8 rad/s
    kd: float = 0.15
    max_ang: float = 0.6         # rad/s 상한
    err_alpha: float = 0.6       # 오차 저역통과 (1=필터 없음)
    min_area: float = 0.03       # 마스크가 화면의 3% 미만이면 '통로 없음'
    min_width: float = 0.15      # 맨 아래 통로 폭이 화면의 15% 미만이면 '너무 좁음'
    stop_dist: float = 0.15      # m, 라이다 전방 이 거리 이내면 정지


class Controller:
    def __init__(self, p: Params):
        self.p = p
        self.reset()

    def reset(self):
        self.err_f = None
        self.prev_err = None
        self.prev_t = None

    def update(self, m: Measurement, front_dist=None, now=None):
        """→ (state, linear_x, angular_z). state가 'GO'가 아니면 속도는 0."""
        p = self.p
        now = time.monotonic() if now is None else now
        if front_dist is not None and front_dist < p.stop_dist:
            self.reset()
            return 'OBSTACLE', 0.0, 0.0
        if not m.ok or m.area_ratio < p.min_area:
            self.reset()
            return 'NO_PATH', 0.0, 0.0
        if m.bottom_width_ratio < p.min_width:
            self.reset()
            return 'TOO_NARROW', 0.0, 0.0

        e = m.err if self.err_f is None else p.err_alpha * m.err + (1 - p.err_alpha) * self.err_f
        d = 0.0
        if self.prev_err is not None and self.prev_t is not None and now > self.prev_t:
            d = (e - self.prev_err) / (now - self.prev_t)
        self.err_f, self.prev_err, self.prev_t = e, e, now

        ang = -(p.kp * e + p.kd * d)
        ang = float(np.clip(ang, -p.max_ang, p.max_ang))
        lin = p.v_max * (1.0 - min(abs(e), 1.0))
        lin = float(max(p.v_min, lin))
        return 'GO', lin, ang


STATE_COLORS = {'GO': (0, 200, 0), 'NO_PATH': (0, 0, 255), 'TOO_NARROW': (0, 0, 255),
                'OBSTACLE': (0, 0, 255), 'STALE': (0, 0, 255), 'PAUSED': (0, 200, 255)}


def draw_overlay(img, mask, m: Measurement, state, lin, ang, extra_lines=()):
    vis = to_bgr(img).copy()
    h, w = vis.shape[:2]
    if mask is not None and mask.any():
        green = np.zeros_like(vis)
        green[:, :, 1] = 255
        sel = mask.astype(bool)
        vis[sel] = cv2.addWeighted(vis, 0.55, green, 0.45, 0)[sel]
    cv2.line(vis, (w // 2, 0), (w // 2, h), (0, 255, 255), 1)
    for y, l, r, c, sat in m.rows:
        if sat:   # 포화 줄: 회색 점선 느낌으로만 표시 (오차 계산에 안 씀)
            cv2.line(vis, (l, y), (r, y), (160, 160, 160), 1)
            continue
        cv2.line(vis, (l, y), (r, y), (255, 128, 0), 2)
        cv2.circle(vis, (int(c), y), 5, (0, 0, 255), -1)
    # 조향 화살표: 화면 아래 중앙에서 회전 방향으로
    base = (w // 2, h - 10)
    tip = (int(w // 2 - ang / 0.6 * 120), h - 10 - int(40 + lin / 0.06 * 60))
    cv2.arrowedLine(vis, base, tip, (255, 0, 255), 3, tipLength=0.25)
    color = STATE_COLORS.get(state, (255, 255, 255))
    turn = '직진' if abs(ang) < 0.05 else ('좌회전' if ang > 0 else '우회전')
    lines = [f'{state}  err={m.err:+.2f}  lin={lin:.3f}  ang={ang:+.2f}',
             f'width={m.bottom_width_ratio:.2f} area={m.area_ratio:.2f}', *extra_lines]
    for i, t in enumerate(lines):
        cv2.putText(vis, t, (8, 22 + i * 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3)
        cv2.putText(vis, t, (8, 22 + i * 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 1)
    return vis, turn
