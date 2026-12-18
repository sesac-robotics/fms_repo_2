#!/usr/bin/env python3
"""
좁은 길 주행 공통 로직 (ROS·YOLO 없이 numpy/OpenCV만 사용)
- path_follow_node.py(PC 실주행), path_follow_onboard.py(로봇 온보드), offline_test.py 가 같이 씀
  → 오프라인에서 확인한 계산이 실주행과 100% 같음

좌표 약속 (180도 회전 보정 후 화면 기준)
- 화면 아래쪽 = 로봇 바로 앞, 화면 왼쪽 = 로봇 왼쪽
- err > 0 : 통로 중심이 화면 오른쪽 → 오른쪽으로 돌아야 함 → angular.z < 0
- angular.z > 0 : 반시계(좌회전)  ← Pinky에서 확인 완료

v3 (2026-11-25): 장애물 회피 추가
- path 마스크에서 장애물 자리는 비어 있음 (path_v4 모델, 장애물 둘레를 빼고 라벨)
- 줄을 촘촘히 보며 '통로가 장애물로 두 갈래로 갈라진 줄'(split row)을 찾음
  → 왼쪽 틈 / 오른쪽 틈의 폭(cm)과 중심을 계산
- Controller가 지나갈 수 있는 쪽을 고르고(한 번 고르면 유지), 그 틈의 가운데를 따라감
- 고른 틈(또는 장애물이 벽에 붙어 좁아진 통로)이 로봇 폭 + 여유보다 좁으면 BLOCKED(정지)
- 장애물이 없을 때의 계산(err)은 v2와 완전히 같음
- 픽셀 → cm 환산: 좁은 길(폭 22.5cm) 사진 50장에서 측정한 '줄 높이별 통로 폭' 직선
    통로 폭(px) ≈ 2.305 × (y − 146.5)   (640x480 기준, 오차 3px 이내)

v3-r2 (2026-11-25, 실주행 녹화 onboard_20261125_143552 분석 후)
- 문제 1: 병이 화면 옆/아래로 빠지면 바로 GO → 통로 '가운데'로 돌아가며 로봇 옆이 병을 긁음
  (병이 벽에 붙어도 통로 가운데를 달리면 로봇 왼쪽 끝이 병보다 약 1.25cm 안쪽)
  → PASS 상태 추가: 장애물을 고른 뒤에는 '틈 가운데만큼 비켜선 선'(offset)을 따라
    카메라→장애물 거리 + pass_extra_cm 만큼 더 감 (거리는 명령 속도 적분)
    이때 통로 중심은 장애물 반대쪽 벽만 기준으로 잡음
- 문제 2: 화면 아래 줄은 거의 항상 좌우 끝까지 바닥이라 로봇이 옆으로 치우쳐도 오차가 작게 나옴
  → 한쪽 벽만 보이는 줄은 '보이는 벽 + 통로 폭 절반'으로 실제 중심 추정 (WALL_REF)
    좁은 길 사진에서 오차가 약 1.5배 크게(=치우침을 제대로) 나옴. 흔들리면 WALL_REF=False
- 거리 환산: 바닥 줄까지 거리(cm) = FX_PX / (px/cm)  (화면 맨 아래 줄 ≈ 카메라 앞 15cm)

v3-r3 (2026-11-25, 녹화 onboard_20261125_144420 분석 후)
- 문제: 병 바로 옆에서 출발 → 병이 카메라에는 안 보이고(화면 아래/옆) 라이다 정면 띠(±5cm) 앞 모서리에 걸림
  → OBSTACLE로 완전 정지(직진 0, 회전 0)라 오른쪽으로 비킬 방법이 없어 계속 멈춰 있음
- 수정: 라이다 띠 안 물체가 한쪽 모서리 쪽(|옆| ≥ 1.2cm)이면 NUDGE = 제자리에서 반대쪽으로 회전,
  동시에 '그쪽으로 비켜선 채 지나가기'(PASS) 기억을 걸어 둠. 정가운데면 기존처럼 정지
"""
import time
from dataclasses import dataclass, field, replace

import cv2
import numpy as np

ROTATIONS = {90: cv2.ROTATE_90_CLOCKWISE, 180: cv2.ROTATE_180, 270: cv2.ROTATE_90_COUNTERCLOCKWISE}

# 화면 높이 대비 몇 % 지점의 줄을 볼지, 각 줄의 가중치 (아래쪽 = 가까움 = 가중치 큼)
# v2: 이 카메라는 화면 아래쪽 줄이 거의 항상 '좌우 끝까지 바닥'(포화)이라 정보가 없음
#     → 포화된 줄은 오차 계산에서 빼고, 위쪽 줄(0.55, 0.45)을 추가
ROW_FRACS = (0.95, 0.85, 0.75, 0.65, 0.55, 0.45)
ROW_WEIGHTS = (0.25, 0.25, 0.2, 0.15, 0.1, 0.05)
EDGE_PX = 3  # 이 픽셀 이내로 양쪽 끝에 닿으면 '포화'로 봄

# --- v3: 장애물 분석용 ---
CALIBRATION_WIDTH_CM = 22.5 # 기존 카메라 보정에 사용한 통로 폭
CORRIDOR_CM = 22.5          # 현재 통로 폭 (벽~벽)
PX_SLOPE = 2.305            # 640x480 화면에서 통로 폭(px) = PX_SLOPE * (y - HORIZON_Y)
HORIZON_Y = 146.5
OBS_ROW_STEP = 6            # 장애물 분석 줄 간격(px, 480 기준)
OBS_Y_MIN = 0.42            # 이 높이(화면 비율)보다 위 줄은 너무 멀어서 장애물 분석 안 함
MIN_HOLE_CM = 2.0           # 통로 사이 빈 곳이 이보다 넓어야 장애물 구멍으로 봄
MIN_RUN_CM = 1.0            # 이보다 짧은 통로 조각은 잡음
NARROW_CONTINUE_PX = 40     # '좁아진 줄' 위로 통로가 이만큼(px, 480 기준) 더 이어져야 장애물로 인정
NARROW_PX_SCALE = 1.5      # 양쪽 벽을 기준으로 보정할 수 없는 구간의 폭 과대 추정을 줄인다
MIN_REFERENCE_PX_SCALE = 1.15  # 저장된 카메라 프레임의 양벽 보정 비율을 반올림한 값
MIN_REUSED_PX_SCALE = 1.30     # 여러 프레임에서 확인한 큰 보정 비율을 경계가 잘린 줄에 적용한다
UNMEASURED_GAP = 'full aisle width not measured near obstacle'
FX_PX = 527.0               # 카메라 초점거리(px, 640 기준, camera_calibration.yaml) → 바닥 줄까지 거리 = FX / (px/cm)
WALL_REF = True             # 한쪽 벽만 보이는 줄: 그 벽 + 통로 폭 절반으로 통로 중심 추정 (r2)


def rotate(img, deg):
    r = ROTATIONS.get(deg)
    return img if r is None else cv2.rotate(img, r)


def to_bgr(img):
    if img.ndim == 2:
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    return img


def clean_floor_mask(mask):
    """Fill thin seams and keep the floor component connected to the foreground."""
    half_height = max(1, round(5 * mask.shape[0] / 360))
    vertical_kernel = np.ones((2 * half_height + 1, 1), dtype=np.uint8)
    closed = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, vertical_kernel)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(closed)
    if count <= 2:
        return closed
    # 작은 부분을 전체 바닥으로 고르는 일을 피하도록 바닥 뒤쪽보다 앞쪽을 우선한다.
    foreground = np.unique(labels[int(mask.shape[0] * 0.85):])
    candidates = foreground[foreground != 0]
    if not candidates.size:
        return closed
    floor = candidates[np.argmax(stats[candidates, cv2.CC_STAT_AREA])]
    return (labels == floor).astype(np.uint8)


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


def _runs(row):
    """한 줄의 모든 연속 path 구간 [(left, right), ...] (왼쪽부터)."""
    xs = np.flatnonzero(row)
    if xs.size == 0:
        return []
    breaks = np.flatnonzero(np.diff(xs) > 1)
    starts = np.r_[xs[0], xs[breaks + 1]]
    ends = np.r_[xs[breaks], xs[-1]]
    return list(zip(starts.tolist(), ends.tolist()))


def _longest_run(row):
    """한 줄에서 가장 긴 연속 path 구간의 (left, right). 없으면 None. 작은 잡음 조각은 무시됨."""
    runs = _runs(row)
    if not runs:
        return None
    return max(runs, key=lambda r: r[1] - r[0])


def px_per_cm(y, h=480, w=640):
    """줄 y(화면 좌표)에서 바닥 1cm가 몇 px인지. 지평선 근처/위는 0."""
    y480 = y * 480.0 / h
    return max(0.0, PX_SLOPE * (y480 - HORIZON_Y) / CALIBRATION_WIDTH_CM) * (w / 640.0)


@dataclass
class Gap:
    left: int
    right: int
    width_cm: float
    open_edge: bool        # 화면 끝에 닿음 → 실제 폭은 이보다 넓을 수 있음 (하한값)


@dataclass
class SplitRow:
    y: int
    left: Gap               # 장애물 왼쪽 틈
    right: Gap              # 장애물 오른쪽 틈
    hole: tuple             # 장애물이 차지한 구간 (x1, x2)
    pixels_per_cm: float
    spans_aisle: bool


@dataclass
class Measurement:
    ok: bool
    err: float = 0.0                 # -1(왼쪽) ~ +1(오른쪽)  (장애물 없을 때의 통로 중심 오차)
    bottom_width_ratio: float = 0.0  # 가장 아래 유효 줄의 통로 폭 / 화면 폭
    area_ratio: float = 0.0          # 마스크 면적 / 화면 면적
    rows: list = field(default_factory=list)  # [(y, left, right, center, saturated)]
    # --- v3 장애물 ---
    splits: list = field(default_factory=list)   # [SplitRow] (아래=가까운 줄부터)
    err_left: float = 0.0            # 왼쪽 틈으로 갈 때의 오차
    err_right: float = 0.0           # 오른쪽 틈으로 갈 때의 오차
    gap_left_cm: float = 0.0         # 왼쪽 틈 폭 (가장 가까운 갈라진 줄들 기준)
    gap_right_cm: float = 0.0
    gap_left_open: bool = False      # 하한값(화면 끝에 닿음)인지
    gap_right_open: bool = False
    gap_widths_valid: bool = True    # 알려진 통로 폭으로 환산할 경계가 충분히 보이는지
    narrow_cm: float = 0.0           # 갈라지지 않았지만 좁아진 통로 폭 (장애물이 벽에 붙은 경우). 0=해당 없음
    narrow_min_cm: float = 0.0       # 가까운 측정줄 중 가장 좁게 보인 폭
    narrow_y: int = -1
    narrow_err: float = 0.0
    # --- r2: 장애물 옆 통과용 ---
    width: int = 640
    height: int = 480
    offset_left_cm: float = 0.0      # 왼쪽 틈 가운데가 통로 중심에서 몇 cm 옆인지 (+ = 오른쪽)
    offset_right_cm: float = 0.0
    obs_dist_cm: float = 0.0         # 카메라 → 장애물 바닥 거리 추정 (cm)

    @property
    def obstacle(self):
        return bool(self.splits)


def _analyze_obstacle(mask, m: Measurement, known_width_cm):
    """마스크를 촘촘한 줄로 훑어 장애물(통로 갈라짐/좁아짐)을 찾아 m에 채움."""
    h, w = mask.shape
    step = max(1, int(round(OBS_ROW_STEP * h / 480.0)))
    y_min = int(h * OBS_Y_MIN)
    splits, narrows = [], []
    for y in range(h - 1, y_min - 1, -step):
        ppc = px_per_cm(y, h, w)
        if ppc <= 0:
            continue
        runs = [r for r in _runs(mask[y]) if (r[1] - r[0] + 1) / ppc >= MIN_RUN_CM]
        if not runs:
            continue
        # 장애물 구멍: 인접한 두 통로 사이가 MIN_HOLE_CM 이상 비어 있는 곳 중 가장 넓은 곳
        best = None
        for (a, b) in zip(runs[:-1], runs[1:]):
            hole = (b[0] - a[1] - 1) / ppc
            if hole >= MIN_HOLE_CM and (best is None or hole > best[0]):
                best = (hole, a, b)
        if best is not None:
            hole_cm, a, b = best
            left_open = a[0] <= EDGE_PX
            right_open = b[1] >= w - 1 - EDGE_PX
            spans_aisle = len(runs) == 2 and not (left_open or right_open)
            if known_width_cm is not None and spans_aisle:
                ppc = (b[1] - a[0] + 1) / known_width_cm
            gl = Gap(a[0], a[1], (a[1] - a[0] + 1) / ppc, left_open)
            gr = Gap(b[0], b[1], (b[1] - b[0] + 1) / ppc, right_open)
            # 화면 밖으로 가려진 폭은 현재 통로 폭에서 보이는 폭을 빼서 추정
            #   (양쪽 다 화면 밖이면 남는 폭을 반씩 나눔)
            n_open = int(gl.open_edge) + int(gr.open_edge)
            if n_open and known_width_cm is None:
                missing = max(0.0, CORRIDOR_CM - (gl.width_cm + hole_cm + gr.width_cm)) / n_open
                if gl.open_edge:
                    gl.width_cm += missing
                if gr.open_edge:
                    gr.width_cm += missing
            splits.append(SplitRow(y, gl, gr, (a[1] + 1, b[0] - 1), ppc, spans_aisle))
            continue
        # 갈라지지 않은 줄: 양쪽 벽이 다 보이는데 통로가 크게 좁아졌으면 (장애물이 벽에 붙음)
        l, r = max(runs, key=lambda t: t[1] - t[0])
        if l > EDGE_PX and r < w - 1 - EDGE_PX:
            wcm = (r - l + 1) / ppc
            if wcm < CORRIDOR_CM * 0.85:
                narrows.append((y, wcm, (l + r) / 2.0))
    m.splits = splits
    # 먼 바닥까지 포함하지 않도록 장애물 바로 앞의 분할 줄 3개만 사용한다.
    near = splits[:3]
    summarize_width = np.median
    if near and known_width_cm is not None:
        visible_walls = [s for s in near if s.spans_aisle]
        if len(visible_walls) >= 2:
            near = visible_walls
        else:
            references = [s for s in splits[:6] if s.spans_aisle and near[0].y - s.y <= step * 5]
            m.gap_widths_valid = len(references) >= 2
            if m.gap_widths_valid:
                # 가까운 줄에서 잘려 보일 때 같은 프레임의 인접 줄로 배율을 맞춘다.
                # 화면 밖 폭을 더하지 않고 실제 보이는 부분의 최솟값을 사용한다.
                scale = max(s.pixels_per_cm / px_per_cm(s.y, h, w) for s in references)
                visible_gaps = []
                for s in near:
                    ppc = scale * px_per_cm(s.y, h, w)
                    left = replace(s.left, width_cm=(s.left.right - s.left.left + 1) / ppc)
                    right = replace(s.right, width_cm=(s.right.right - s.right.left + 1) / ppc)
                    visible_gaps.append(replace(s, left=left, right=right, pixels_per_cm=ppc))
                near = visible_gaps
                summarize_width = min
    if near and m.gap_widths_valid:
        # 오차: 고른 틈의 실제 가운데(화면 밖으로 이어진 틈은 추정 폭으로 연장한 가운데)
        cl, cr = [], []
        for s in near:
            ppc = s.pixels_per_cm
            l_left = s.left.right - s.left.width_cm * ppc if s.left.open_edge else s.left.left
            r_right = s.right.left + s.right.width_cm * ppc if s.right.open_edge else s.right.right
            cl.append((l_left + s.left.right) / 2.0)
            cr.append((s.right.left + r_right) / 2.0)
        m.err_left = float(np.clip((np.median(cl) - w / 2.0) / (w / 2.0), -1.0, 1.0))
        m.err_right = float(np.clip((np.median(cr) - w / 2.0) / (w / 2.0), -1.0, 1.0))
        # r2: 틈 가운데가 통로 중심에서 얼마나 옆인지(cm) — 장애물을 지나는 동안 이 만큼 옆으로 비켜서 감
        offl, offr = [], []
        for s, c_l, c_r in zip(near, cl, cr):
            ppc = s.pixels_per_cm
            wall_l = s.left.right - s.left.width_cm * ppc if s.left.open_edge else s.left.left
            wall_r = s.right.left + s.right.width_cm * ppc if s.right.open_edge else s.right.right
            mid = (wall_l + wall_r) / 2.0
            offl.append((c_l - mid) / ppc)
            offr.append((c_r - mid) / ppc)
        m.offset_left_cm = float(np.median(offl))
        m.offset_right_cm = float(np.median(offr))
        m.obs_dist_cm = float(FX_PX * (w / 640.0) / max(px_per_cm(near[0].y, h, w), 1e-3))
        # 틈 폭
        m.gap_left_cm = float(summarize_width([s.left.width_cm for s in near]))
        m.gap_right_cm = float(summarize_width([s.right.width_cm for s in near]))
        m.gap_left_open = any(s.left.open_edge for s in near)
        m.gap_right_open = any(s.right.open_edge for s in near)
    # 길 끝(카펫/벽 앞)에서는 통로 윗부분이 원래 좁아짐 → 통로가 그 줄보다 충분히 더 위까지
    # 이어지는 경우(=장애물 옆을 지나 계속되는 길)만 '좁아짐'으로 인정
    ys = np.flatnonzero(mask.any(axis=1))
    if ys.size:
        y_top = int(ys[0])
        cont = int(NARROW_CONTINUE_PX * h / 480.0)
        narrows = [n for n in narrows if n[0] - y_top >= cont]
    if len(narrows) >= 2:
        # 연속으로 좁아진 줄 중 가장 가까운 3줄의 중앙값
        near = narrows[:3]
        m.narrow_cm = float(np.median([n[1] for n in near]))
        m.narrow_y = int(near[0][0])
        m.narrow_err = float((np.median([n[2] for n in near]) - w / 2.0) / (w / 2.0))
        neighboring = [row for row in near if near[0][0] - row[0] <= step * 3]
        if len(neighboring) >= 2:
            m.narrow_min_cm = min(row[1] for row in neighboring)


def measure(mask, min_run_ratio=0.05, *, known_width_cm=None):
    """마스크 → 통로 중심 오차 (+ v3: 장애물 분석).
    - 각 줄에서 화면 폭의 5% 미만 구간은 잡음으로 보고 버림
    - 좌우 끝까지 꽉 찬(포화) 줄은 오차 계산에서 제외 (중심이 항상 화면 중앙이라 정보 없음)
    - 정보 있는 줄이 1개뿐이면 오차를 절반으로 (한 줄만 믿고 크게 꺾지 않도록)
    - 통로 폭을 알면 경계 두 개가 보이는 줄의 바닥 폭을 기준으로 좌우 여유 폭을 환산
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
        lsat, rsat = left <= EDGE_PX, right >= w - 1 - EDGE_PX
        saturated = lsat and rsat
        if WALL_REF and (lsat != rsat):
            # 한쪽 끝만 화면 끝에 닿음 = 그쪽 벽은 화면 밖 → 보이는 벽 + 통로 폭 절반으로 실제 중심 추정
            half = CORRIDOR_CM * px_per_cm(y, h, w) / 2.0
            if half > 0:
                center = (right - half) if lsat else (left + half)
        rows.append((y, left, right, center, saturated))
        if not saturated:
            errs.append(float(np.clip((center - w / 2.0) / (w / 2.0), -1.0, 1.0)))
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
    m = Measurement(ok=True, err=err, bottom_width_ratio=(bottom[2] - bottom[1]) / w,
                    area_ratio=area, rows=rows, width=w, height=h)
    _analyze_obstacle(mask, m, known_width_cm)
    return m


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
    # --- v3 장애물 회피 ---
    avoid: bool = True           # False면 v2와 똑같이 동작
    follow_narrow_gap: bool = False
    robot_width_cm: float = 11.0  # 바퀴 포함
    margin_cm: float = 1.5       # 틈 폭 판정 여유 (양쪽 합)
    avoid_v_scale: float = 0.7   # 회피 중 속도 배율
    side_switch_cm: float = 3.0  # 반대쪽 틈이 이만큼 더 넓어야 방향을 바꿈
    # r2: 장애물이 화면에서 사라진 뒤(로봇 옆을 지나는 중)에도 비켜선 채로 이 거리만큼 더 감
    #     = 카메라→장애물 거리 + pass_extra_cm (장애물 깊이 7 + 카메라~로봇 뒤끝 약 14 + 여유)
    pass_extra_cm: float = 25.0
    # r3: 라이다 정면 띠(로봇 폭) 안 물체가 한쪽 모서리 쪽이면 '정지' 대신 제자리에서 반대쪽으로 돎 (NUDGE)
    #     → 그 뒤 PASS(비켜선 채 직진)로 이어짐. 정가운데(|옆| < nudge_min_lat_m)면 그대로 정지
    nudge: bool = True
    nudge_ang: float = 0.35          # rad/s
    nudge_min_lat_m: float = 0.012   # 이보다 가운데면 OBSTACLE(정지)
    nudge_offset_cm: float = 3.5     # NUDGE 뒤 PASS에서 비켜설 거리


class Controller:
    def __init__(self, p: Params):
        self.p = p
        self.floor_px_scale = None
        self.reset()

    def _reset_pd(self):
        self.err_f = None
        self.prev_err = None
        self.prev_t = None

    def reset(self):
        self._reset_pd()
        self.side = None          # 'L' / 'R' (회피 중 고른 쪽)
        self.offset_cm = 0.0      # 통로 중심에서 비켜설 거리(cm, + = 오른쪽)
        self.pass_left_cm = 0.0   # 장애물을 다 지날 때까지 남은 거리(cm)
        self.last_lin = 0.0
        self.last_t = None
        self.target_err = None
        self.info = ''            # 오버레이용 설명

    @property
    def need_cm(self):
        return self.p.robot_width_cm + self.p.margin_cm

    def passing_clearance(self, m: Measurement, desired_err=0.0):
        """Return centered clearance and a steering target inside the visible floor."""
        probe_rows = {min(m.height - 1, int(m.height * frac)) for frac in ROW_FRACS[2:5]}
        center = m.width / 2.0
        strips = []
        for y, left, right, _, _ in m.rows:
            if y in probe_rows:
                ppc = NARROW_PX_SCALE * px_per_cm(y, m.height, m.width)
                if ppc > 0:
                    strips.append((y, left, right, ppc))
        if len(strips) != len(probe_rows):
            return None, None

        half_need = self.need_cm / 2.0
        clearance = max(0.0, min(2.0 * min(center - left, right - center) / ppc
                                 for _, left, right, ppc in strips))
        if clearance >= self.need_cm and desired_err == 0.0:
            return clearance, 0.0

        _, near_left, near_right, near_ppc = max(strips, key=lambda row: row[0])
        if min(center - near_left, near_right - center) < half_need * near_ppc:
            return clearance, None

        left_limit = max(left + half_need * ppc for _, left, _, ppc in strips)
        right_limit = min(right - half_need * ppc for _, _, right, ppc in strips)
        if left_limit >= right_limit:
            return clearance, None

        padding = min((right_limit - left_limit) / 2.0,
                      self.p.margin_cm * min(row[3] for row in strips) / 2.0)
        target = float(np.clip(center * (1.0 + desired_err), left_limit + padding, right_limit - padding))
        return clearance, (target - center) / center

    def aisle_center_error(self, m: Measurement):
        """Estimate a lookahead center from floor boundaries in the front image."""
        rows = [row for row in reversed(m.rows) if row[0] <= int(0.75 * m.height)]
        centers = [(left + right) / 2.0 for _, left, right, _, _ in rows
                   if left > EDGE_PX and right < m.width - 1 - EDGE_PX]
        if len(centers) < 2 and self.floor_px_scale is not None:
            centers = []
            for y, left, right, _, saturated in rows:
                if saturated:
                    continue
                half_width = CORRIDOR_CM * self.floor_px_scale * px_per_cm(y, m.height, m.width) / 2.0
                if left <= EDGE_PX:
                    centers.append(right - half_width)
                elif right >= m.width - 1 - EDGE_PX:
                    centers.append(left + half_width)
                else:
                    centers.append((left + right) / 2.0)
        if len(centers) < 2:
            return 0.0
        error = float(np.clip(2.0 * np.median(centers[:2]) / m.width - 1.0, -1.0, 1.0))
        return error if abs(error) > 0.02 else 0.0

    def _pass_err(self, m: Measurement):
        """장애물 옆을 지나는 중: '장애물 반대쪽 벽'만 기준으로 통로 중심을 잡고, 그 중심에서 offset만큼 비켜선 선을 따라감.
        (장애물 쪽 가장자리는 장애물 몸통이라 벽 기준으로 쓰면 안 됨)"""
        w, h = m.width, m.height
        errs, ws = [], []
        weights = {min(h - 1, int(h * f)): wt for f, wt in zip(ROW_FRACS, ROW_WEIGHTS)}
        for y, l, r, _c, _sat in m.rows:
            ppc = px_per_cm(y, h, w)
            if ppc <= 0:
                continue
            half = CORRIDOR_CM * ppc / 2.0
            if self.side == 'R' and r < w - 1 - EDGE_PX:      # 장애물 왼쪽 → 오른쪽 벽 기준
                center = r - half
            elif self.side == 'L' and l > EDGE_PX:            # 장애물 오른쪽 → 왼쪽 벽 기준
                center = l + half
            else:
                continue
            target = center + self.offset_cm * ppc
            errs.append(float(np.clip((target - w / 2.0) / (w / 2.0), -1.0, 1.0)))
            ws.append(weights.get(y, 0.1))
        return float(np.average(errs, weights=ws)) if errs else 0.0

    def _narrow_gap_width(self, m: Measurement):
        if not m.narrow_min_cm:
            return None
        center = (m.narrow_err + 1.0) * m.width / 2.0
        near = [s for s in m.splits[:8] if abs(s.y - m.narrow_y) <= 32 * m.height / 480]
        references = []
        visible = []
        for row in near:
            wide, other = sorted((row.left, row.right), key=lambda part: part.width_cm, reverse=True)
            offset = abs((wide.left + wide.right) / 2.0 - center) / row.pixels_per_cm
            # 좁은 통로와 분할 줄의 넓은 쪽이 같은 바닥 띠를 가리키는지 확인한다.
            if offset > self.p.robot_width_cm / 2.0 or other.width_cm >= self.need_cm:
                continue
            if row.spans_aisle and wide.width_cm >= self.need_cm:
                scale = row.pixels_per_cm / px_per_cm(row.y, m.height, m.width)
                references.append((wide.width_cm, scale))
            elif not wide.open_edge and wide.width_cm > other.width_cm * 2:
                visible.append(wide.width_cm)
        if references:
            scale = max(MIN_REFERENCE_PX_SCALE, *(scale for _, scale in references))
            return min(m.narrow_min_cm / scale, *(width for width, _ in references))
        if not m.obstacle:
            return m.narrow_min_cm / NARROW_PX_SCALE
        if not m.gap_widths_valid and len(visible) >= 2:
            scale = NARROW_PX_SCALE
            if self.floor_px_scale is not None:
                scale = max(MIN_REUSED_PX_SCALE, self.floor_px_scale)
            return min(m.narrow_min_cm, *visible) / scale
        return None

    def _choose(self, m: Measurement, now):
        """→ (state, err, info). state: 'GO' / 'AVOID' / 'PASS' / 'BLOCKED'"""
        p, need = self.p, self.need_cm
        if p.follow_narrow_gap:
            references = [s for s in m.splits[:6] if s.spans_aisle]
            if len(references) >= 2:
                scales = [s.pixels_per_cm / px_per_cm(s.y, m.height, m.width) for s in references]
                self.floor_px_scale = max(self.floor_px_scale or 0.0, *scales)
        gap = self._narrow_gap_width(m) if p.follow_narrow_gap else None
        if gap is not None and gap >= need:
            self.side, self.pass_left_cm = None, 0.0
            return 'AVOID', m.narrow_err, f'single gap={gap:.1f}cm need={need:.1f}'
        if m.obstacle:
            if not m.gap_widths_valid:
                self.side, self.pass_left_cm = None, 0.0
                info = UNMEASURED_GAP if gap is None else f'single gap={gap:.1f}cm need={need:.1f}'
                return 'BLOCKED', 0.0, info
            gl, gr = m.gap_left_cm, m.gap_right_cm
            ok_l = gl >= need
            ok_r = gr >= need
            # 방향 고르기: 지난번 쪽이 아직 지나갈 수 있으면 유지, 반대쪽이 훨씬 넓을 때만 변경
            side = self.side
            if side == 'L' and not ok_l:
                side = None
            if side == 'R' and not ok_r:
                side = None
            if side == 'L' and ok_r and gr > gl + p.side_switch_cm:
                side = 'R'
            if side == 'R' and ok_l and gl > gr + p.side_switch_cm:
                side = 'L'
            if side is None:
                if ok_l and ok_r:
                    side = 'L' if gl >= gr else 'R'
                elif ok_l:
                    side = 'L'
                elif ok_r:
                    side = 'R'
            info = f'gapL={gl:.1f}{"+" if m.gap_left_open else ""} gapR={gr:.1f}{"+" if m.gap_right_open else ""} need={need:.1f}'
            if side is None:
                self.side, self.pass_left_cm = None, 0.0
                return 'BLOCKED', 0.0, info
            # 비켜설 거리: 틈 가운데까지, 단 로봇이 반대편 벽에 닿지 않는 범위로 제한
            lim = max(0.0, (CORRIDOR_CM - p.robot_width_cm) / 2.0 - 0.5)
            off = m.offset_left_cm if side == 'L' else m.offset_right_cm
            self.side = side
            self.offset_cm = float(np.clip(off, -lim, lim))
            self.pass_left_cm = m.obs_dist_cm + p.pass_extra_cm
            e = m.err_left if side == 'L' else m.err_right
            return 'AVOID', e, info + f' -> {side} off={self.offset_cm:+.1f} d={m.obs_dist_cm:.0f}'
        if self.side is not None and self.pass_left_cm > 0:
            # 장애물이 화면 아래로 사라짐 = 로봇 옆을 지나는 중 → 비켜선 채로 남은 거리만큼 더 감
            return 'PASS', self._pass_err(m), f'pass {self.side} off={self.offset_cm:+.1f} left={self.pass_left_cm:.0f}cm'
        self.side, self.pass_left_cm = None, 0.0
        if gap is not None:
            return 'BLOCKED', 0.0, f'single gap={gap:.1f}cm need={need:.1f}'
        if m.narrow_cm and m.narrow_cm < need:
            return 'BLOCKED', 0.0, f'narrow={m.narrow_cm:.1f}cm need={need:.1f}'
        return 'GO', m.err, (f'narrow={m.narrow_cm:.1f}cm' if m.narrow_cm else '')

    def update(self, m: Measurement, front_dist=None, now=None, front_lat=None):
        """→ (state, linear_x, angular_z). state가 'GO'/'AVOID'/'PASS'가 아니면 직진 속도는 0.
        front_lat: 라이다 정면 띠 안 가장 가까운 점의 옆 위치(m, + = 로봇 왼쪽). 없으면 NUDGE 안 함."""
        p = self.p
        self.target_err = None
        now = time.monotonic() if now is None else now
        # 지난 명령 속도로 간 거리만큼 '남은 통과 거리'를 줄임 (오도메트리 없이 명령 적분)
        if self.last_t is not None and now > self.last_t and self.pass_left_cm > 0:
            self.pass_left_cm -= self.last_lin * 100.0 * min(now - self.last_t, 0.5)
        self.last_t, self.last_lin = now, 0.0
        if front_dist is not None and front_dist < p.stop_dist:
            self._reset_pd()      # 회피 기억(side/offset/남은 거리)은 유지
            if p.avoid and p.nudge and front_lat is not None and abs(front_lat) >= p.nudge_min_lat_m:
                # 물체가 앞 모서리 쪽 → 제자리에서 반대쪽으로 돌고, 이후 그 쪽으로 비켜선 채 지나가도록 기억
                left = front_lat > 0
                side = 'R' if left else 'L'
                lim = max(0.0, (CORRIDOR_CM - p.robot_width_cm) / 2.0 - 0.5)
                if self.side != side:
                    self.side = side
                    self.offset_cm = min(p.nudge_offset_cm, lim) * (1 if left else -1)
                self.pass_left_cm = max(self.pass_left_cm, front_dist * 100.0 + p.pass_extra_cm)
                self.info = (f'lidar {front_dist * 100:.0f}cm {"L" if left else "R"}{abs(front_lat) * 100:.0f}cm'
                             f' -> turn {side}')
                return 'NUDGE', 0.0, (-p.nudge_ang if left else p.nudge_ang)
            self.info = f'lidar {front_dist * 100:.0f}cm center'
            return 'OBSTACLE', 0.0, 0.0
        if not m.ok or m.area_ratio < p.min_area:
            self.reset()
            return 'NO_PATH', 0.0, 0.0
        if p.avoid:
            state, err, self.info = self._choose(m, now)
            if state == 'BLOCKED':
                self._reset_pd()
                return 'BLOCKED', 0.0, 0.0
        else:
            state, err, self.info = 'GO', m.err, ''
        if state == 'GO' and m.bottom_width_ratio < p.min_width:
            self.reset()
            return 'TOO_NARROW', 0.0, 0.0

        e = err if self.err_f is None else p.err_alpha * err + (1 - p.err_alpha) * self.err_f
        d = 0.0
        if self.prev_err is not None and self.prev_t is not None and now > self.prev_t:
            d = (e - self.prev_err) / (now - self.prev_t)
        self.err_f, self.prev_err, self.prev_t = e, e, now
        self.target_err = e

        ang = -(p.kp * e + p.kd * d)
        ang = float(np.clip(ang, -p.max_ang, p.max_ang))
        lin = p.v_max * (1.0 - min(abs(e), 1.0))
        lin = float(max(p.v_min, lin))
        if state in ('AVOID', 'PASS'):
            lin *= p.avoid_v_scale
        self.last_lin = lin
        return state, lin, ang


STATE_COLORS = {'GO': (0, 200, 0), 'AVOID': (0, 200, 255), 'PASS': (255, 160, 0), 'NUDGE': (255, 0, 255),
                'BLOCKED': (0, 0, 255),
                'NO_PATH': (0, 0, 255), 'TOO_NARROW': (0, 0, 255),
                'OBSTACLE': (0, 0, 255), 'STALE': (0, 0, 255), 'PAUSED': (0, 200, 255)}


def draw_overlay(img, mask, m: Measurement, state, lin, ang, extra_lines=(), info='',
                 show_samples=True, target_err=None):
    vis = to_bgr(img).copy()
    h, w = vis.shape[:2]
    if mask is not None and mask.any():
        green = np.zeros_like(vis)
        green[:, :, 1] = 255
        sel = mask.astype(bool)
        vis[sel] = cv2.addWeighted(vis, 0.55, green, 0.45, 0)[sel]
    cv2.line(vis, (w // 2, 0), (w // 2, h), (0, 255, 255), 1)
    if not m.splits:
        for y, l, r, c, sat in m.rows:
            if sat:   # 포화 줄: 회색으로만 표시 (오차 계산에 안 씀)
                cv2.line(vis, (l, y), (r, y), (160, 160, 160), 1)
                continue
            cv2.line(vis, (l, y), (r, y), (255, 128, 0), 2)
            if show_samples:
                cv2.circle(vis, (int(c), y), 5, (0, 0, 255), -1)
    for s in m.splits:   # 장애물로 갈라진 줄: 왼쪽 틈 파랑, 오른쪽 틈 주황, 장애물 빨강
        cv2.line(vis, (s.left.left, s.y), (s.left.right, s.y), (255, 80, 0), 1)
        cv2.line(vis, (s.right.left, s.y), (s.right.right, s.y), (0, 140, 255), 1)
        cv2.line(vis, (s.hole[0], s.y), (s.hole[1], s.y), (0, 0, 255), 1)
    if m.narrow_y >= 0:
        cv2.line(vis, (0, m.narrow_y), (w - 1, m.narrow_y), (0, 0, 255), 1)
    if target_err is not None:
        target = (int(np.clip((target_err + 1.0) * w / 2.0, 0, w - 1)), int(h * 0.65))
        cv2.circle(vis, target, 6, (0, 255, 255), -1)
    base = (w // 2, h - 10)
    tip = (int(w // 2 - ang / 0.6 * 120), h - 10 - int(40 + lin / 0.06 * 60))
    cv2.arrowedLine(vis, base, tip, (255, 0, 255), 3, tipLength=0.25)
    color = STATE_COLORS.get(state, (255, 255, 255))
    turn = '직진' if abs(ang) < 0.05 else ('좌회전' if ang > 0 else '우회전')
    lines = [f'{state}  err={m.err:+.2f}  lin={lin:.3f}  ang={ang:+.2f}',
             f'width={m.bottom_width_ratio:.2f} area={m.area_ratio:.2f}']
    if info:
        lines.append(info)
    lines += list(extra_lines)
    for i, t in enumerate(lines):
        cv2.putText(vis, t, (8, 22 + i * 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3)
        cv2.putText(vis, t, (8, 22 + i * 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 1)
    return vis, turn
