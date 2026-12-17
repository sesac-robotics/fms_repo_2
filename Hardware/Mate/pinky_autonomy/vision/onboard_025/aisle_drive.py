"""모드 하나로 통로를 달린다: 빈 길은 가운데, 장애물이 나오면 빈 틈 가운데, 다 지나면 다시 통로 가운데.

카메라: 로봇이 갈 자리가 바닥인지 본다. 바닥이 아니면 LiDAR에 안 보이는 낮은 물체라도 장애물로 넣는다.
LiDAR: 벽과 장애물의 위치를 재고, 장애물 끝이 로봇 뒤로 빠졌는지 확인한다.
낮은 벽: LiDAR에 한쪽 벽만 보이면 반대쪽은 카메라가 본 바닥 끝으로 잰다. --corridor-cm과 4 cm 넘게 다르면 달리지 않는다.
좌표는 base_link 기준 x=앞, y=왼쪽 (m). 후진하지 않는다.
"""
import math
from collections import namedtuple

import cv2
import numpy as np

from aisle_center import divider_ends

# 바닥 투영 (640x360 기준). 12-09 사진 31장과 12-13 사진 9장의 벽 밑선을 LiDAR 벽 거리에 맞췄다 (가운데값 오차 약 2픽셀).
# 014의 값(높이 9.2 cm, 지평선 50.5)은 틀렸다. 높이와 지평선이 로봇마다 다를 수 있어 출발 전에 벽 밑선으로 다시 확인한다.
Camera = namedtuple('Camera', 'f height horizon_y center_x')
CAMERA = Camera(527.0, 0.057, 104.0, 318.0)
CAM_HEIGHT_RANGE_M = (0.04, 0.13)
EDGE_TOP, EDGE_TOL_PX = 0.47, 4.0   # 화면 위쪽은 가려져 있어 이 높이 아래의 바닥 끝만 쓴다
EDGE_MIN_ROWS, EDGE_MIN_SPAN = 20, 25
LOW_MIN_ROWS = 12               # 낮은 벽은 거리만 구하면 되므로 조금만 보여도 된다
SAME_HEIGHT_M, SAME_HORIZON = 0.012, 25.0   # CAMERA와 이만큼만 다르면 같은 카메라 위치로 본다
CAMERA_AGREE = 3                # 이만큼의 화면이 같은 답을 내야 믿는다
CONFIRM_TRAVEL_M = 2.0          # 낮은 벽 확인은 이만큼 갈 때까지 유효
CAM_X_M = 0.035                 # base_link에서 카메라까지 (LiDAR보다 5.2 cm 앞)
CAM_NEAR_M, CAM_FAR_M = 0.16, 0.42   # 카메라에서 이 거리의 바닥만 믿는다

FRONT_M, HALF_WIDTH_M = 0.055, 0.055
KEEP_M = 0.120                  # 고른 틈에 나란히 들어선 뒤에는 측정이 조금 줄어도(오차 0.5~1 cm) 여기까지는 그대로 간다
KEEP_SIDE_M, KEEP_HEADING = 0.020, math.radians(6)   # 나란히 들어섰다고 보는 범위. 비스듬히 다가갈 때 적용하면 모서리에 닿는다
NEED_M = 0.130                  # 로봇 11 cm + 양옆 1 cm (lidar_guard 여유와 같다)
LOOK_AHEAD_M = (0.50, 0.42, 0.34, 0.26)   # 멀리까지 이어지는 틈을 먼저 찾고, 없으면 가까운 곳만
BACK_WALL_TOUCH_M = 0.005      # 022: 뒤끝이 벽에 닿다시피 한 자리까지 '뒤쪽 벽'으로 친다
REAR_CLEAR_M = 0.02             # 장애물 끝이 로봇 뒤끝보다 이만큼 더 뒤로 가야 다 지난 것 (합류 시작은 MERGE_BEHIND_M)
WALL_SKIN_M = 0.025             # 벽에서 이만큼 안쪽부터 장애물
WALL_BAND_M = 0.02
WIDTH_RANGE_M = (0.24, 0.45)      # 024: 위쪽은 --corridor-cm이 40cm를 넘으면 그 값 + 5cm까지 넓어진다
WIDTH_TOLERANCE_M = 0.04        # --corridor-cm과 이보다 다르면 벽을 잘못 잡은 것으로 본다
MAX_BLIND_M = 0.08              # 벽을 못 맞춘 채 오도메트리로만 가는 거리
MAX_LOST_SCANS = 10             # 벽을 이만큼(약 1초) 못 맞추면 통로를 잃은 것
MIN_SPEED_M_S = 0.02            # 이보다 느리면 바퀴가 안 돌 수 있다
SHORT_GAP_FRAMES = 3            # 주행 중 이만큼 이어서(약 0.7초) 틈이 없다고 나와야 선다. lidar_guard는 그대로 매번 막는다
SHIFT_AHEAD_M = 0.12            # 옆으로 비킬 때 이 거리 앞을 겨냥한다
DELAY_S = 0.45                  # 스캔부터 바퀴가 도는 데까지 걸리는 시간. 그동안 돌 각도를 미리 셈한다
TARGET_SMOOTHING = 0.4          # 목표가 스캔 잡음으로 흔들리지 않게 조금씩 따라간다
MAX_HEADING = math.radians(22)
TURN_GAIN = 1.2                 # 2.2는 지연 0.55초에서 방향이 ±5도 흔들렸다 (2026-12-13 22:00 mate3 지그재그)
SWING_MARGIN_M = 0.013         # 틀 때 뒤끝과 벽·장애물 사이에 남길 거리
SEEN_HITS = 3                   # 카메라 장애물은 이만큼 거듭 보여야 인정
NEAR_LIDAR_M = 0.05             # LiDAR 장애물에서 이 안쪽의 카메라 점은 같은 물체
SHADOW_LIGHT, SHADOW_CHROMA = (0.45, 1.15), 18.0   # wall_shadow.py와 같은 값
DEEP_SHADOW_LIGHT, DEEP_SHADOW_CHROMA = 0.35, 12.0    # 더 어두워도 색이 바닥과 거의 같으면 그림자 (00:28 mate3: 0.43~0.45, 색 차이 8~11)
MERGE_BEHIND_M = 0.04           # 장애물 끝이 바퀴 축보다 이만큼 뒤로 가면 가운데로 틀기 시작한다
MERGE_MARGIN_M = -0.003         # 옆면 간격. 트는 동안 간격은 넓어지기만 하므로 측정 오차(3 mm)만큼만 본다
RETURN_AHEAD_M = 0.08           # 장애물을 확실히 벗어난 뒤 가운데로 올 때는 더 가까운 앞을 겨냥해 크게 꺾는다
RETURN_MARGIN_M = 0.008         # 그때 뒤끝과 반대쪽 벽 사이에 남길 거리
CLEAR_FRAMES = 2                # 이만큼 이어서 벗어났다고 나와야 확실한 것
START_FRAMES = 6                # 출발 전 최근 이만큼의 화면(약 1.5초)의 가운데값으로 판단한다
START_CLEAR_M = 0.005           # 출발 자리에서 미리 굴려 봤을 때 장애물과 이만큼은 남아야 출발한다
HAND_MOVE_M = 0.015             # 바퀴는 안 돌았는데 벽까지 거리가 이만큼 바뀌면 손으로 옮긴 것
HAND_TURN = math.radians(6)     # 방향이 이만큼 바뀌어도


def ground_to_pixel(x, y, width, height, cam=CAMERA):
    """base_link 바닥 점 → 화면 (u, v)."""
    depth = np.maximum(np.asarray(x, float) - CAM_X_M, 1e-3)
    k = width / 640.0
    return k * (cam.center_x - cam.f * np.asarray(y, float) / depth), k * (cam.horizon_y + cam.f * cam.height / depth) \
        + (height - 360.0 * k) / 2.0


def floor_like(img, mask):
    """마스크에서 빠졌지만 바닥이 어두워졌을 뿐인 픽셀(그림자)."""
    lab = cv2.cvtColor(cv2.GaussianBlur(img, (0, 0), 1.5 * img.shape[1] / 640.0), cv2.COLOR_BGR2LAB).astype(np.float32)
    floor = lab[mask > 0]
    if not len(floor):
        return np.zeros(mask.shape, bool)
    base = np.median(floor[::17], axis=0)
    light = lab[..., 0] / max(float(base[0]), 1.0)
    chroma = np.hypot(lab[..., 1] - base[1], lab[..., 2] - base[2])
    return ((light >= SHADOW_LIGHT[0]) & (light <= SHADOW_LIGHT[1]) & (chroma <= SHADOW_CHROMA)
            | (light >= DEEP_SHADOW_LIGHT) & (light < SHADOW_LIGHT[0]) & (chroma <= DEEP_SHADOW_CHROMA))


def floor_edges(mask):
    """줄마다 바닥의 맨 왼쪽·오른쪽 끝. {1: (N, 2), -1: (N, 2)}의 (u, v), 640x360 기준. 화면 밖으로 나간 줄은 뺀다."""
    h, w = mask.shape
    k = w / 640.0
    edges = {1: [], -1: []}
    for v in range(int(EDGE_TOP * h), h - 2):
        x = np.flatnonzero(mask[v])
        if len(x) < 0.06 * w:
            continue
        y = (v - (h - 360.0 * k) / 2.0) / k
        if x[0] > 20 * k:          # 화면 옆 끝에서는 마스크가 둥글게 휜다
            edges[1].append((x[0] / k, y))
        if x[-1] < w - 20 * k:
            edges[-1].append((x[-1] / k, y))
    return {side: np.array(e, float).reshape(-1, 2) for side, e in edges.items()}


def tall_wall_camera(tall, seen, distance, direction):
    """LiDAR로 거리(m)와 방향을 아는 벽의 밑선으로 카메라 높이와 지평선을 구한다. 못 구하면 None.

    옆으로 y m 떨어진 벽의 밑선은 화면에서 기울기 du/dv = -y / 높이이고, 지평선에서 벽 방향을 가리킨다.
    카메라가 로봇 정면을 본다고 본다 (CAMERA.center_x).
    """
    y = seen * distance + math.tan(direction) * CAM_X_M          # 카메라 자리에서 본 벽 위치
    rest, line = tall, None
    for _ in range(4):
        if len(rest) < EDGE_MIN_ROWS or np.ptp(rest[:, 1]) < EDGE_MIN_SPAN:
            return None
        line = np.polyfit(rest[:, 1], rest[:, 0], 1)
        resid = np.abs(tall[:, 0] - np.polyval(line, tall[:, 1]))
        rest = tall[resid < max(EDGE_TOL_PX, 1.5 * np.median(resid))]
    if -seen * line[0] < 0.3:
        return None
    height = -y / line[0]
    horizon = (CAMERA.center_x - CAMERA.f * math.tan(direction) - line[1]) / line[0]
    if not (CAM_HEIGHT_RANGE_M[0] <= height <= CAM_HEIGHT_RANGE_M[1] and -20.0 <= horizon <= 160.0):
        return None
    return Camera(CAMERA.f, float(height), float(horizon), CAMERA.center_x)


def widest(corridor_m):
    """벽~벽 폭으로 받아들일 가장 큰 값(m). 40cm 이하 통로에서는 전과 같다."""
    return max(WIDTH_RANGE_M[1], corridor_m + 0.05)


def low_wall_width(low, cam, seen, distance, direction, most=WIDTH_RANGE_M[1]):
    """반대쪽 바닥 끝 중 통로와 나란한 가장 바깥쪽 선까지의 벽~벽 폭(m). 없으면 None."""
    below = low[low[:, 1] > cam.horizon_y + 20.0]
    if len(below) < LOW_MIN_ROWS:
        return None
    slope = math.tan(direction)
    depth = cam.f * cam.height / (below[:, 1] - cam.horizon_y)
    y = (cam.center_x - below[:, 0]) * depth / cam.f
    width = seen * (seen * distance + slope * (depth + CAM_X_M) - y) * math.cos(direction)
    for centre in np.arange(most, WIDTH_RANGE_M[0] - 0.015, -0.005):     # 상자 옆면이 아니라 벽이므로 바깥부터
        hit = np.abs(width - centre) < 0.0125
        if hit.sum() >= LOW_MIN_ROWS and np.ptp(below[hit, 1]) >= LOW_MIN_ROWS - 1:
            return float(np.median(width[np.abs(width - np.median(width[hit])) < 0.0125]))
    return None


def camera_contacts(img, mask, cam=CAMERA):
    """화면 세로줄마다 아래에서 위로 가며 바닥이 처음 끊기는 곳 → base_link 점 (N, 2)."""
    h, w = mask.shape
    floor = (mask > 0) | floor_like(img, mask)
    depths = np.arange(CAM_NEAR_M, CAM_FAR_M, 0.01)
    contacts = []
    for bearing in np.linspace(-0.55, 0.55, 45):      # y / depth
        u, v = ground_to_pixel(depths + CAM_X_M, bearing * depths, w, h, cam)
        u, v = np.round(u).astype(int), np.round(v).astype(int)
        inside = (u >= 0) & (u < w) & (v >= 0) & (v < h)
        if inside.sum() < 3:
            continue
        d = depths[inside]
        missing = ~floor[v[inside], u[inside]]
        run = missing[:-2] & missing[1:-1] & missing[2:]      # 3 cm 이상 이어져야 한다
        if run.any():
            depth = d[int(np.argmax(run))]
            contacts.append((depth + CAM_X_M, bearing * depth))
    return np.array(contacts).reshape(-1, 2)


class AisleDrive:
    def __init__(self, corridor_m, rear_m, v_max, max_ang):
        self.corridor_m, self.rear_m = corridor_m, rear_m
        self.v_max, self.max_ang = v_max, max_ang
        self.cam = CAMERA
        self.matches = []          # 최근 화면에서 맞춘 (LiDAR에 보이는 쪽 또는 0, Camera)
        self.moved_by_hand = False
        self.low_side = 0          # 카메라로 확인한 낮은 벽 (왼쪽 1, 오른쪽 -1, 없음 0)
        self.low_since = 0.0
        self.low_width = None      # 그때 카메라로 잰 벽~벽 폭
        self.travel = 0.0
        self.reset()

    def reset(self):
        self.width = None
        self.shelf = False         # 025: 벽 대신 선반 칸막이 끝으로 위치를 맞추는 중
        self.tall = 0              # 한쪽 벽만으로 달릴 때 그 쪽 (양쪽이면 0)
        self.unseen = ()           # LiDAR에 안 보이는 벽
        self.aisle = None          # 오도메트리 좌표의 통로: (가운데 선 위의 점 x, y, 방향)
        self.blind_m = 0.0
        self.lost = 0
        self.frames = 0            # 통로를 잡은 뒤 본 카메라 화면 수
        self.last_pose = None
        self.seen = []             # 카메라에만 보인 장애물 [오도메트리 x, y, 횟수]
        self.target = 0.0
        self.offset = self.heading = 0.0
        self.sent = []             # [(시각, 직진, 회전)] 실제로 보낸 명령
        self.gap = None
        self.last_path = []        # 화면에 그린 길 (오도메트리 좌표)
        self.short_gaps = 0        # 틈이 좁다고 이어서 나온 횟수
        self.start_rooms = []      # 서 있는 동안 화면마다 구한 출발 간격
        self.passing = False       # 장애물을 지나는 중이거나 지난 뒤 아직 가운데에 못 온 상태
        self.clear_frames = 0
        self.drift = np.zeros(2)   # (옆 m, 방향) 오도메트리로 설명되지 않는 움직임
        self.lidar_gap = False     # 바로 앞 26cm까지 LiDAR로 본 빈 틈이 있는지
        self.info = ''

    # ---- 카메라 위치와 낮은 벽 ----
    def _one_wall(self, sides):
        """통로 폭으로 보아 말이 되는 한쪽 벽 [(쪽, 거리, 방향)]."""
        half = self.corridor_m / 2.0
        return [(side, d, a) for side, (d, a) in sides.items()
                if abs(a) < math.radians(25) and abs(half - d * math.cos(a)) < half - HALF_WIDTH_M]

    def look(self, mask, walls, sides):
        """출발 전 서 있을 때, 바닥 끝과 벽을 맞춰 카메라 위치를 구하고 낮은 벽이 제자리에 있는지 확인한다."""
        edges = floor_edges(mask)
        found = None
        if walls is not None and self._width_ok(walls):     # 두 벽이 다 보이면 두 벽이 같은 답을 낼 때만
            left, right, direction = walls
            two = [cam for cam in (tall_wall_camera(edges[side], side, d, direction) for side, d in ((1, left), (-1, right))) if cam]
            if len(two) == 2 and abs(two[0].height - two[1].height) < 0.012 and abs(two[0].horizon_y - two[1].horizon_y) < 25.0:
                found = (0, Camera(*np.mean(two, axis=0)), (left + right) * math.cos(direction))
        else:
            for side, distance, direction in self._one_wall(sides):
                cam = tall_wall_camera(edges[side], side, distance, direction)
                if cam is not None:
                    width = low_wall_width(edges[-side], cam, side, distance, direction, widest(self.corridor_m))
                else:                   # 서 있는 로봇이 높은 벽 밑선을 가린 경우: 쓰던 카메라 값으로 재고 폭을 더 엄격히 본다
                    cam = self.cam
                    width = low_wall_width(edges[-side], cam, side, distance, direction, widest(self.corridor_m))
                    if width and abs(width - self.corridor_m) > 0.025:
                        width = None
                if width:
                    found = (side, cam, width)
                    break
        if found is None:
            self.matches = self.matches[1:]
            return
        self.matches = [m for m in self.matches if m[0] == found[0]][-(CAMERA_AGREE + 1):] + [found]
        values = np.array([(*m[1], m[2]) for m in self.matches])
        middle = np.median(values, axis=0)
        close = values[(np.abs(values[:, 1] - middle[1]) < 0.008) & (np.abs(values[:, 2] - middle[2]) < 15.0)
                       & (np.abs(values[:, 4] - middle[4]) < 0.012)]
        if len(close) >= CAMERA_AGREE:
            *cam, width = np.median(close, axis=0)
            cam = Camera(*cam)
            if abs(cam.height - CAMERA.height) < SAME_HEIGHT_M and abs(cam.horizon_y - CAMERA.horizon_y) < SAME_HORIZON:
                cam = CAMERA            # 사진 9장으로 맞춘 값이 한 화면에서 구한 값보다 정확하다
            if abs(cam.height - self.cam.height) > 0.004 or abs(cam.horizon_y - self.cam.horizon_y) > 6.0:
                self.seen, self.frames = [], 0      # 다른 환산으로 만든 카메라 장애물은 버린다
                self.cam = cam
            self.low_side, self.low_since, self.low_width = -found[0], self.travel, float(width)

    def _width_ok(self, walls):
        width = (walls[0] + walls[1]) * math.cos(walls[2])
        return WIDTH_RANGE_M[0] <= width <= widest(self.corridor_m) and width - self.corridor_m <= WIDTH_TOLERANCE_M     # 025: 잰 폭이 더 좁으면 잰 값대로 간다

    # ---- 통로 (벽) ----
    def locate(self, points, pose, walls, sides={}, shelf=False):
        """벽에 맞춰 통로 안 위치를 갱신. walls, sides = AisleCenter의 walls(), sides()는 처음 잡을 때만 쓴다."""
        x, y, yaw = pose
        if self.last_pose is not None:
            moved = math.hypot(x - self.last_pose[0], y - self.last_pose[1])
            self.blind_m += moved
            self.travel += moved
        self.last_pose = pose
        if self.aisle is None:
            if walls is not None and self._width_ok(walls):
                left, right, direction = walls
                self.width, self.tall, self.shelf = (left + right) * math.cos(direction), 0, shelf
                centre, slope = (left - right) / 2.0, math.tan(direction)
            else:
                alone = self._one_wall(sides)
                if not alone:
                    self.info = 'aisle walls not found' if walls is None else (
                        f'LiDAR width {100 * (walls[0] + walls[1]) * math.cos(walls[2]):.1f}cm, '
                        f'--corridor-cm {100 * self.corridor_m:.0f}')
                    return False
                fresh = self.travel - self.low_since <= CONFIRM_TRAVEL_M
                alone = [w for w in alone if fresh and w[0] == -self.low_side]
                if not alone:
                    self.info = 'one wall in LiDAR, camera has not confirmed the low wall'
                    return False
                if abs(self.low_width - self.corridor_m) > WIDTH_TOLERANCE_M:
                    self.info = f'camera width {100 * self.low_width:.1f}cm, --corridor-cm {100 * self.corridor_m:.0f}'
                    return False
                self.tall, distance, direction = alone[0]
                self.width = min(self.low_width, self.corridor_m)     # 어느 쪽이 틀려도 낮은 벽에서 멀어지게
                centre = self.tall * (distance - self.width / 2.0 / math.cos(direction))
                slope = math.tan(direction)
        else:
            ax, ay, atheta = self.aisle
            slope = math.tan(atheta - yaw)
            rel = math.cos(yaw) * (ax - x) + math.sin(yaw) * (ay - y), -math.sin(yaw) * (ax - x) + math.cos(yaw) * (ay - y)
            centre = rel[1] - slope * rel[0]
        near = divider_ends(points) if self.shelf else points
        near = near[(near[:, 0] > -0.35) & (near[:, 0] < 0.60)]
        enough = 3 if self.shelf else 12
        expected = centre, slope
        for _ in range(2):
            half = self.width / 2.0 / math.cos(math.atan(slope))
            resid = near[:, 1] - (centre + slope * near[:, 0])
            left = np.abs(resid - half) < WALL_BAND_M
            right = np.abs(resid + half) < WALL_BAND_M
            self.unseen = tuple(side for side, hits in ((1, left), (-1, right)) if hits.sum() < 10 or side == -self.tall or self.shelf)
            if self.tall:                # 낮은 벽 너머의 물체를 벽으로 쓰지 않는다
                (left if self.tall < 0 else right)[:] = False
            used = left | right
            if used.sum() < enough or np.ptp(near[used, 0]) < 0.12:
                self.lost += 1
                self.info = 'aisle walls lost'
                return self.blind_m <= MAX_BLIND_M and self.lost <= MAX_LOST_SCANS
            target = near[used, 1] - np.where(left[used], half, -half)
            slope, centre = np.polyfit(near[used, 0], target, 1)
        if left.sum() >= 10 and right.sum() >= 10:
            measured = (resid[left].mean() - resid[right].mean()) * math.cos(math.atan(slope))
            self.width += 0.05 * float(np.clip(measured - self.width, -0.01, 0.01))
        direction = math.atan(slope)
        self.offset, self.heading = -centre * math.cos(direction), -direction   # 통로 가운데 기준 로봇 위치(+왼쪽)와 방향
        c, s = math.cos(yaw), math.sin(yaw)
        self.aisle = (x - s * centre, y + c * centre, yaw + direction)
        self.blind_m, self.lost = 0.0, 0
        self.drift = 0.9 * self.drift + (centre - expected[0], slope - expected[1])
        self.moved_by_hand = (abs(self.drift[0]) > HAND_MOVE_M or abs(self.drift[1]) > HAND_TURN) and not any(c[1] or c[2] for c in self.sent)
        if self.moved_by_hand:         # 옮기기 전에 본 카메라 장애물은 엉뚱한 자리에 남는다
            self.seen, self.frames, self.gap, self.drift, self.start_rooms = [], 0, None, np.zeros(2), []
        return True

    def wall_lines(self, length_m=0.90):
        """025: 화면에 그릴 벽 선. 로봇 기준 [(앞 m, 왼쪽 m)] 두 줄. 벽을 못 잡았으면 빈 목록."""
        if self.aisle is None or self.width is None:
            return []
        along = np.arange(0.0, length_m, 0.02)
        c, s = math.cos(self.heading), math.sin(self.heading)
        return [np.c_[c * along + s * across, -s * along + c * across]
                for across in (self.width / 2.0 - self.offset, -self.width / 2.0 - self.offset)]

    def unseen_walls(self):
        """LiDAR에 안 보이는 벽을 점으로 그린 것 (base_link). lidar_guard가 낮은 벽에도 부딪히지 않게 한다."""
        if self.aisle is None or not self.unseen:
            return np.zeros((0, 2))
        along = np.arange(-0.32, 0.50, 0.01)
        c, s = math.cos(self.heading), math.sin(self.heading)
        walls = []
        for side in self.unseen:
            across = side * self.width / 2.0 - self.offset
            walls.append(np.c_[c * along + s * across, -s * along + c * across])
        return np.vstack(walls)

    def _to_aisle(self, points):
        """base_link 점 → (통로 방향 거리, 가운데에서 옆 거리)."""
        c, s = math.cos(self.heading), math.sin(self.heading)
        return np.c_[c * points[:, 0] - s * points[:, 1], s * points[:, 0] + c * points[:, 1] + self.offset]

    def _without_back_wall(self, aisle):
        """022: 로봇 바로 뒤를 가로막은 벽은 앞길을 막지 않는다. 통로 끝에 등을 대고 세우면 '틈 없음'으로 출발하지 못했다
        (2026-12-14 09:26 mate3, 뒤 18.6cm). 옆을 지나는 장애물은 몸통 바로 뒤에 점이 없으므로 그대로 둔다."""
        behind = aisle[:, 0] < -self.rear_m + BACK_WALL_TOUCH_M
        if np.any(behind & (aisle[:, 0] > -self.rear_m - REAR_CLEAR_M) & (np.abs(aisle[:, 1] - self.offset) < HALF_WIDTH_M)):
            return aisle[~behind]
        return aisle

    # ---- 카메라 ----
    def see(self, contacts, points, pose):
        """새 카메라 화면의 바닥 끊김을 더한다. LiDAR가 이미 본 물체와 벽은 뺀다."""
        if self.aisle is None:
            return
        self.frames += 1
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        kept = []
        if len(contacts):
            aisle = self._to_aisle(contacts)
            contacts = contacts[np.abs(aisle[:, 1]) < self.width / 2.0 - WALL_SKIN_M]
        for px, py in contacts:
            if len(points) and np.hypot(points[:, 0] - px, points[:, 1] - py).min() < NEAR_LIDAR_M:
                continue
            kept.append((x + c * px - s * py, y + s * px + c * py))
        fresh = []
        for ox, oy, hits in self.seen:
            dx, dy = ox - x, oy - y
            ahead, side = c * dx + s * dy, -s * dx + c * dy
            visible = CAM_X_M + CAM_NEAR_M + 0.02 < ahead < CAM_X_M + CAM_FAR_M
            again = any(math.hypot(kx - ox, ky - oy) < 0.025 for kx, ky in kept)
            hits = min(hits + 1, 6) if again else (hits - 1 if visible else hits)
            if hits > 0 and ahead > -self.rear_m - 0.10:
                fresh.append((ox, oy, hits))
        for kx, ky in kept:
            if all(math.hypot(kx - ox, ky - oy) >= 0.015 for ox, oy, _ in fresh):
                fresh.append((kx, ky, 1))
        self.seen = fresh

    def camera_points(self, pose):
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        return np.array([(c * (ox - x) + s * (oy - y), -s * (ox - x) + c * (oy - y))
                         for ox, oy, hits in self.seen if hits >= SEEN_HITS]).reshape(-1, 2)

    def note_sent(self, now, linear, angular):
        """로봇에 실제로 보낸 명령을 기억한다 (정지면 0, 0)."""
        self.sent = [c for c in self.sent if now - c[0] < DELAY_S + 0.6] + [(now, linear, angular)]

    def _coming(self, now):
        """이미 보냈지만 아직 스캔에 안 보이는 (전진 m, 회전 rad)."""
        forward = turn = 0.0
        for i, (start, linear, angular) in enumerate(self.sent):
            end = self.sent[i + 1][0] if i + 1 < len(self.sent) else now
            span = max(0.0, end - max(start, now - DELAY_S))
            forward, turn = forward + linear * span, turn + angular * span
        return forward, turn

    # ---- 갈 곳 ----
    def _gap(self, aisle_points, far):
        """로봇 뒤끝부터 far까지 막히지 않은 옆 구간 (오른쪽 끝, 왼쪽 끝) 중 고른 것."""
        half = self.width / 2.0
        near = aisle_points[(aisle_points[:, 0] > -self.rear_m - REAR_CLEAR_M) & (aisle_points[:, 0] < far)
                            & (np.abs(aisle_points[:, 1]) < half)]
        edges = np.sort(np.r_[-half, near[:, 1], half])
        lined_up = (self.gap is not None and abs((self.gap[0] + self.gap[1]) / 2.0 - self.offset) < KEEP_SIDE_M
                    and abs(self.heading) < KEEP_HEADING)
        need = KEEP_M if lined_up else NEED_M
        gaps = [(a, b) for a, b in zip(edges[:-1], edges[1:]) if b - a >= need]
        if self.gap is not None:      # 고른 쪽을 유지해 좌우로 흔들리지 않는다
            same = [g for g in gaps if min(g[1], self.gap[1]) - max(g[0], self.gap[0]) >= NEED_M * 0.8]
            if same:
                return max(same, key=lambda g: g[1] - g[0])
        gaps = [g for g in gaps if g[1] - g[0] >= NEED_M]
        if not gaps:
            return None
        return max(gaps, key=lambda g: g[1] - g[0])

    def _can_merge(self, aisle, body, offset, heading):
        """장애물 끝이 바퀴 축 뒤로 갔고 앞이 트였으면 True. 장애물 쪽으로 더 다가가지 않고 틀 수 있어야 한다.

        장애물 반대쪽에서 가운데로 틀면 뒤쪽은 장애물에서 멀어진다. 그대로 나아가면 장애물 모서리가 옆면을 따라
        미끄러질 뿐 간격은 줄지 않는다. 그래서 지금 자세에서 옆면 간격만 남아 있으면 된다.
        """
        beside = body[(body[:, 0] > -self.rear_m - REAR_CLEAR_M) & (body[:, 0] < LOOK_AHEAD_M[2])]
        if not len(beside) or beside[:, 0].max() > -MERGE_BEHIND_M:
            return False
        side = np.sign(np.median(beside[:, 1]) - offset)
        if side * offset > 0.0 or np.any(side * (beside[:, 1] - offset) < 0.0):     # 가운데가 장애물 쪽일 때만, 한쪽에만 있을 때만
            return False
        toward = side * heading         # +면 장애물 쪽(가운데 쪽)으로 튼 상태
        gap = side * (beside[:, 1] - offset) - HALF_WIDTH_M - beside[:, 0] * math.sin(toward)
        return float(gap.min()) >= MERGE_MARGIN_M

    def _turn_limits(self, aisle, offset, along=0.0, margin=SWING_MARGIN_M):
        """왼쪽으로 틀면 뒤끝이 오른쪽으로 휘둘린다. 옆 여유만큼만 튼다. (왼쪽, 오른쪽) 최대 방향."""
        half = self.width / 2.0
        beside = aisle[(aisle[:, 0] > along - self.rear_m - 0.03) & (aisle[:, 0] < along), 1]
        room_left = min(half, beside[beside > offset].min(initial=half)) - offset
        room_right = offset + min(half, -beside[beside < offset].max(initial=-half))
        return tuple(min(max((room - HALF_WIDTH_M - margin) / self.rear_m, math.radians(1)), MAX_HEADING)
                     for room in (room_right, room_left))

    def start_room(self, points, pose):
        """최근 START_FRAMES 화면에서 구한 출발 간격의 가운데값. 다 모이기 전에는 None. 한 화면만 튀어도 결과가 바뀌지 않는다."""
        self.start_rooms = self.start_rooms[1 - START_FRAMES:] + [self.start_clearance(points, pose)]
        return float(np.median(self.start_rooms)) if len(self.start_rooms) >= START_FRAMES else None

    def start_clearance(self, points, pose):
        """지금 자리에서 출발해 장애물 옆을 지날 때 가장 가까울 거리(m). 같은 조향 규칙을 지연까지 넣어 굴려 본다."""
        if self.aisle is None or self.gap is None:
            return math.inf
        aisle = self._without_back_wall(self._to_aisle(np.vstack([points, self.camera_points(pose)])))
        aisle = aisle[(aisle[:, 0] > -0.30) & (aisle[:, 0] < 0.80)]
        body = aisle[(np.abs(aisle[:, 1]) < self.width / 2.0 - WALL_SKIN_M) & (aisle[:, 0] > 0.0)]
        if not len(body):
            return math.inf
        worst = math.inf
        for x, y, th in self._roll(aisle, body[:, 0].max()):
            c, s = math.cos(th), math.sin(th)
            lx, ly = c * (body[:, 0] - x) + s * (body[:, 1] - y), np.abs(-s * (body[:, 0] - x) + c * (body[:, 1] - y))
            out = np.hypot(np.maximum(np.maximum(-self.rear_m - lx, lx - FRONT_M), 0.0), np.maximum(ly - HALF_WIDTH_M, 0.0))
            worst = min(worst, float(out.min()))
            if worst <= 0.0:
                break
        return worst

    def _roll(self, aisle, end_m, dt=0.1):
        """지금 자리에서 같은 조향 규칙으로 end_m까지 갈 때의 (앞으로 x, 옆 y, 방향)을 차례로 낸다. 지날 틈이 없으면 끝난다."""
        chosen, half = self.gap, self.width / 2.0
        x, y, th, waiting = 0.0, self.offset, self.heading, [0.0] * int(DELAY_S / dt)
        passing, target, ahead_m, margin = self.passing, 0.0, SHIFT_AHEAD_M, SWING_MARGIN_M
        points, step_no = aisle, 0
        while x < end_m and step_no < 400:
            if step_no % max(1, round(0.3 / dt)) == 0:     # 실제 주행처럼 나아가면서 갈 자리를 다시 고른다
                rest = aisle - (x, 0.0)
                far, gap = next(((f, g) for f in LOOK_AHEAD_M for g in (self._gap(rest, f),) if g is not None), (0.0, None))
                if gap is None:         # 통로 끝이거나 막힘. 닿기 전에 스스로 선다
                    break
                self.gap = gap
                body = rest[np.abs(rest[:, 1]) < half - WALL_SKIN_M]
                near = body[(body[:, 0] > -self.rear_m - REAR_CLEAR_M) & (body[:, 0] < far)]
                cleared = not len(near) or self._can_merge(rest, body, y, th)
                passing = passing or not cleared
                target = 0.0 if cleared else (gap[0] + gap[1]) / 2.0
                ahead_m, margin = (RETURN_AHEAD_M, RETURN_MARGIN_M) if cleared and passing else (SHIFT_AHEAD_M, SWING_MARGIN_M)
            step_no += 1
            left, right = self._turn_limits(points, y, x, margin)
            error = min(max(math.atan2(target - y, ahead_m), -right), left) - th - sum(waiting) * dt
            waiting.append(min(max(TURN_GAIN * error, -self.max_ang), self.max_ang))
            slow = min(max(1.0 - abs(error) / math.radians(20), 0.35), 1.0)
            th += waiting.pop(0) * dt
            step = max(MIN_SPEED_M_S, 0.7 * self.v_max * slow) * dt
            x, y = x + step * math.cos(th), y + step * math.sin(th)
            yield x, y, th
        self.gap = chosen

    def path(self, points, pose, length_m=0.60):
        """화면에 그릴 앞으로의 길 [(앞 m, 왼쪽 m)] (로봇 기준). 못 가는 동안에는 마지막으로 가려던 길."""
        if self.aisle is not None and points is not None:
            aisle = self._without_back_wall(self._to_aisle(np.vstack([points, self.camera_points(pose)])))
            aisle = aisle[(aisle[:, 0] > -0.30) & (aisle[:, 0] < length_m + 0.50)]
            chosen = self.gap
            rolled = list(self._roll(aisle, length_m, dt=0.15))
            self.gap = chosen
            if rolled and rolled[-1][0] > 0.20:
                ax, ay, yaw = self.aisle
                c, s = math.cos(yaw), math.sin(yaw)
                along = c * (pose[0] - ax) + s * (pose[1] - ay)      # 통로 방향으로 온 거리
                self.last_path = [(ax + c * (along + x) - s * y, ay + s * (along + x) + c * y) for x, y, _ in rolled]
        c, s = math.cos(pose[2]), math.sin(pose[2])
        return [(c * (x - pose[0]) + s * (y - pose[1]), -s * (x - pose[0]) + c * (y - pose[1])) for x, y in self.last_path]

    def command(self, points, pose, now=None):
        """(상태, 직진, 회전). points = 벽 포함 LiDAR 점(LidarGuard.points)."""
        self.lidar_gap = self._gap(self._without_back_wall(self._to_aisle(points)), LOOK_AHEAD_M[-1]) is not None
        if self.frames < SEEN_HITS:
            self.info = 'checking the floor with the camera'
            return 'BLOCKED', 0.0, 0.0
        camera = self.camera_points(pose)
        aisle = self._without_back_wall(self._to_aisle(np.vstack([points, camera])))
        half = self.width / 2.0
        body = aisle[np.abs(aisle[:, 1]) < half - WALL_SKIN_M]
        ahead = body[(body[:, 0] > -self.rear_m - REAR_CLEAR_M) & (body[:, 0] < LOOK_AHEAD_M[0])]
        gap = None
        for far in LOOK_AHEAD_M:
            gap = self._gap(aisle, far)
            if gap is not None:
                break
        place = f'L{100 * (half - self.offset):.1f} R{100 * (half + self.offset):.1f}cm {math.degrees(self.heading):+.0f}deg'
        source = f' cam_points={len(camera)}' if len(camera) else ''
        if self.tall:
            source += f' low_wall={"R" if self.tall > 0 else "L"}'
        if self.shelf:
            source += f' shelf width={100 * self.width:.1f}cm'
        self.short_gaps = self.short_gaps + 1 if gap is None else 0
        if gap is None and self.gap is not None and self.short_gaps < SHORT_GAP_FRAMES and any(c[1] for c in self.sent):
            gap, far = self.gap, LOOK_AHEAD_M[-1]      # 한 화면만 좁게 나온 것으로는 서지 않고 천천히 간다
            source += ' gap?'
        if gap is None:
            self.gap = None
            self.info = f'{place} no gap >= {100 * NEED_M:.0f}cm{source}'
            return 'BLOCKED', 0.0, 0.0
        in_window = body[(body[:, 0] > -self.rear_m - REAR_CLEAR_M) & (body[:, 0] < far)]
        cleared = not len(in_window)
        if len(in_window):
            middle = (gap[0] + gap[1]) / 2.0
            jump = self.gap is None or abs(middle - self.target) > 0.02
            self.gap = gap
            self.target = middle if jump else self.target + TARGET_SMOOTHING * (middle - self.target)
            state = 'AVOID' if in_window[:, 0].max() > FRONT_M + 0.02 else 'PASS'
            if self._can_merge(aisle, body, self.offset, self.heading):
                state, self.target, cleared = 'PASS', 0.0, True
                source = ' merge' + source
            side = 'L' if self.target > 0 else 'R'
            self.info = (f'{place} obstacle {100 * in_window[:, 0].min():.0f}..{100 * in_window[:, 0].max():.0f}cm '
                         f'-> {side} gap={100 * (gap[1] - gap[0]):.1f}cm target={100 * self.target:+.1f}cm{source}')
        else:
            self.gap, self.target, state = None, 0.0, 'GO'
            self.info = f'{place} centre{" / end ahead" if len(ahead) else ""}{source}'
        self.passing = True if not cleared else self.passing and abs(self.offset) > 0.01
        self.clear_frames = self.clear_frames + 1 if cleared else 0
        big = self.passing and self.clear_frames >= CLEAR_FRAMES
        ahead_m, margin = (RETURN_AHEAD_M, RETURN_MARGIN_M) if big else (SHIFT_AHEAD_M, SWING_MARGIN_M)
        if big:
            self.info += ' big_turn'
        left_limit, right_limit = self._turn_limits(aisle, self.offset, margin=margin)
        forward, turning = self._coming(now) if now is not None else (0.0, 0.0)
        heading = self.heading + turning
        offset = self.offset + forward * math.sin(self.heading + turning / 2.0)
        wanted = float(np.clip(math.atan2(self.target - offset, ahead_m), -right_limit, left_limit))
        error = wanted - heading
        turn = float(np.clip(TURN_GAIN * error, -self.max_ang, self.max_ang))
        # 많이 틀어야 할수록 천천히 가서 상자 앞에서 짧게 비킨다
        slow = float(np.clip(1.0 - abs(error) / math.radians(20), 0.35, 1.0))
        speed = min(self.v_max, max(MIN_SPEED_M_S, self.v_max * slow * (1.0 if state == 'GO' else 0.7)))
        if self.short_gaps:
            speed = MIN_SPEED_M_S
        return state, speed, turn
