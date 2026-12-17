"""조작자 화면: 카메라 그림에 로봇이 갈 길 하나만 그린다. 가는 중 초록, 서 있지만 갈 수 있으면 파랑, 못 가면 회색과 이유(한글)."""
import math

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from aisle_drive import CAM_X_M, ground_to_pixel

WIDTH, PICTURE_H, BAR_H = 480, 270, 90
GO_COLOR, READY_COLOR, STOP_COLOR = (80, 220, 60), (255, 130, 30), (150, 150, 150)      # BGR. 023: 파랑 추가
WALL_COLOR, WALL_LINE_M = (40, 40, 235), 0.008              # 025: 벽으로 보는 선 (차선처럼 바닥에)
RIBBON_M, HEAD_PX = 0.016, 22                              # 바닥에 놓인 띠의 폭, 화살촉 길이(화면 점). 멀리서도 보이게 화면 크기로 그린다
FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'

# (상태 글에 들어 있는 말, 화면에 쓸 이유). 위에서부터 처음 맞는 것을 쓴다.
REASONS = (
    ('too close to start', '장애물에 너무 가까움 — 로봇을 뒤로 옮겨 주세요'),
    ('checking the start', '출발 자리 확인 중'),
    ('fresh LiDAR', 'LiDAR 신호가 안 들어옴'),
    ('velocity_smoother', '주행 프로그램(Nav2)이 꺼져 있음'),
    ('STALE', '카메라 화면이 안 들어옴'),
    ('NO_PATH', '카메라가 바닥을 못 찾음'),
    ('lidar guard', '벽이나 장애물에 너무 가까움'),
    ('--corridor-cm', '통로 폭이 입력한 값과 다름'),
    ('walls', 'LiDAR가 양쪽 벽을 못 찾음'),
    ('one wall', '낮은 벽을 카메라로 확인하는 중'),
    ('checking the floor', '카메라로 바닥 확인 중'),
)


def stop_reason(text, lidar_gap=True):
    """못 가는 이유 한 줄. text = 상태와 판단 설명, lidar_gap = LiDAR만으로는 지날 틈이 있는지."""
    for word, reason in REASONS:
        if word in text:
            return reason
    if 'no gap' in text:
        return '앞에 바닥이 끊기거나 낮은 물체가 있음 (카메라)' if lidar_gap else '지나갈 틈이 13cm보다 좁음 (LiDAR)'
    return '앞이 막힘' if 'BLOCKED' in text else '멈춤'


def _floor_shape(points, cam):
    u, v = ground_to_pixel(np.maximum(points[:, 0], CAM_X_M + 0.06), points[:, 1], WIDTH, PICTURE_H, cam)
    return np.stack([np.clip(u, -4000, 4000), np.clip(v, -4000, 4000)], 1).astype(np.int32)


def draw_walls(picture, walls, cam):
    """벽으로 보는 선을 바닥에 빨간 차선처럼 그린다."""
    for line in walls:
        line = np.asarray(line, float)
        line = line[line[:, 0] > CAM_X_M + 0.06]
        if len(line) < 2:
            continue
        across = np.array([0.0, WALL_LINE_M / 2])
        cv2.fillPoly(picture, [_floor_shape(np.vstack([line + across, (line - across)[::-1]]), cam)], WALL_COLOR, cv2.LINE_AA)
        cv2.polylines(picture, [_floor_shape(line, cam)], False, WALL_COLOR, 2, cv2.LINE_AA)      # 멀리서도 보이게


def draw_path(picture, path, cam, color):
    """로봇 기준 길 [(앞 m, 왼쪽 m)]을 바닥에 놓인 화살표 하나로 그린다."""
    line = np.array([(x, y) for x, y in path if x > CAM_X_M + 0.06], float).reshape(-1, 2)
    if len(line) < 2:
        line = np.array([(0.12, 0.0), (0.22, 0.0)])          # 길을 모를 때는 짧은 앞 화살표
    step = np.gradient(line, axis=0)
    side = np.c_[-step[:, 1], step[:, 0]] / np.maximum(np.hypot(*step.T), 1e-6)[:, None]
    shape = _floor_shape(np.vstack([line + side * RIBBON_M / 2, (line - side * RIBBON_M / 2)[::-1]]), cam)
    middle = _floor_shape(line, cam).astype(float)
    end = middle[-1]
    back = next((p for p in middle[::-1] if math.dist(p, end) >= HEAD_PX), middle[0])
    way = (end - back) / max(math.dist(end, back), 1e-6)
    wing = np.array([-way[1], way[0]]) * HEAD_PX * 0.6
    head = np.array([end + way * HEAD_PX * 0.6, end - way * HEAD_PX * 0.4 + wing, end - way * HEAD_PX * 0.4 - wing]).astype(np.int32)
    for outline in (True, False):       # 테두리를 먼저 그려 띠와 화살촉이 하나로 보이게 한다
        for part in (shape, head):
            if outline:
                cv2.polylines(picture, [part], True, (30, 30, 30), 4, cv2.LINE_AA)
            else:
                cv2.fillPoly(picture, [part], color, cv2.LINE_AA)


_fonts = {}


def _text(bar, text, y, size, color):
    if size not in _fonts:
        try:
            _fonts[size] = ImageFont.truetype(FONT, size, index=1)
        except OSError:
            _fonts[size] = ImageFont.load_default()
    image = Image.fromarray(bar)
    ImageDraw.Draw(image).text((12, y), text, font=_fonts[size], fill=color)
    return np.asarray(image).copy()


def render(img, path, cam, moving, title, reason='', ready=False, walls=()):
    """480x360 화면. 위는 카메라와 길, 아래는 상태와 안내. ready = 서 있지만 Enter를 누르면 갈 수 있음."""
    picture = cv2.resize(img, (WIDTH, PICTURE_H), interpolation=cv2.INTER_AREA)
    draw_walls(picture, walls, cam)
    color = GO_COLOR if moving else READY_COLOR if ready else STOP_COLOR
    draw_path(picture, path, cam, color)
    bar = np.full((BAR_H, WIDTH, 3), 24, np.uint8)
    bar = _text(bar, title, 8, 24, (225, 225, 225) if color == STOP_COLOR else color)
    if reason:
        bar = _text(bar, reason, 48, 20, (70, 190, 255))
    return np.vstack([picture, bar])
