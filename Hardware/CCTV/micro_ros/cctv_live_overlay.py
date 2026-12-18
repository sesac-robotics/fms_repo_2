"""Compact on-screen status and confirmed detections for the live video."""
from functools import lru_cache
from math import ceil
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

# OpenCV uses BGR.
GREEN = (113, 215, 66)
RED = (83, 83, 255)


class LiveOverlay:
    def __init__(self):
        font_paths = (
            '/usr/share/fonts/opentype/noto/NotoSansCJK-Medium.ttc',
            '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',
            '/usr/share/fonts/truetype/nanum/NanumGothic.ttf',
        )
        font_path = next((p for p in font_paths if Path(p).is_file()), None)
        self.korean = font_path is not None
        if self.korean:
            self.title_font = ImageFont.truetype(font_path, 20, index=1 if font_path.endswith('.ttc') else 0)
            self.detail_font = ImageFont.truetype(font_path, 16, index=1 if font_path.endswith('.ttc') else 0)
        else:
            self.title_font = ImageFont.load_default(size=20)
            self.detail_font = ImageFont.load_default(size=16)

    @lru_cache(maxsize=256)
    def text_mask(self, text, title=False):
        font = self.title_font if title else self.detail_font
        x1, y1, x2, y2 = font.getbbox(text)
        mask = Image.new('L', (x2 - x1, y2 - y1))
        ImageDraw.Draw(mask).text((-x1, -y1), text, font=font, fill=255)
        return np.asarray(mask, dtype=np.float32)[..., None] / 255

    @staticmethod
    def put_text(frame, mask, x, y):
        height, width = mask.shape[:2]
        tile = frame[y:y + height, x:x + width]
        height, width = tile.shape[:2]
        tile[:] = tile + (255 - tile) * mask[:height, :width]

    @staticmethod
    @lru_cache(maxsize=128)
    def rounded_mask(width, height, radius):
        mask = np.zeros((height, width), dtype=np.uint8)
        cv2.rectangle(mask, (radius, 0), (width - 1 - radius, height - 1), 255, -1)
        cv2.rectangle(mask, (0, radius), (width - 1, height - 1 - radius), 255, -1)
        for x in (radius, width - 1 - radius):
            for y in (radius, height - 1 - radius):
                cv2.circle(mask, (x, y), radius, 255, -1, cv2.LINE_AA)
        return mask

    def darken(self, frame, x, y, width, height, radius):
        tile = frame[y:y + height, x:x + width]
        if not tile.size:
            return
        mask = self.rounded_mask(width, height, radius)[:tile.shape[0], :tile.shape[1]]
        cv2.copyTo(cv2.convertScaleAbs(tile, alpha=0.28), mask, tile)

    def draw(self, frame, *, mode, pan, tilt, zone, remaining, moving, target, motor_fault):
        """Draw in place after the event capture has been saved."""
        height, width = frame.shape[:2]
        color = RED if target is not None or motor_fault else GREEN
        if target is not None:
            label = target['label']
            if self.korean:
                label = {'wild pig': '멧돼지', 'person': '사람'}[label]
            label = f"{label} {target['conf']:.0%}"
            title = f"추적 중 · {label}" if self.korean else f"Tracking · {label}"
        elif mode == 'CONFIRM':
            title = '탐지 확인 중' if self.korean else 'Confirming detection'
        elif mode == 'HOLD':
            title = '대상 재확인 중' if self.korean else 'Looking for target'
        elif moving:
            title = f'순찰 이동 중 · {zone}°' if self.korean else f'Patrol moving · {zone}°'
        else:
            seconds = ceil(remaining)
            title = (f'순찰 중 · {zone}° · {seconds}초 남음' if self.korean
                     else f'Patrolling · {zone}° · {seconds}s left')

        lines = [self.text_mask(title, title=True)]
        if motor_fault:
            lines.append(self.text_mask('모터 연결 오류 · 영상만 표시' if self.korean else 'Motor connection error · video only'))
        else:
            lines.append(self.text_mask(f'좌우 {pan}°  |  상하 {tilt}°' if self.korean else f'Pan {pan}°  |  Tilt {tilt}°'))
        card_width = max(mask.shape[1] for mask in lines) + 42
        card_height = sum(mask.shape[0] for mask in lines) + 31

        if target is not None:
            x1, y1, x2, y2 = target['box']
            x1, x2 = (max(0, min(x, width - 1)) for x in (x1, x2))
            y1, y2 = (max(0, min(y, height - 1)) for y in (y1, y2))
            cv2.rectangle(frame, (x1, y1), (x2, y2), RED, 2, cv2.LINE_AA)
            mask = self.text_mask(label)
            label_height, label_width = mask.shape[0] + 10, mask.shape[1] + 16
            x = max(0, min(x1, width - label_width))
            y = y1 - label_height - 4
            if y < 0 or (x < card_width + 12 and y < card_height + 12):
                y = min(y2 + 4, height - label_height)
            y = max(0, y)
            self.darken(frame, x, y, label_width, label_height, radius=5)
            self.put_text(frame, mask, x + 8, y + 5)

        self.darken(frame, 12, 12, card_width, card_height, radius=9)
        cv2.circle(frame, (29, 25 + lines[0].shape[0] // 2), 5, color, -1, cv2.LINE_AA)
        y = 24
        for mask in lines:
            self.put_text(frame, mask, 43, y)
            y += mask.shape[0] + 7
