"""Optional Pinky SPI LCD display. The motion stack does not depend on this node."""
import fcntl
import os
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from farmmate_msgs.msg import LcdDisplay
from PIL import Image, ImageDraw, ImageFont

from .lcd_status import DisplayState
from .bundle import robot_id_from_ns

FONT_PATHS = ('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',
              '/usr/share/fonts/truetype/nanum/NanumGothic.ttf')


def open_font(size):
    for path in FONT_PATHS:
        if Path(path).is_file():
            return ImageFont.truetype(path, size)
    raise RuntimeError('Korean LCD font missing: install fonts-noto-cjk or fonts-nanum')


def device_busy(device='/dev/spidev0.0'):
    """Best effort: refuse to share an already open SPI device; do not kill it."""
    target = Path(device)
    if not target.exists():
        raise RuntimeError(f'LCD SPI device missing: {device}')
    identity = target.stat().st_rdev
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit() or int(proc.name) == os.getpid():
            continue
        try:
            for fd in (proc / 'fd').iterdir():
                try:
                    if fd.stat().st_rdev == identity and identity:
                        return proc.name
                except OSError:
                    continue
        except (OSError, PermissionError):
            continue
    return None


class LcdStatus(Node):
    def __init__(self):
        super().__init__('lcd_status')
        self.rid = robot_id_from_ns(self.get_namespace())
        if not self.rid:
            raise ValueError('vehicle namespace is required, e.g. /mate2')
        self.state, self.last = DisplayState(), None
        self.font = open_font(30)
        self.lock = open('/tmp/agrifleet-pinky-lcd.lock', 'a+')
        fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        owner = device_busy()
        if owner:
            raise RuntimeError(f'LCD SPI already in use by PID {owner}; stop the emotion server first')
        from pinky_emotion.pinky_lcd import LCD
        self.lcd = LCD()
        self.create_subscription(LcdDisplay, 'display_state', self.on_state, 10)
        self.create_subscription(LcdDisplay, 'display', self.on_notice, 10)
        self.create_timer(.5, self.refresh)
        self.refresh()

    def on_state(self, msg):
        if msg.robot_id == self.rid:
            self.state.update_state(msg.text, time.monotonic())

    def on_notice(self, msg):
        if msg.robot_id == self.rid:
            self.state.update_notice(msg.text, time.monotonic())

    def refresh(self):
        text = self.state.current(time.monotonic())
        if text == self.last:
            return
        image = Image.new('RGB', (320, 240), 'black')
        draw = ImageDraw.Draw(image)
        # Fit text to the LCD without relying on default fonts that omit Hangul.
        font = self.font
        for size in (30, 26, 22, 18, 14):
            font = open_font(size)
            if draw.textbbox((0, 0), text, font=font)[2] <= 300:
                break
        box = draw.textbbox((0, 0), text, font=font)
        draw.text(((320 - (box[2] - box[0])) / 2, (240 - (box[3] - box[1])) / 2 - box[1]),
                  text, font=font, fill='white')
        self.lcd.img_show(image)
        self.last = text

    def close(self):
        self.lcd.close()
        self.lock.close()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = LcdStatus()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        rclpy.try_shutdown()
