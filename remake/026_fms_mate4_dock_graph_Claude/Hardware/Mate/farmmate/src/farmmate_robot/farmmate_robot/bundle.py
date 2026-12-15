"""핑키 토픽 값을 묶는 규칙 (ROS 없이 돈다). ROS 연결은 bundle_node.py."""
from __future__ import annotations

import math
import re


def robot_id_from_ns(ns: str) -> int:
    """'/mate2' → 2. mate{N} 꼴이 아니면 0."""
    m = re.fullmatch(r"/?mate(\d+)/?", ns)
    return int(m.group(1)) if m else 0


def yaw_of(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class BatteryBundle:
    """battery/percent + battery/voltage → MB. percent 가 stale_s 초 넘게 안 오면 보내지 않는다."""

    def __init__(self, stale_s: float = 15.0):       # 핑키는 5초마다 보낸다 → 세 번 놓치면
        self.stale_s = stale_s
        self._percent, self._voltage, self._t = None, 0.0, 0.0

    def on_percent(self, v: float, now: float) -> None:
        if math.isfinite(v):
            self._percent, self._t = float(v), now

    def on_voltage(self, v: float) -> None:
        if math.isfinite(v):
            self._voltage = float(v)

    def get(self, now: float):
        """(percent, voltage) 또는 None."""
        if self._percent is None or now - self._t > self.stale_s:
            return None
        return self._percent, self._voltage


class PoseBundle:
    """tf(map → base_footprint) + odom 속도 → MP. tf 가 stale_s 초 넘게 멈추면 위치를 잃은 것."""

    def __init__(self, stale_s: float = 2.0):
        self.stale_s = stale_s
        self._pose, self._stamp = (0.0, 0.0, 0.0), None
        self._speed, self._speed_t = 0.0, None

    def on_tf(self, x: float, y: float, yaw: float, stamp: float) -> None:
        self._pose, self._stamp = (x, y, yaw), stamp

    def on_speed(self, v: float, now: float) -> None:
        if math.isfinite(v):
            self._speed, self._speed_t = float(v), now

    def get(self, now: float):
        """(localized, x, y, yaw, speed)."""
        ok = self._stamp is not None and now - self._stamp <= self.stale_s
        moving = self._speed_t is not None and now - self._speed_t <= self.stale_s
        return (ok, *self._pose, self._speed if moving else 0.0)


class EventRule:
    """ME 를 언제 보낼지 (정의서 v5 ME).
    - BATTERY_LOW: 잔량이 low(30) 이하로 내려갈 때 한 번 (처음 값이 이미 30 이하여도 한 번)
    - BATTERY_OK : 잔량이 full(80) 이상으로 올라갈 때 한 번
    - READY      : Nav2 가 준비됐는데 아직 위치를 모를 때, every 초마다 (FM 이 MA 를 보내 위치를 잡을 때까지).
                   한 번만 보내면 로봇보다 늦게 켜진 FM 이 못 받아 영영 위치를 못 잡는다 (가상 시험에서 찾음)."""

    def __init__(self, low: float = 30.0, full: float = 80.0, every: float = 3.0):
        self.low, self.full, self.every = low, full, every
        self._last = None
        self._ready_t = None

    def battery(self, percent: float) -> list[str]:
        if not math.isfinite(percent):
            return []
        last, self._last = self._last, percent
        out = []
        if percent <= self.low and (last is None or last > self.low):
            out.append("BATTERY_LOW")
        if percent >= self.full and last is not None and last < self.full:
            out.append("BATTERY_OK")
        return out

    def ready(self, nav2_ok: bool, localized: bool, now: float) -> bool:
        if not nav2_ok or localized:
            self._ready_t = None
            return False
        if self._ready_t is None or now - self._ready_t >= self.every:
            self._ready_t = now
            return True
        return False
