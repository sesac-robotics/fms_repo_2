#!/usr/bin/env python3
"""Farmmate IO 브리지: ESP 센서 토픽 <-> LCD 글자, (--enable-fms) FMS 메시지.

ESP1 -> /farmmate/sensor/*        (std_msgs, best effort)
     -> /farm{N}/status           FarmStatus, 1초마다 (--enable-fms, 센서값이 모두 있을 때만)
FM   -> /farm{N}/display_state    FarmDisplayState (--enable-fms) -> LCD 아랫줄
                                 roof_state -> /farmmate/roof/set_percent (열림 100, 닫힘 0) -> ESP3 지붕 서보
ESP2 <- /farmmate/display/lcd     16자 + '|' + 16자
"""
import argparse
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32, Int16, String

# 조도: CdS 원시값(0~4095) -> 추정 lux -> 추정 PPFD (umol/m2/s). 보정 전 가정값이다.
# 회로 3.3V -> CdS -> ADC -> 10k -> GND, CdS는 GL5528 계열(10 lx에서 약 14 kOhm, 감마 0.7)로 가정.
# lux -> PPFD 는 햇빛 기준 약 54 lx = 1 umol/m2/s. 기준 측정기로 보정하면 아래 상수만 바꾼다.
DIVIDER_OHM = 10000.0
CDS_OHM_AT_10LX = 14000.0
CDS_GAMMA = 0.7
LUX_PER_PPFD = 54.0

SENSOR_TIMEOUT_S = 8.0   # ESP1은 2.5초마다 보낸다. 이보다 오래 안 오면 그 값은 없는 것으로 본다
STATE_TIMEOUT_S = 5.0    # FM 표시 상태가 이보다 오래 안 오면 LCD에 '?'


def estimate_lux(raw):
    if raw is None:
        return None
    raw = min(max(raw, 1.0), 4094.0)
    cds_ohm = DIVIDER_OHM * (4095.0 / raw - 1.0)
    return 10.0 * (CDS_OHM_AT_10LX / cds_ohm) ** (1.0 / CDS_GAMMA)


def estimate_ppfd(raw):
    lux = estimate_lux(raw)
    return None if lux is None else lux / LUX_PER_PPFD


def lcd_lines(temperature, humidity, light_raw, state):
    """LCD 두 줄. state 는 FarmDisplayState 또는 None."""
    temp = '--' if temperature is None else f'{temperature:.1f}'
    hum = '--' if humidity is None else f'{humidity:.0f}'
    ppfd = estimate_ppfd(light_raw)
    light = '--' if ppfd is None else str(round(ppfd))
    # 윗줄: 온도 C, 습도 %, 추정 PPFD (예: "21.1C 37% P3")
    top = f'{temp}C {hum}% P{light}'
    # 아랫줄: 지붕 ON(열림)/OFF(닫힘)/MOV, 에어컨(AC)·히터(HT) 중 켜진 쪽 하나. 둘 다 꺼지면 A/H:OFF
    # 상태 번호는 FarmDisplayState: UNKNOWN=0, OFF=1, ON=2, MOVING=3
    roof = {1: 'OFF', 2: 'ON', 3: 'MOV'}.get(state.roof_state, '?') if state else '?'
    ac = state.ac_state if state else 0
    heater = state.heater_state if state else 0
    if ac == 2:
        climate = 'AC:ON'
    elif heater == 2:
        climate = 'HT:ON'
    elif ac == 1 and heater == 1:
        climate = 'A/H:OFF'
    else:
        climate = 'A/H:?'
    return top, f'ROOF:{roof:<4}{climate}'


class FarmBridge(Node):
    def __init__(self, farm_id, enable_fms):
        super().__init__('farmmate_io_bridge')
        self.farm_id = farm_id
        self.values = {k: None for k in ('temperature', 'humidity', 'light')}
        self.times = dict.fromkeys(self.values, 0.0)
        self.state, self.state_time, self.status_pub = None, 0.0, None
        best_effort = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.sensor_subs = [self.create_subscription(
            Float32, '/farmmate/sensor/' + suffix,
            lambda msg, name=key: self.receive_sensor(name, msg), best_effort)
            for key, suffix in (('temperature', 'temperature_c'), ('humidity', 'humidity_percent'), ('light', 'light_raw'))]
        self.display_pub = self.create_publisher(String, '/farmmate/display/lcd', 10)
        if enable_fms:
            try:
                from farmmate_msgs.msg import FarmDisplayState, FarmStatus
            except ImportError as exc:
                raise RuntimeError('farmmate_msgs 가 없습니다. Hardware/Mate/farmmate/src/farmmate_msgs 를 빌드하고 source 하세요.') from exc
            self.FarmStatus = FarmStatus
            ns = f'/farm{farm_id}'
            # 인터페이스 문서: FS 는 Best Effort, FD 는 Reliable
            self.status_pub = self.create_publisher(FarmStatus, ns + '/status', best_effort)
            self.state_sub = self.create_subscription(FarmDisplayState, ns + '/display_state', self.receive_state, 10)
            # FM 이 정한 지붕 열림/닫힘 -> 지붕 ESP 목표 %. (나중에 FM 이 % 를 직접 주면 그 값을 넘긴다)
            self.roof_values = {FarmDisplayState.OFF: 0, FarmDisplayState.ON: 100}
            self.roof_pub = self.create_publisher(Int16, '/farmmate/roof/set_percent', 10)
        self.timer = self.create_timer(1.0, self.tick)
        self.get_logger().info(f'farm{farm_id}: FMS 연동 {"켬" if enable_fms else "끔"}')

    def receive_sensor(self, key, msg):
        if math.isfinite(msg.data) and (key != 'light' or 0 <= msg.data <= 4095):
            self.values[key], self.times[key] = float(msg.data), time.monotonic()

    def receive_state(self, msg):
        if msg.farm_id == self.farm_id:
            self.state, self.state_time = msg, time.monotonic()

    def tick(self):
        now = time.monotonic()
        v = {k: (x if x is not None and now - self.times[k] < SENSOR_TIMEOUT_S else None) for k, x in self.values.items()}
        state = self.state if self.state is not None and now - self.state_time < STATE_TIMEOUT_S else None
        display = String()
        display.data = '|'.join(f'{line[:16]:<16}' for line in lcd_lines(v['temperature'], v['humidity'], v['light'], state))
        self.display_pub.publish(display)
        # 지붕: FM 상태가 살아 있고 열림/닫힘일 때만 1초마다 보낸다 (ESP 가 다시 붙어도 곧 받음).
        # FM 이 끊기거나 모름 · 움직임이면 보내지 않아서 지붕은 마지막 위치에 그대로 있는다
        if state is not None and state.roof_state in self.roof_values:
            self.roof_pub.publish(Int16(data=self.roof_values[state.roof_state]))
        # FarmStatus 에는 '값 없음' 표시가 없다. 값이 하나라도 없으면 보내지 않고, FM 은 3초 뒤 끊김으로 본다
        if self.status_pub is not None and None not in v.values():
            msg = self.FarmStatus()
            msg.farm_id = self.farm_id
            msg.temperature = v['temperature']
            msg.humidity = v['humidity']
            msg.illuminance = float(estimate_lux(v['light']))   # 추정 lux (보정 전)
            msg.light_on = False      # 조명 장치 없음
            msg.servo1_deg = 0        # 지붕 서보는 아직 잠금 (ROOF_MOTORS_ENABLED=0)
            msg.servo2_deg = 0
            msg.stamp = self.get_clock().now().to_msg()
            self.status_pub.publish(msg)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--farm-id', type=int, default=1, choices=range(1, 256))
    parser.add_argument('--enable-fms', action='store_true', help='/farm{N}/status 발행, /farm{N}/display_state 구독')
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = FarmBridge(args.farm_id, args.enable_fms)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
