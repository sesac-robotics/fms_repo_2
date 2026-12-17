#!/usr/bin/env python3
"""Sensor/LCD bridge with optional FMS ROS interfaces."""
import argparse
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32, Int16, String

# 조도: CdS 원시값(0~4095) -> 추정 PPFD (umol/m2/s). 보정 전 가정값이다.
# 회로 3.3V -> CdS -> ADC -> 10k -> GND, CdS는 GL5528 계열(10 lx에서 약 14 kOhm, 감마 0.7)로 가정.
# lux -> PPFD 는 햇빛 기준 약 54 lx = 1 umol/m2/s. 기준 측정기로 보정하면 아래 상수만 바꾼다.
DIVIDER_OHM = 10000.0
CDS_OHM_AT_10LX = 14000.0
CDS_GAMMA = 0.7
LUX_PER_PPFD = 54.0


def estimate_ppfd(raw):
    if raw is None:
        return None
    raw = min(max(raw, 1.0), 4094.0)
    cds_ohm = DIVIDER_OHM * (4095.0 / raw - 1.0)
    lux = 10.0 * (CDS_OHM_AT_10LX / cds_ohm) ** (1.0 / CDS_GAMMA)
    return lux / LUX_PER_PPFD


class FarmBridge(Node):
    def __init__(self, farm_id, enable_fms):
        super().__init__('farmmate_io_bridge')
        self.farm_id = farm_id
        self.values = {k: None for k in ('temperature', 'humidity', 'light')}
        self.times = dict.fromkeys(self.values, 0.0)
        self.state, self.state_time, self.farm_pub = None, 0.0, None
        self.roof_output, self.roof_output_time = None, 0.0
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.sensor_subs = [self.create_subscription(
            Float32, '/farmmate/sensor/' + suffix,
            lambda msg, name=key: self.receive_sensor(name, msg), qos)
            for key, suffix in (('temperature', 'temperature_c'), ('humidity', 'humidity_percent'), ('light', 'light_raw'))]
        self.display_pub = self.create_publisher(String, '/farmmate/display/lcd', 10)
        self.roof_command_pub = self.create_publisher(Int16, '/farmmate/roof/set_percent', 10)
        self.roof_sub = self.create_subscription(Int16, '/farmmate/roof/output_percent', self.receive_roof_output, qos)
        if enable_fms:
            try:
                from farmmate_msgs.msg import FarmIoStatus, FarmDisplayState, FarmRoofCommand, FarmRoofStatus
            except ImportError as exc:
                raise RuntimeError('Build and source fms_ws; FMS must use the same message definitions.') from exc
            self.FarmIoStatus, self.FarmRoofStatus = FarmIoStatus, FarmRoofStatus
            self.farm_pub = self.create_publisher(FarmIoStatus, f'/farm{farm_id}/io_status', qos)
            self.fms_sub = self.create_subscription(FarmDisplayState, f'/farm{farm_id}/display_state', self.receive_state, 10)
            self.fms_roof_sub = self.create_subscription(FarmRoofCommand, f'/farm{farm_id}/roof_command', self.receive_roof_command, 10)
            self.fms_roof_pub = self.create_publisher(FarmRoofStatus, f'/farm{farm_id}/roof_status', qos)
        self.timer = self.create_timer(1.0, self.tick)
        self.get_logger().info(f'Farm {farm_id}: FMS interfaces enabled={enable_fms}')

    def receive_sensor(self, key, msg):
        if math.isfinite(msg.data) and (key != 'light' or 0 <= msg.data <= 4095):
            self.values[key], self.times[key] = float(msg.data), time.monotonic()

    def receive_state(self, msg):
        if msg.farm_id == self.farm_id:
            self.state, self.state_time = msg, time.monotonic()

    def receive_roof_command(self, msg):
        if msg.farm_id == self.farm_id and 0 <= msg.target_percent <= 100:
            command = Int16(); command.data = msg.target_percent
            self.roof_command_pub.publish(command)

    def receive_roof_output(self, msg):
        self.roof_output = msg.data if 0 <= msg.data <= 100 else None
        self.roof_output_time = time.monotonic()

    def tick(self):
        now = time.monotonic()
        v = {k: (x if x is not None and now - self.times[k] < 8 else None) for k, x in self.values.items()}
        state = self.state if self.state is not None and now - self.state_time < 5 else None
        temp = '--' if v['temperature'] is None else f"{v['temperature']:.1f}"
        hum = '--' if v['humidity'] is None else f"{v['humidity']:.0f}"
        ppfd = estimate_ppfd(v['light'])
        light = '--' if ppfd is None else str(round(ppfd))
        # 윗줄: 온도 C, 습도 %, 추정 PPFD (예: "21.1C 37% P3")
        top = f'{temp}C {hum}% P{light}'
        # 아랫줄: 지붕 ON(열림)/OFF(닫힘), 에어컨(AC)·히터(HT) 중 켜진 쪽 하나. 둘 다 꺼지면 A/H:OFF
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
        lines = top, f'ROOF:{roof:<4}{climate}'
        display = String(); display.data = '|'.join(f'{line[:16]:<16}' for line in lines)
        self.display_pub.publish(display)
        if self.farm_pub is not None:
            msg = self.FarmIoStatus(); msg.farm_id = self.farm_id
            msg.stamp = self.get_clock().now().to_msg()
            for key, field in (('temperature', 'temperature_c'), ('humidity', 'humidity_percent'), ('light', 'light_raw')):
                setattr(msg, key + ('_raw_valid' if key == 'light' else '_valid'), v[key] is not None)
                setattr(msg, field, (round(v[key]) if key == 'light' else v[key]) if v[key] is not None else (0 if key == 'light' else 0.0))
            self.farm_pub.publish(msg)
            roof = self.FarmRoofStatus(); roof.farm_id = self.farm_id
            roof.stamp = self.get_clock().now().to_msg()
            roof.output_valid = self.roof_output is not None and now - self.roof_output_time < 3
            roof.output_percent = self.roof_output if roof.output_valid else 0
            self.fms_roof_pub.publish(roof)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--farm-id', type=int, default=1, choices=range(1, 256))
    parser.add_argument('--enable-fms', action='store_true')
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
