#!/usr/bin/env python3
"""
5단계: 오도메트리 / 정지 시험 (로봇이 실제로 움직입니다)

    python3 odom_test.py move -0.20            # 후진 20cm (오도메트리 기준으로 멈춤)
    python3 odom_test.py move 0.20             # 전진 20cm
    python3 odom_test.py turn 15               # 제자리 반시계 15° (위에서 볼 때)
    python3 odom_test.py turn -15              # 제자리 시계 15°
    python3 odom_test.py move -0.20 --repeat 3 # 3번 반복 (매번 Enter로 시작)

동작:
  - 시작 전 Enter를 눌러야 움직임. 움직이는 중 Ctrl+C → 즉시 정지.
  - 속도 상한: 직진 0.05 m/s, 회전 0.5 rad/s. 시간 제한(예상 시간의 2배 + 2초) 넘으면 정지.
  - 끝나면 '오도메트리가 잰 값'을 출력하고, 줄자로 잰 실제 값을 입력받아 odom_test.csv 에 기록.
"""
import argparse
import csv
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions

V_MAX = 0.05   # m/s
W_MAX = 0.5    # rad/s


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class OdomTest(Node):
    def __init__(self, args):
        super().__init__('odom_test')
        self.args = args
        self.pub = self.create_publisher(Twist, args.cmd_topic, 10)
        self.create_subscription(Odometry, args.odom_topic, self.cb, qos_profile_sensor_data)
        self.pose = None   # (x, y, yaw)
        self.t_odom = 0.0

    def cb(self, msg):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_of(p.orientation))
        self.t_odom = time.time()

    def send(self, v=0.0, w=0.0):
        t = Twist()
        t.linear.x = float(max(-V_MAX, min(V_MAX, v)))
        t.angular.z = float(max(-W_MAX, min(W_MAX, w)))
        self.pub.publish(t)

    def stop(self, n=5):
        for _ in range(n):
            self.send(0.0, 0.0)
            time.sleep(0.02)

    def spin_for(self, sec):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def wait_odom(self, timeout=3.0):
        end = time.time() + timeout
        while self.pose is None and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        return self.pose is not None


def run_once(node, mode, target, args):
    """target: move → m (부호 = 방향), turn → deg (+ = 반시계)"""
    x0, y0, th0 = node.pose
    if mode == 'move':
        speed = min(abs(args.speed), V_MAX)
        t_limit = abs(target) / speed * 2 + 2
    else:
        speed = min(abs(math.radians(args.wspeed)), W_MAX)
        t_limit = abs(math.radians(target)) / speed * 2 + 2

    t_start = time.time()
    acc_yaw = 0.0
    last_th = th0
    reason = 'done'
    while True:
        rclpy.spin_once(node, timeout_sec=0.02)
        now = time.time()
        if now - node.t_odom > 0.5:
            reason = 'odom 끊김'
            break
        if now - t_start > t_limit:
            reason = '시간 초과'
            break
        x, y, th = node.pose
        acc_yaw += wrap(th - last_th)
        last_th = th
        if mode == 'move':
            done = (x - x0) * math.cos(th0) + (y - y0) * math.sin(th0)   # 처음 방향 기준 이동
            remain = target - done
            if abs(remain) < 0.002 or remain * target < 0:
                break
            v = math.copysign(max(0.01, min(speed, 1.5 * abs(remain))), remain)
            node.send(v, 0.0)
        else:
            remain = math.radians(target) - acc_yaw
            if abs(remain) < math.radians(0.5) or remain * target < 0:
                break
            w = math.copysign(max(0.08, min(speed, 2.0 * abs(remain))), remain)
            node.send(0.0, w)
    node.stop()
    node.spin_for(1.0)   # 멈춘 뒤 밀린 양까지 반영

    x, y, th = node.pose
    acc_yaw += wrap(th - last_th)
    fwd = (x - x0) * math.cos(th0) + (y - y0) * math.sin(th0)
    side = -(x - x0) * math.sin(th0) + (y - y0) * math.cos(th0)
    dyaw = math.degrees(acc_yaw)
    print(f'  [{reason}] {time.time() - t_start:.1f}s  오도메트리: 앞뒤 {fwd * 100:+.1f}cm  옆 {side * 100:+.1f}cm  회전 {dyaw:+.1f}°')
    return reason, fwd, side, dyaw


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('mode', choices=['move', 'turn'])
    ap.add_argument('target', type=float, help='move: m (−면 후진) / turn: deg (+면 반시계)')
    ap.add_argument('--speed', type=float, default=0.03, help='직진 속도 m/s (최대 0.05)')
    ap.add_argument('--wspeed', type=float, default=20.0, help='회전 속도 deg/s (최대 약 28)')
    ap.add_argument('--repeat', type=int, default=1)
    ap.add_argument('--cmd-topic', default='/cmd_vel')
    ap.add_argument('--odom-topic', default='/odom')
    ap.add_argument('--log', default='odom_test.csv')
    args = ap.parse_args()

    if args.mode == 'move' and abs(args.target) > 0.5:
        sys.exit('안전을 위해 move 는 ±0.5m 이내만 허용합니다.')
    if args.mode == 'turn' and abs(args.target) > 360:
        sys.exit('turn 은 ±360° 이내만 허용합니다.')

    # Ctrl+C 때 rclpy가 먼저 종료되지 않게 해서, 정지 명령을 확실히 보낼 수 있게 함
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = OdomTest(args)
    try:
        if not node.wait_odom():
            print(f'{args.odom_topic} 가 들어오지 않습니다. bringup / ROS_DOMAIN_ID 를 확인하세요.')
            return
        node.stop()
        unit = 'cm' if args.mode == 'move' else '°'
        for i in range(args.repeat):
            desc = (f'{"후진" if args.target < 0 else "전진"} {abs(args.target) * 100:.0f}cm' if args.mode == 'move'
                    else f'{"반시계" if args.target > 0 else "시계"} {abs(args.target):.0f}°')
            input(f'\n[{i + 1}/{args.repeat}] {desc} — 주변을 비우고 Enter (중지: Ctrl+C) ')
            node.spin_for(0.2)
            reason, fwd, side, dyaw = run_once(node, args.mode, args.target, args)
            actual = input(f'  줄자/각도로 잰 실제 값({unit}, 부호 포함, 엔터=건너뜀): ').strip()
            new = not os.path.exists(args.log)
            with open(args.log, 'a', newline='') as f:
                w = csv.writer(f)
                if new:
                    w.writerow(['time', 'mode', 'target', 'reason', 'odom_fwd_cm', 'odom_side_cm', 'odom_yaw_deg', 'actual'])
                tgt = args.target * 100 if args.mode == 'move' else args.target
                w.writerow([time.strftime('%H:%M:%S'), args.mode, f'{tgt:.1f}', reason,
                            f'{fwd * 100:.2f}', f'{side * 100:.2f}', f'{dyaw:.2f}', actual])
        print(f'\n기록: {args.log}')
    except KeyboardInterrupt:
        print('\n  Ctrl+C → 정지')
    finally:
        try:
            node.stop(10)
        finally:
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
