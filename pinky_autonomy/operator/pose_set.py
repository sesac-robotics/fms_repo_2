#!/usr/bin/env python3
"""
[PC] AMCL 초기 위치 지정 — RViz 2D Pose Estimate 대신 (2026-12-09)

  python3 pose_set.py 1.91 2.55 24 --ns mate4     # 숫자로 바로 (x m, y m, yaw 도)
  python3 pose_set.py --ns mate4                  # 키보드로 미세 조정 (현재 /mate4/amcl_pose 에서 시작)
  python3 pose_set.py 1.91 2.55 24 --ns mate4 --nudge   # 숫자로 놓고 이어서 미세 조정

미세 조정 키 (누를 때마다 바로 /<ns>/initialpose 발행):
  w / s   로봇 앞 / 뒤로      a / d   로봇 왼쪽 / 오른쪽으로      q / e   반시계 / 시계 회전
  1 2 5   한 번에 움직일 양: 1 = 1cm·1°, 2 = 2cm·2°, 5 = 5cm·5°  (처음 1)
  p       지금 값 출력 (경로 파일에 붙여 넣기 좋게)      Enter / x   끝
  → RViz 에서 라이다 점(/mate4/scan)이 지도 벽에 겹칠 때까지 누르면 됨

AMCL 은 로봇이 움직이지 않으면 다시 계산하지 않으므로(update_min_d), 정지 상태에선 지정한 값이 그대로 유지됨.
"""
import argparse
import math
import select
import sys
import termios
import threading
import time
import tty

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class PoseSetter(Node):
    def __init__(self, ns, frame):
        super().__init__('pose_set')
        pre = f'/{ns}' if ns else ''
        self.frame = frame
        self.lock = threading.Lock()
        self.amcl = None
        self.pub = self.create_publisher(PoseWithCovarianceStamped, f'{pre}/initialpose', 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(PoseWithCovarianceStamped, f'{pre}/amcl_pose', self.on_amcl, qos)
        self.topic = f'{pre}/initialpose'

    def on_amcl(self, m):
        p = m.pose.pose
        with self.lock:
            self.amcl = (p.position.x, p.position.y, yaw_of(p.orientation))

    def get_amcl(self):
        with self.lock:
            return self.amcl

    def send(self, x, y, yaw):
        m = PoseWithCovarianceStamped()
        m.header.frame_id = self.frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
        m.pose.pose.orientation.z = math.sin(yaw / 2.0)
        m.pose.pose.orientation.w = math.cos(yaw / 2.0)
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.02 ** 2          # 2cm
        cov[35] = math.radians(2.0) ** 2     # 2°
        m.pose.covariance = cov
        self.pub.publish(m)


def show(x, y, yaw, step, prefix=''):
    sys.stdout.write(f'\r{prefix}x={x:.3f} y={y:.3f} yaw={math.degrees(yaw):+.1f}°  (한 번에 {step}cm·{step}°)      ')
    sys.stdout.flush()


def nudge(node, x, y, yaw):
    step = 1
    print('w/s 앞뒤  a/d 좌우  q/e 회전  1/2/5 단위  p 출력  Enter/x 끝')
    old = termios.tcgetattr(sys.stdin)
    tty.setcbreak(sys.stdin.fileno())
    try:
        show(x, y, yaw, step)
        while True:
            if not select.select([sys.stdin], [], [], 0.2)[0]:
                continue
            k = sys.stdin.read(1)
            d, a = step / 100.0, math.radians(step)
            c, s = math.cos(yaw), math.sin(yaw)
            if k in ('\n', '\r', 'x'):
                break
            elif k in '125':
                step = int(k)
            elif k == 'w':
                x, y = x + d * c, y + d * s
            elif k == 's':
                x, y = x - d * c, y - d * s
            elif k == 'a':
                x, y = x - d * s, y + d * c
            elif k == 'd':
                x, y = x + d * s, y - d * c
            elif k == 'q':
                yaw = math.atan2(math.sin(yaw + a), math.cos(yaw + a))
            elif k == 'e':
                yaw = math.atan2(math.sin(yaw - a), math.cos(yaw - a))
            elif k == 'p':
                print(f'\n    x: {x:.2f}\n    y: {y:.2f}\n    yaw: {math.degrees(yaw):.1f}')
            else:
                continue
            if k in 'wsadqe':
                node.send(x, y, yaw)
            show(x, y, yaw, step)
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
    print(f'\n최종: x={x:.3f} y={y:.3f} yaw={math.degrees(yaw):.1f}°')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('pose', nargs='*', type=float, help='x y yaw(도) — 없으면 현재 amcl_pose 에서 미세 조정')
    ap.add_argument('--ns', default='', help='로봇 이름표 (mate4 → /mate4/initialpose)')
    ap.add_argument('--frame', default='map')
    ap.add_argument('--nudge', action='store_true', help='숫자로 놓은 뒤 이어서 미세 조정')
    args = ap.parse_args()
    if args.pose and len(args.pose) != 3:
        raise SystemExit('위치는 x y yaw(도) 세 개')

    rclpy.init()
    node = PoseSetter(args.ns, args.frame)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    try:
        t0 = time.monotonic()                # 구독자(AMCL) 연결을 잠깐 기다림
        while node.pub.get_subscription_count() == 0 and time.monotonic() - t0 < 3.0:
            time.sleep(0.1)
        if node.pub.get_subscription_count() == 0:
            print(f'[주의] {node.topic} 를 듣는 노드가 없음 (AMCL 이 켜져 있는지, --ns 가 맞는지 확인)')

        if args.pose:
            x, y, yaw = args.pose[0], args.pose[1], math.radians(args.pose[2])
            for _ in range(3):
                node.send(x, y, yaw)
                time.sleep(0.1)
            print(f'{node.topic} 발행: x={x:.3f} y={y:.3f} yaw={args.pose[2]:.1f}°')
            if not args.nudge:
                return
        else:
            t0 = time.monotonic()
            while node.get_amcl() is None and time.monotonic() - t0 < 3.0:
                time.sleep(0.1)
            cur = node.get_amcl()
            if cur is None:
                raise SystemExit('amcl_pose 를 못 받음 — 숫자로 먼저 지정: python3 pose_set.py x y yaw --ns … --nudge')
            x, y, yaw = cur
            print(f'현재 amcl_pose 에서 시작: x={x:.3f} y={y:.3f} yaw={math.degrees(yaw):.1f}°')
        nudge(node, x, y, yaw)
    except KeyboardInterrupt:
        print()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
