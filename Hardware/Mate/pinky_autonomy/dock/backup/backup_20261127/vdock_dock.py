#!/usr/bin/env python3
"""
6단계: V자 후면 도킹 (PC에서 실행, /scan + /odom → /cmd_vel)

    python3 vdock_dock.py --dry-run     # 먼저: 계산만 하고 로봇은 안 움직임 (명령값만 화면에 표시)
    python3 vdock_dock.py               # 실제 도킹

키 (vdock_dock 창을 클릭한 상태에서):
  Space : 도킹 시작 / 즉시 정지
  q,ESC : 정지 후 종료        (터미널에서 Ctrl+C 도 정지 후 종료)

상태:
  IDLE     대기 (정지)
  ROTATE   방향이 많이 틀어져 있으면 제자리 회전
  APPROACH V 축을 따라 후진하며 옆/각도 보정
  FINAL    V 입구 근처(꼭짓점까지 33cm 이하): 천천히 곧게 후진, 닿거나 --d-stop(기본 19.7cm) 되면 정지
  BACKOFF  입구에서 정렬이 안 됐으면 50cm까지 앞으로 빠져나와 다시 시도 (최대 2번)
  DONE / FAIL

기록: vdock_runs.csv (회차별 요약), vdock_trace/run_XX.csv (프레임별)
"""
import argparse
import csv
import math
import os
import time
from collections import deque

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan

from vdock_core import VParams, detect_v
from vdock_ctrl import CtrlParams, approach_cmd, final_cmd, steer, wrap
from vdock_offline import draw

V_CAP = 0.04   # m/s 절대 상한
W_CAP = 0.6    # rad/s 절대 상한


class Dock(Node):
    def __init__(self, args):
        super().__init__('vdock_dock')
        self.args = args
        self.vp = VParams(angle_offset_deg=args.offset)
        self.c = CtrlParams(d_stop=args.d_stop / 100.0)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)

        self.state = 'IDLE'
        self.msg = ''
        self.cmd = (0.0, 0.0)          # (cmd linear.x, angular.z) 실제 보낼 값
        self.scan = None
        self.t_scan = 0.0
        self.res = None
        self.segs = []
        self.est = None                # 평활화한 (dist, lat, yaw)
        self.t_seen = 0.0
        self.odom = None
        self.odom_hist = deque()
        self.run_no = self.next_run_no()
        self.trace = None
        self.run_info = None
        self.retry = 0
        self.final_start = None

    # ---------- 입력 ----------
    def on_odom(self, m):
        p = m.pose.pose.position
        self.odom = (p.x, p.y)
        now = time.time()
        self.odom_hist.append((now, p.x, p.y))
        while self.odom_hist and now - self.odom_hist[0][0] > 2.0:
            self.odom_hist.popleft()

    def on_scan(self, m):
        now = time.time()
        self.t_scan = now
        self.scan = (list(m.ranges), m.angle_min, m.angle_increment)
        res, segs = detect_v(m.ranges, m.angle_min, m.angle_increment, self.vp)
        self.res, self.segs = res, segs
        if res:
            yaw = wrap(res.yaw_err - math.radians(self.args.yaw_bias))
            meas = (res.dist, res.lateral, yaw)
            if self.est is None or now - self.t_seen > 0.5:
                self.est = meas
            else:
                a = 0.6
                self.est = tuple(a * m_ + (1 - a) * e for m_, e in zip(meas, self.est))
            self.t_seen = now
        self.step(now)

    # ---------- 제어 ----------
    def moved_recent(self, sec):
        if len(self.odom_hist) < 2:
            return None
        now = self.odom_hist[-1][0]
        old = [h for h in self.odom_hist if now - h[0] >= sec]
        if not old:
            return None
        o = old[-1]
        return math.hypot(self.odom_hist[-1][1] - o[1], self.odom_hist[-1][2] - o[2])

    def finish(self, state, msg):
        self.state = state
        self.msg = msg
        self.cmd = (0.0, 0.0)
        self.send(0.0, 0.0)
        if self.run_info is not None:
            e = self.est or (float('nan'),) * 3
            dur = time.time() - self.run_info['t0']
            row = [self.run_no, time.strftime('%H:%M:%S'), 'dry' if self.args.dry_run else 'live',
                   *[f'{v:.2f}' for v in self.run_info['start']], state, msg,
                   f'{e[0] * 100:.2f}', f'{e[1] * 100:.2f}', f'{math.degrees(e[2]):.2f}',
                   f'{dur:.1f}', self.retry]
            new = not os.path.exists('vdock_runs.csv')
            with open('vdock_runs.csv', 'a', newline='') as f:
                w = csv.writer(f)
                if new:
                    w.writerow(['run', 'time', 'mode', 'start_dist_cm', 'start_lat_cm', 'start_yaw_deg',
                                'result', 'reason', 'end_dist_cm', 'end_lat_cm', 'end_yaw_deg', 'sec', 'retry'])
                w.writerow(row)
            print(f'  [run {self.run_no:02d}] {state} ({msg})  끝: dist {e[0] * 100:.1f}cm  '
                  f'lat {e[1] * 100:+.1f}cm  yaw {math.degrees(e[2]):+.1f}°  {dur:.1f}s  재시도 {self.retry}')
            self.run_info = None
            if self.trace:
                self.trace[0].close()
                self.trace = None
            self.run_no += 1

    def start(self):
        if self.est is None or time.time() - self.t_seen > 0.5:
            self.msg = 'V가 안 보여서 시작 못 함'
            print('  ' + self.msg)
            return
        d, l, y = self.est
        self.run_info = {'t0': time.time(), 'start': (d * 100, l * 100, math.degrees(y))}
        self.retry = 0
        self.final_start = None
        os.makedirs('vdock_trace', exist_ok=True)
        f = open(f'vdock_trace/run_{self.run_no:02d}.csv', 'w', newline='')
        w = csv.writer(f)
        w.writerow(['t', 'state', 'det', 'dist', 'lat', 'yaw_deg', 'cmd_v', 'cmd_w', 'odom_x', 'odom_y'])
        self.trace = (f, w)
        self.state = 'APPROACH'
        self.msg = ''
        print(f'  [run {self.run_no:02d}] 시작: dist {d * 100:.1f}cm  lat {l * 100:+.1f}cm  yaw {math.degrees(y):+.1f}°'
              f'{"  (DRY RUN)" if self.args.dry_run else ""}')

    def step(self, now):
        c = self.c
        if self.state in ('IDLE', 'DONE', 'FAIL'):
            self.cmd = (0.0, 0.0)
            return
        if now - self.run_info['t0'] > self.args.max_time:
            return self.finish('FAIL', '시간 초과')
        lost = now - self.t_seen > 0.6
        if lost:
            return self.finish('FAIL', f'{self.state} 중 V 놓침')
        d, l, y = self.est
        v = w = 0.0   # v = 가상 전진(실제 후진) 속도

        if self.state == 'APPROACH':
            e = steer(d, l, y, c)
            if abs(math.degrees(e)) > c.rot_first_deg and d > c.d_gate:
                self.state = 'ROTATE'
            elif d < c.d_gate:
                if abs(l) > c.gate_lat or abs(math.degrees(y)) > c.gate_yaw_deg:
                    if self.retry >= c.max_retry:
                        return self.finish('FAIL', f'입구 정렬 실패 (lat {l * 100:+.1f}, yaw {math.degrees(y):+.1f})')
                    self.retry += 1
                    self.state = 'BACKOFF'
                else:
                    self.state = 'FINAL'
                    self.final_start = self.odom
            else:
                v, w = approach_cmd(d, l, y, c)

        if self.state == 'ROTATE':
            e = steer(d, l, y, c)
            if abs(math.degrees(e)) < c.rot_done_deg:
                self.state = 'APPROACH'
            else:
                w = max(-c.w_max, min(c.w_max, 1.5 * e))
                w = math.copysign(max(abs(w), 0.15), w)

        if self.state == 'BACKOFF':
            if d >= c.d_backoff:
                self.state = 'APPROACH'
            else:
                v = -0.03                      # 실제로는 앞으로(V에서 멀어짐)
                w = 0.0

        if self.state == 'FINAL':
            if d <= c.d_stop:
                return self.finish('DONE', f'거리 {d * 100:.1f}cm 도착')
            moved = self.moved_recent(0.8)
            if (self.final_start is not None and self.odom is not None and
                    math.hypot(self.odom[0] - self.final_start[0], self.odom[1] - self.final_start[1]) > 0.03
                    and moved is not None and moved < 0.003):
                return self.finish('DONE', '접촉(멈춤 감지)')
            if (self.final_start is not None and self.odom is not None and
                    math.hypot(self.odom[0] - self.final_start[0], self.odom[1] - self.final_start[1]) > 0.20):
                return self.finish('FAIL', 'FINAL 최대 거리 초과')
            v, w = final_cmd(d, l, y, c)

        lin = max(-V_CAP, min(V_CAP, -v))      # 가상 전진 = 실제 후진
        ang = max(-W_CAP, min(W_CAP, w))
        self.cmd = (lin, ang)
        if self.trace:
            o = self.odom or (float('nan'), float('nan'))
            self.trace[1].writerow([f'{now:.3f}', self.state, int(self.res is not None), f'{d:.4f}', f'{l:.4f}',
                                    f'{math.degrees(y):.2f}', f'{lin:.3f}', f'{ang:.3f}', f'{o[0]:.4f}', f'{o[1]:.4f}'])

    def send(self, lin, ang):
        t = Twist()
        if not self.args.dry_run:
            t.linear.x = float(lin)
            t.angular.z = float(ang)
        self.pub.publish(t)

    def tick(self):
        """20Hz: 명령 보내기 + 라이다 끊김 감시"""
        if self.state not in ('IDLE', 'DONE', 'FAIL') and time.time() - self.t_scan > 0.4:
            self.finish('FAIL', '/scan 끊김')
        self.send(*self.cmd)

    @staticmethod
    def next_run_no():
        if not os.path.exists('vdock_runs.csv'):
            return 1
        with open('vdock_runs.csv') as f:
            rows = list(csv.reader(f))
        try:
            return int(rows[-1][0]) + 1
        except (ValueError, IndexError):
            return 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dry-run', action='store_true', help='계산만, 로봇은 정지 명령만 받음')
    ap.add_argument('--offset', type=float, default=0.0, help='라이다 각도 보정 (후면 주차 = 0)')
    ap.add_argument('--yaw-bias', type=float, default=2.9, help='측정 yaw에서 뺄 값(도). 3단계 결과 약 +2.9°')
    ap.add_argument('--max-time', type=float, default=60.0)
    ap.add_argument('--d-stop', type=float, default=19.7, help='라이다-꼭짓점 이 거리(cm) 이하면 정지. V2+바구니 접촉 실측 19.0cm (2026-11-25)')
    args = ap.parse_args()

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Dock(args)
    last_tick = 0.0
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=0.01)
            now = time.time()
            if now - last_tick >= 0.05:
                last_tick = now
                node.tick()
            if node.scan is not None:
                rng, amin, inc = node.scan
                img = draw(rng, amin, inc, node.res, node.segs, node.vp, '', S=700, view=1.0)
            else:
                img = np.zeros((700, 700, 3), np.uint8)
            col = {'IDLE': (200, 200, 200), 'DONE': (0, 255, 0), 'FAIL': (0, 0, 255)}.get(node.state, (0, 200, 255))
            label = f'{node.state}' + ('  [DRY RUN]' if args.dry_run else '')
            cv2.putText(img, label, (10, 640), cv2.FONT_HERSHEY_SIMPLEX, 0.9, col, 2)
            if node.est:
                d, l, y = node.est
                cv2.putText(img, f'est dist {d * 100:.1f} lat {l * 100:+.1f} yaw {math.degrees(y):+.1f} (bias {args.yaw_bias:+.1f})',
                            (10, 600), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
            cv2.putText(img, f'cmd v {node.cmd[0]:+.3f} w {node.cmd[1]:+.2f}  retry {node.retry}  {node.msg}',
                        (10, 675), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
            cv2.imshow('vdock_dock', img)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), 27):
                break
            if key == ord(' '):
                if node.state in ('IDLE', 'DONE', 'FAIL'):
                    node.start()
                else:
                    node.finish('FAIL', 'Space로 중지')
    except KeyboardInterrupt:
        print('\n  Ctrl+C → 정지')
    finally:
        try:
            if node.state not in ('IDLE', 'DONE', 'FAIL'):
                node.finish('FAIL', '종료')
            for _ in range(10):
                node.send(0.0, 0.0)
                time.sleep(0.02)
        finally:
            cv2.destroyAllWindows()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
