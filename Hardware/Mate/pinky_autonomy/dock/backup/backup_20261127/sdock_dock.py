#!/usr/bin/env python3
"""
선반 앞 후면 도킹 (PC에서 실행, /scan + /odom → /cmd_vel)
vdock_dock.py 와 같은 구조·같은 제어 법칙(vdock_ctrl.py). 인식만 V → 선반 앞면(sdock_core.py)으로 바꿈.

    python3 sdock_dock.py --dry-run     # 먼저: 계산만 하고 로봇은 안 움직임 (명령값만 화면에 표시)
    python3 sdock_dock.py               # 실제 도킹

키 (sdock_dock 창을 클릭한 상태에서):
  Space : 도킹 시작 / 즉시 정지
  q,ESC : 정지 후 종료        (터미널에서 Ctrl+C 도 정지 후 종료)

상태:
  IDLE     대기 (정지)
  ROTATE   방향이 많이 틀어져 있으면 제자리 회전
  APPROACH 선반 중심축을 따라 후진하며 옆/각도 보정
  FINAL    앞면까지 --d-gate(기본 30cm) 이하: 천천히 후진, --d-stop(기본 19cm = 바구니 끝이 앞면 3cm 앞) 되면 정지
  BACKOFF  게이트에서 정렬이 안 됐으면 45cm까지 앞으로 빠져나와 다시 시도 (최대 2번)
  DONE / FAIL

기록: sdock_runs.csv (회차별 요약), sdock_trace/run_XX.csv (프레임별)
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

from sdock_core import ShelfParams, detect_shelf
from sdock_offline import draw
from vdock_ctrl import CtrlParams, approach_cmd, final_cmd, steer, wrap

RUNS_CSV = 'sdock_runs.csv'
TRACE_DIR = 'sdock_trace'

V_CAP = 0.04   # m/s 절대 상한
W_CAP = 0.6    # rad/s 절대 상한


class Dock(Node):
    def __init__(self, args):
        super().__init__('sdock_dock')
        self.args = args
        roi = 85.0 if args.front == 'open' else 70.0   # 열린 선반 안으로 들어가면 옆판이 옆쪽(70° 넘게)에 보임
        self.vp = ShelfParams(roi_deg=roi, angle_offset_deg=args.offset, width=args.width / 100, depth=args.depth / 100,
                    open_front=args.front == 'open', side_t=args.side_t / 100)
        self.c = CtrlParams(d_stop=args.d_stop / 100.0, d_gate=args.d_gate / 100.0, d_backoff=args.d_backoff / 100.0,
                            look=args.look / 100.0, k_w=args.k_w)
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
        self.hist = deque(maxlen=max(1, args.stack))
        self.was_running = False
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
        # 도킹 중에는 직전에 고른 선반 근처만 봄 (이웃 선반으로 목표가 바뀌지 않게)
        running = self.state not in ('IDLE', 'DONE', 'FAIL')
        prev = self.res.apex if (running and self.res is not None and now - self.t_seen < 0.6) else None
        rng = np.asarray(m.ranges, dtype=np.float64)
        rng = np.where(np.isfinite(rng), rng, np.inf)
        if running:
            # 움직이는 중: 최근 몇 장만 겹침. 후진할 때는 뒤판이 점점 가까워져 최솟값 = 가장 최근 값이라 치우침이 거의 없음
            if not self.was_running:
                self.hist.clear()
            self.hist.append(rng)
            while len(self.hist) > max(1, self.args.run_stack):
                self.hist.popleft()
            rng = np.min(np.stack(self.hist), axis=0)
        else:
            # 정지 상태(시작 전·끝난 뒤): 최근 N개 스캔을 각도별 최솟값으로 겹침
            # → 열린 선반의 얇은 옆판 모서리가 멀리서도 잡힘 (실측: 80cm에서 1장 0/30 → 10장 16/21)
            if self.was_running:
                self.hist.clear()
            self.hist.append(rng)
            rng = np.min(np.stack(self.hist), axis=0)
        self.was_running = running
        res, segs = detect_shelf(rng, m.angle_min, m.angle_increment, self.vp, prev_apex=prev)
        self.res, self.segs = res, segs
        if res:
            yaw = wrap(res.yaw_err - math.radians(self.args.yaw_bias))
            # lat_bias: 로봇 몸체가 선반 가운데에 있을 때 라이다가 읽는 lat (라이다가 몸체 중심에서 벗어난 만큼)
            meas = (res.dist, res.lateral - self.args.lat_bias / 100.0, yaw)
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
            new = not os.path.exists(RUNS_CSV)
            with open(RUNS_CSV, 'a', newline='') as f:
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
            self.msg = '선반이 안 보여서 시작 못 함'
            print('  ' + self.msg)
            return
        d, l, y = self.est
        self.run_info = {'t0': time.time(), 'start': (d * 100, l * 100, math.degrees(y))}
        self.retry = 0
        self.final_start = None
        os.makedirs(TRACE_DIR, exist_ok=True)
        f = open(f'{TRACE_DIR}/run_{self.run_no:02d}.csv', 'w', newline='')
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
            return self.finish('FAIL', f'{self.state} 중 선반 놓침')
        d, l, y = self.est
        v = w = 0.0   # v = 가상 전진(실제 후진) 속도

        if self.state == 'APPROACH':
            e = steer(d, l, y, c)
            if abs(math.degrees(e)) > c.rot_first_deg and d > c.d_gate:
                self.state = 'ROTATE'
            elif d < c.d_gate:
                if abs(l) > c.gate_lat or abs(math.degrees(y)) > c.gate_yaw_deg:
                    if self.retry >= c.max_retry:
                        return self.finish('FAIL', f'게이트 정렬 실패 (lat {l * 100:+.1f}, yaw {math.degrees(y):+.1f})')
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
                v = -0.03                      # 실제로는 앞으로(선반에서 멀어짐)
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
                    math.hypot(self.odom[0] - self.final_start[0], self.odom[1] - self.final_start[1])
                    > (c.d_gate - c.d_stop) + 0.05):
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
        if not os.path.exists(RUNS_CSV):
            return 1
        with open(RUNS_CSV) as f:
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
    ap.add_argument('--d-stop', type=float, default=19.0,
                    help='라이다-앞면 거리(cm)가 이 값 이하면 정지. 기본 19 = 라이다→바구니 끝 16 + 간격 3 (실측으로 바꿀 것)')
    ap.add_argument('--d-gate', type=float, default=30.0, help='이 거리(cm)에서 정렬 검사 후 FINAL')
    ap.add_argument('--d-backoff', type=float, default=45.0, help='게이트 실패 시 이 거리(cm)까지 빠져나옴')
    ap.add_argument('--width', type=float, default=30.0, help='선반 폭 cm')
    ap.add_argument('--depth', type=float, default=15.0,
                    help='선반 깊이 cm. 열린 선반은 옆판 앞 모서리 → 뒤판 안쪽 면까지')
    ap.add_argument('--front', choices=['open', 'closed'], default='open',
                    help='open = 라이다 높이에 앞판 없는 열린 선반(뒤판+옆판으로 인식), closed = 앞면이 막힌 선반')
    ap.add_argument('--side-t', type=float, default=1.0, help='열린 선반 옆판 두께 cm')
    ap.add_argument('--stack', type=int, default=10, help='정지 상태에서 겹칠 스캔 수 (처음 인식용, 1 = 겹치지 않음)')
    ap.add_argument('--run-stack', type=int, default=1,
                    help='움직이는 중 겹칠 스캔 수. 3으로 했던 run 05~08에서 회전 지연으로 휘청임 → 기본 1')
    ap.add_argument('--look', type=float, default=15.0,
                    help='접근 때 축 위 몇 cm 앞을 겨냥할지 (V 도킹 8cm. 작을수록 옆 오차를 급하게 꺾어 휘청임)')
    ap.add_argument('--k-w', type=float, default=1.0, help='접근 때 방향 오차 → 회전 이득 (V 도킹 1.5)')
    ap.add_argument('--lat-bias', type=float, default=0.0,
                    help='로봇 몸체가 선반 가운데일 때 라이다가 읽는 lat(cm). 도킹은 lat이 이 값이 되도록 맞춤')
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
            cv2.imshow('sdock_dock', img)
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
