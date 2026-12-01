#!/usr/bin/env python3
"""
후면 도킹 노드 — V자 스테이션·선반 공통 (PC에서 실행, /scan + /odom → /cmd_vel)
2026-11-27 vdock_dock.py + sdock_dock.py 병합. 대상별 기본값은 dock_targets.py, 제어 법칙은 dock_ctrl.py.

    python3 dock.py --target shelf --dry-run   # 먼저: 계산만 하고 로봇은 안 움직임 (명령값만 화면에 표시)
    python3 dock.py --target shelf             # 선반 도킹 (확정값: --d-stop 6.3 --lat-bias -0.7 가 기본)
    python3 dock.py --target v                 # V자 도킹 (예전 vdock_dock.py 와 같은 동작)
    python3 dock.py --target shelf --help      # 대상별 옵션과 기본값 보기

키 (창을 클릭한 상태에서):
  Space : 도킹 시작 / 즉시 정지
  q,ESC : 정지 후 종료        (터미널에서 Ctrl+C 도 정지 후 종료)

상태:
  IDLE     대기 (정지)
  ROTATE   방향이 많이 틀어져 있으면 제자리 회전
  APPROACH 대상 중심축을 따라 후진하며 옆/각도 보정
  FINAL    --d-gate 이하: 천천히 후진, --d-stop 되거나 닿으면(바퀴 멈춤) 정지
  BACKOFF  게이트에서 정렬이 안 됐으면 --d-backoff 까지 앞으로 빠져나와 다시 시도 (최대 2번)
  DONE / FAIL

원격 모드 (--remote, 2026-11-30 추가 — 오케스트레이터용, 창 없음):
  /dock/enable (Bool) 하트비트: False→True 로 바뀔 때 도킹 시작 요청(req 번호 +1) → WAIT(최대 1초 대상 찾기) → APPROACH…
     True 가 1초 끊기면 FAIL(하트비트 끊김) — 그 뒤엔 False 를 한 번 받아야 다음 요청을 받음. False 를 받으면 FAIL(중지 요청)
  Gazebo: --scan-timeout 1.0 --yaw-bias 0
  /dock/status (String, 10Hz): "<상태> req=<번호> run=<번호> dist=.. lat=.. yaw=.. | <메시지>"
  /cmd_vel 은 도킹 중에만 보냄 (대기 중 0 을 계속 보내면 Nav2·비전 주행 명령을 덮어씀)
    python3 dock.py --target charger --remote

기록: <대상>_runs.csv (회차별 요약), <대상>_trace/run_XX.csv (프레임별)
      V = vdock_runs.csv / vdock_trace, 선반 = sdock_runs.csv / sdock_trace (예전 기록에 이어서 쌓임)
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
from std_msgs.msg import Bool, String
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan

from dock_ctrl import CtrlParams, approach_cmd, final_cmd, steer, wrap
from dock_targets import pick_target

V_CAP = 0.04   # m/s 절대 상한
W_CAP = 0.6    # rad/s 절대 상한


class Dock(Node):
    def __init__(self, args, target):
        super().__init__(f'{target.prefix}_dock')
        self.args = args
        self.tg = target
        self.runs_csv = f'{target.prefix}_runs.csv'
        self.trace_dir = f'{target.prefix}_trace'
        self.vp = target.params(args, 'dock')
        self.c = CtrlParams(d_stop=args.d_stop / 100.0, d_gate=args.d_gate / 100.0, d_backoff=args.d_backoff / 100.0,
                            look=args.look / 100.0, k_w=args.k_w)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        # 라이다는 가장 최신 한 장만 (계산이 밀려도 옛 스캔이 쌓이지 않게, 2026-11-30)
        self.create_subscription(LaserScan, '/scan', self.on_scan,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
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
        self.proc_ms = 0.0             # 마지막 인식 계산 시간
        # 원격 모드
        self.req = 0                   # 시작 요청 번호
        self.active_run = None         # 지금(또는 마지막) 요청이 만든 run 번호
        self.enable_t = 0.0
        self.enable_on = False
        self.stop_until = 0.0          # 끝난 뒤 이 시각까지 정지 명령을 몇 번 더 보냄
        self.start_deadline = None     # 요청 후 대상이 보이길 기다리는 마감 시각 (한 장 놓쳐도 바로 FAIL 안 되게)
        self.need_false = False        # 하트비트가 끊겼으면 False 를 한 번 받아야 다음 요청을 받음 (끊겼다 다시 오는 True 를 새 요청으로 오인하지 않게)
        if args.remote:
            self.create_subscription(Bool, '/dock/enable', self.on_enable, 10)
            self.status_pub = self.create_publisher(String, '/dock/status', 10)

    # ---------- 원격 모드 ----------
    def on_enable(self, m):
        now = time.time()
        if m.data:
            if self.need_false:            # 끊긴 하트비트가 다시 온 것 → 새 요청 아님
                return
            if not self.enable_on:         # 꺼짐 → 켜짐: 새 도킹 요청
                self.enable_on = True
                self.req += 1
                if self.state in ('IDLE', 'DONE', 'FAIL'):
                    self.state, self.msg = 'WAIT', '대상 찾는 중'
                    self.start_deadline = now + 1.0
            self.enable_t = now
        else:
            self.enable_on = False
            self.need_false = False
            if self.state == 'WAIT':
                self.state, self.msg, self.start_deadline = 'FAIL', '중지 요청', None
            elif self.state not in ('IDLE', 'DONE', 'FAIL'):
                self.finish('FAIL', '중지 요청')

    def remote_tick(self, now):
        if self.state == 'WAIT':
            if self.est is not None and now - self.t_seen < 0.3:
                self.start_deadline = None
                self.start()
            elif now > self.start_deadline:
                self.start_deadline = None
                self.state, self.msg = 'FAIL', f'{self.tg.name} 안 보여서 시작 못 함 (1초)'
        if self.enable_on and now - self.enable_t > 1.0:
            self.enable_on = False
            self.need_false = True
            if self.state == 'WAIT':
                self.state, self.msg, self.start_deadline = 'FAIL', '하트비트 끊김', None
            elif self.state not in ('IDLE', 'DONE', 'FAIL'):
                self.finish('FAIL', '하트비트 끊김')
        e = self.est
        est = (f'dist={e[0] * 100:.1f} lat={e[1] * 100:+.1f} yaw={math.degrees(e[2]):+.1f}'
               if e is not None and now - self.t_seen < 0.6 else 'dist=- lat=- yaw=-')
        run = self.active_run if self.active_run is not None else '-'
        self.status_pub.publish(String(data=f'{self.state} req={self.req} run={run} {est} | {self.msg}'))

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
        # 도킹 중에는 직전에 고른 대상 근처만 봄 (이웃 선반으로 목표가 바뀌지 않게) — 선반만
        running = self.state not in ('IDLE', 'DONE', 'FAIL', 'WAIT')
        prev = self.res.apex if (self.tg.track and running and self.res is not None
                                 and now - self.t_seen < 0.6) else None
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
        t_det = time.perf_counter()
        res, segs = self.tg.detect(rng, m.angle_min, m.angle_increment, self.vp, prev_apex=prev)
        self.proc_ms = (time.perf_counter() - t_det) * 1000.0
        self.res, self.segs = res, segs
        if res:
            yaw = wrap(res.yaw_err - math.radians(self.args.yaw_bias))
            # lat_bias: 로봇 몸체가 대상 가운데에 있을 때 라이다가 읽는 lat (라이다가 몸체 중심에서 벗어난 만큼)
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
        self.stop_until = time.time() + 0.3
        if self.run_info is not None:
            e = self.est or (float('nan'),) * 3
            dur = time.time() - self.run_info['t0']
            row = [self.run_no, time.strftime('%H:%M:%S'), 'dry' if self.args.dry_run else 'live',
                   *[f'{v:.2f}' for v in self.run_info['start']], state, msg,
                   f'{e[0] * 100:.2f}', f'{e[1] * 100:.2f}', f'{math.degrees(e[2]):.2f}',
                   f'{dur:.1f}', self.retry]
            new = not os.path.exists(self.runs_csv)
            with open(self.runs_csv, 'a', newline='') as f:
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
            self.msg = f'{self.tg.name}{"가" if self.tg.key == "v" else "이"} 안 보여서 시작 못 함'
            print('  ' + self.msg)
            return
        d, l, y = self.est
        self.active_run = self.run_no
        self.run_info = {'t0': time.time(), 'start': (d * 100, l * 100, math.degrees(y))}
        self.retry = 0
        self.final_start = None
        os.makedirs(self.trace_dir, exist_ok=True)
        f = open(f'{self.trace_dir}/run_{self.run_no:02d}.csv', 'w', newline='')
        w = csv.writer(f)
        w.writerow(['t', 'state', 'det', 'dist', 'lat', 'yaw_deg', 'cmd_v', 'cmd_w', 'odom_x', 'odom_y', 'proc_ms'])
        self.trace = (f, w)
        self.state = 'APPROACH'
        self.msg = ''
        print(f'  [run {self.run_no:02d}] 시작: dist {d * 100:.1f}cm  lat {l * 100:+.1f}cm  yaw {math.degrees(y):+.1f}°'
              f'{"  (DRY RUN)" if self.args.dry_run else ""}')

    def step(self, now):
        c = self.c
        if self.state in ('IDLE', 'DONE', 'FAIL', 'WAIT'):
            self.cmd = (0.0, 0.0)
            return
        if now - self.run_info['t0'] > self.args.max_time:
            return self.finish('FAIL', '시간 초과')
        lost = now - self.t_seen > 0.6
        if lost:
            return self.finish('FAIL', f'{self.state} 중 {self.tg.name} 놓침')
        d, l, y = self.est
        v = w = 0.0   # v = 가상 전진(실제 후진) 속도

        if self.state == 'APPROACH':
            e = steer(d, l, y, c)
            if abs(math.degrees(e)) > c.rot_first_deg and d > c.d_gate:
                self.state = 'ROTATE'
            elif d < c.d_gate:
                if abs(l) > c.gate_lat or abs(math.degrees(y)) > c.gate_yaw_deg:
                    if self.retry >= c.max_retry:
                        return self.finish('FAIL', f'{self.tg.gate_fail} (lat {l * 100:+.1f}, yaw {math.degrees(y):+.1f})')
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
                v = -0.03                      # 실제로는 앞으로(대상에서 멀어짐)
                w = 0.0

        if self.state == 'FINAL':
            if d <= c.d_stop:
                return self.finish('DONE', f'거리 {d * 100:.1f}cm 도착')
            moved = self.moved_recent(0.8)
            if (self.final_start is not None and self.odom is not None and
                    math.hypot(self.odom[0] - self.final_start[0], self.odom[1] - self.final_start[1]) > 0.03
                    and moved is not None and moved < 0.003):
                return self.finish('DONE', '접촉(멈춤 감지)')
            final_max = self.tg.final_max if self.tg.final_max is not None else (c.d_gate - c.d_stop) + 0.05
            if (self.final_start is not None and self.odom is not None and
                    math.hypot(self.odom[0] - self.final_start[0], self.odom[1] - self.final_start[1]) > final_max):
                return self.finish('FAIL', 'FINAL 최대 거리 초과')
            v, w = final_cmd(d, l, y, c)

        lin = max(-V_CAP, min(V_CAP, -v))      # 가상 전진 = 실제 후진
        ang = max(-W_CAP, min(W_CAP, w))
        self.cmd = (lin, ang)
        if self.trace:
            o = self.odom or (float('nan'), float('nan'))
            self.trace[1].writerow([f'{now:.3f}', self.state, int(self.res is not None), f'{d:.4f}', f'{l:.4f}',
                                    f'{math.degrees(y):.2f}', f'{lin:.3f}', f'{ang:.3f}', f'{o[0]:.4f}', f'{o[1]:.4f}',
                                    f'{self.proc_ms:.1f}'])

    def send(self, lin, ang):
        t = Twist()
        if not self.args.dry_run:
            t.linear.x = float(lin)
            t.angular.z = float(ang)
        self.pub.publish(t)

    def tick(self):
        """20Hz: 명령 보내기 + 라이다 끊김 감시"""
        now = time.time()
        if self.state not in ('IDLE', 'DONE', 'FAIL', 'WAIT') and now - self.t_scan > self.args.scan_timeout:
            self.finish('FAIL', f'/scan 끊김 ({now - self.t_scan:.2f}s, 마지막 계산 {self.proc_ms:.0f}ms)')
        if self.args.remote:
            self.remote_tick(now)
            # 대기 중에는 아무것도 안 보냄 (Nav2·비전 명령을 덮어쓰지 않게). 끝난 직후 0.3초만 정지 명령
            if self.state not in ('IDLE', 'DONE', 'FAIL', 'WAIT') or now < self.stop_until:
                self.send(*self.cmd)
            return
        self.send(*self.cmd)

    def next_run_no(self):
        if not os.path.exists(self.runs_csv):
            return 1
        with open(self.runs_csv) as f:
            rows = list(csv.reader(f))
        try:
            return int(rows[-1][0]) + 1
        except (ValueError, IndexError):
            return 1


def build_args(argv=None, default_target=None):
    tg = pick_target(argv, default_target)
    d = tg.dock
    ap = argparse.ArgumentParser(description=f'후면 도킹 — 대상: {tg.name}')
    ap.add_argument('--target', choices=['v', 'shelf', 'charger'], default=tg.key, help='도킹 대상')
    ap.add_argument('--dry-run', action='store_true', help='계산만, 로봇은 정지 명령만 받음')
    ap.add_argument('--offset', type=float, default=0.0, help='라이다 각도 보정 (후면 주차 = 0)')
    ap.add_argument('--yaw-bias', type=float, default=2.9, help='측정 yaw에서 뺄 값(도). 라이다 장착 치우침 약 +2.9°')
    ap.add_argument('--max-time', type=float, default=60.0)
    ap.add_argument('--scan-timeout', type=float, default=0.4,
                    help='도킹 중 /scan 이 이 시간(초) 넘게 안 오면 FAIL. Gazebo 는 1.0 권장 (계산·시뮬 속도 흔들림)')
    ap.add_argument('--remote', action='store_true', help='오케스트레이터용: /dock/enable 하트비트로 시작, /dock/status 발행, 창 없음')
    ap.add_argument('--d-stop', type=float, default=d['d_stop'], help='대상까지 거리(cm)가 이 값 이하면 정지')
    ap.add_argument('--d-gate', type=float, default=d['d_gate'], help='이 거리(cm)에서 정렬 검사 후 FINAL')
    ap.add_argument('--d-backoff', type=float, default=d['d_backoff'], help='게이트 실패 시 이 거리(cm)까지 빠져나옴')
    ap.add_argument('--look', type=float, default=d['look'],
                    help='접근 때 축 위 몇 cm 앞을 겨냥할지 (작을수록 옆 오차를 급하게 꺾어 휘청임)')
    ap.add_argument('--k-w', type=float, default=d['k_w'], help='접근 때 방향 오차 → 회전 이득')
    ap.add_argument('--lat-bias', type=float, default=d['lat_bias'],
                    help='로봇 몸체가 대상 가운데일 때 라이다가 읽는 lat(cm). 도킹은 lat이 이 값이 되도록 맞춤')
    ap.add_argument('--stack', type=int, default=d['stack'], help='정지 상태에서 겹칠 스캔 수 (처음 인식용, 1 = 겹치지 않음)')
    ap.add_argument('--run-stack', type=int, default=d['run_stack'], help='움직이는 중 겹칠 스캔 수 (3은 회전 지연으로 휘청임)')
    tg.add_args(ap)
    return tg, ap.parse_args(argv)


def main(argv=None, default_target=None):
    tg, args = build_args(argv, default_target)

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Dock(args, tg)
    last_tick = 0.0
    if args.remote:
        print(f'  원격 모드: /dock/enable 하트비트를 기다림 (대상 {tg.name}){"  [DRY RUN]" if args.dry_run else ""}')
    try:
        while args.remote:
            rclpy.spin_once(node, timeout_sec=0.01)
            for _ in range(20):            # 쌓인 메시지(하트비트 등)를 먼저 다 처리한 뒤 감시 판단
                rclpy.spin_once(node, timeout_sec=0.0)
            now = time.time()
            if now - last_tick >= 0.05:
                last_tick = now
                node.tick()
        while True:
            rclpy.spin_once(node, timeout_sec=0.01)
            now = time.time()
            if now - last_tick >= 0.05:
                last_tick = now
                node.tick()
            if node.scan is not None:
                rng, amin, inc = node.scan
                img = tg.draw(rng, amin, inc, node.res, node.segs, node.vp, '', S=700, view=1.0)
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
            cv2.imshow(f'{tg.prefix}_dock', img)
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
            if not args.remote:
                cv2.destroyAllWindows()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
