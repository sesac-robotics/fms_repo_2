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
  (--corridor) TURN90 대상 앞면과 나란히 → SLIDE 복도 따라 앞뒤로 칸 정면 맞춤 → ROTATE → 정렬 검사 → FINAL
              돌기 전 회전 여유가 1.5cm 안 되면 SHIFT (앞뒤로 최대 5cm 옮겨 여유가 가장 큰 곳에서 회전)
  LANE_T1 → LANE_GO → LANE_T2 (12-11, --lane-max): 통로와 나란히 선 채로 어디서 돌아도 여유가 1.2cm 안 되면
              칸에서 비켜섬 — 20° 틀어 통로를 따라 비스듬히 가서 칸에서 몇 cm 멀어진 뒤 다시 나란히 → SLIDE → ROTATE
              (lane_plan.py. 지도·AMCL 이 칸막이를 몇 cm 틀리게 알아도 라이다로 돌 자리를 만듦)
              틀 각도는 회전 여유가 되는 한 크게(--lane-angle 45° ~ 20°) → 통로를 따라 가는 거리를 칸 반 폭 안으로
  추적 지키기 (12-11 --track-jump · --track-map): 도킹 중 칸 위치가 한 프레임에 6cm 넘게 튀거나 지도 칸 위치에서
              9cm 넘게 떨어진 인식은 버림 (mate5 2-2 run 7: 비켜선 뒤 한 프레임 오인식 → 옆 칸 2-1 에 도킹)
  OUT → TURN90 → DONE (12-11 칸에서 나오기, /dock/bay '<칸>@out' 또는 '<칸>@out:<지도 방향°>'):
              곧게 앞으로 꼬리가 칸 입구를 3cm 넘을 때까지 → 통로 방향으로 제자리 90° (돌기 전 계획·SHIFT·감시 그대로) → DONE
  DONE / FAIL

원격 모드 (--remote, 2026-11-30 추가 — 오케스트레이터용, 창 없음):
  /dock/enable (Bool) 하트비트: False→True 로 바뀔 때 도킹 시작 요청(req 번호 +1) → WAIT(최대 1초 대상 찾기) → APPROACH…
     True 가 1초 끊기면 FAIL(하트비트 끊김) — 그 뒤엔 False 를 한 번 받아야 다음 요청을 받음. False 를 받으면 FAIL(중지 요청)
  Gazebo: --scan-timeout 1.0 --yaw-bias 0
  /dock/status (String, 10Hz): "<상태> req=<번호> run=<번호> dist=.. lat=.. yaw=.. | <메시지>"
  /cmd_vel 은 도킹 중에만 보냄 (대기 중 0 을 계속 보내면 Nav2·비전 주행 명령을 덮어씀)
    python3 dock.py --target charger --remote

지정 칸 (--bay-id, 2026-12-09): 지도(bays.yaml)의 칸 이름으로 '그 칸'에만 도킹 (bay_map.py)
    python3 dock.py --target bay --bay-id S4 --ns mate4 --corridor 40
  정지 상태에서 TF(map → 라이다)로 칸 입구 위치를 라이다 좌표로 바꿔, 그 ±--hint-max(7cm) 안 + 열린 방향이 맞는 칸만 고름.
  그 칸이 차 있으면 다른 칸으로 가지 않고 시작 못 함/FAIL ('S4 사용 중: …'). 출발 뒤엔 라이다로만 따라감.
  --ns mate4: /mate4/scan · /mate4/odom · /mate4/cmd_vel · /mate4/tf (원격 모드 /mate4/dock/enable·status) 사용

기록: <대상>_runs.csv (회차별 요약), <대상>_trace/run_XX.csv (프레임별)
      V = vdock_runs.csv / vdock_trace, 선반 = sdock_runs.csv / sdock_trace (예전 기록에 이어서 쌓임)
"""
import argparse
import csv
import math
import os
import time
import traceback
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

from dock_ctrl import CtrlParams, approach_cmd, final_cmd, steer, wrap, aligned_only_guard
import lane_plan


def stack_min(hist):
    """스캔 여러 장을 각도별 최솟값으로 겹침. 빔 수가 조금 다른 스캔이 섞여 있으면 가장 짧은 길이에 맞춤 (12-04)"""
    n = min(len(h) for h in hist)
    return np.min(np.stack([h[:n] for h in hist]), axis=0)
from dock_targets import TARGETS, pick_target
from bay_map import BayHint, map_result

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
                            look=args.look / 100.0, k_w=args.k_w,
                            gate_lat=args.gate_lat / 100.0, gate_yaw_deg=args.gate_yaw)
        # 복도 모드 (2026-12-03): 대상 앞 공간이 좁으면 빠져나올 거리·정렬 검사 거리를 복도 안으로 제한
        self.corr = args.corridor > 0
        self.front_len = args.front_len / 100.0
        self.rear_len = args.rear_len / 100.0
        # 실제 회전 중심(바퀴 축)은 라이다보다 rot_off 만큼 로봇 앞쪽 (12-03 실주행 run 9·11·12 에서 1.3~1.9cm)
        self.rot_off = args.rot_offset / 100.0
        # 제자리 회전 때 회전 중심에서 가장 멀리 나가는 곳: 바구니 끝 모서리(바구니 폭 8cm) / 몸체 앞 모서리(폭 11cm)
        self.rot_r_rear = math.hypot(self.rear_len + self.rot_off, 0.04)
        self.rot_r_front = math.hypot(max(0.0, self.front_len - self.rot_off), 0.055)
        self.rot_r = max(self.rot_r_rear, self.rot_r_front)
        if self.corr:
            maxd = (args.corridor - args.front_len - 3.0) / 100.0   # 라이다–대상 앞면 최대 (로봇 앞이 맞은편 벽 3cm 앞)
            self.c.d_backoff = min(self.c.d_backoff, maxd)
            self.c.d_gate = min(self.c.d_gate, maxd - 0.05)
            print(f'  복도 {args.corridor:.0f}cm: 빠져나옴 ≤ {self.c.d_backoff * 100:.1f}cm, 정렬 검사 {self.c.d_gate * 100:.1f}cm, '
                  f'회전 반지름 {self.rot_r * 100:.1f}cm (회전 중심 = 라이다 앞 {args.rot_offset:.1f}cm, 로봇 앞 {args.front_len:.1f} / 바구니 끝 {args.rear_len:.1f}cm)')
        self.slid = False              # 이번 도킹에서 복도 따라 옆 맞추기를 했는지
        self.turn_target = 0.0
        self.rot_planned = False       # 이번 회전 전에 도는 방향·앞뒤 위치 조정을 정했는지
        self.rot_sign = None           # 복도: 이번 회전에서 w 부호 (+ = 반시계)
        self.shift_back, self.shift_len, self.shift_start = 'ROTATE', 0.0, None
        self.coast_n = 0               # 추정 후보(옆판 안 보임)를 연속으로 쓴 횟수
        self.t_prev_scan = 0.0
        pre = f'/{args.ns}' if args.ns else ''      # 로봇 이름표 (mate4 → /mate4/scan …, 12-09)
        self.pub = self.create_publisher(Twist, f'{pre}/cmd_vel', 10)
        # 라이다는 가장 최신 한 장만 (계산이 밀려도 옛 스캔이 쌓이지 않게, 2026-11-30)
        self.create_subscription(LaserScan, f'{pre}/scan', self.on_scan,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(Odometry, f'{pre}/odom', self.on_odom, qos_profile_sensor_data)
        # 지정 칸 (--bay-id, 12-09): 지도 칸 좌표 + TF → 라이다 좌표의 그 칸
        # 원격 모드 + 칸(bay): 지정 칸은 요청마다 /dock/bay 로 받음 (오케스트레이터 dock 구간 bay, 12-09)
        self.bay = (BayHint(self, args.bays, args.bay_id, args.ns, args.map_frame)
                    if (args.bay_id or (args.remote and target.key == 'bay')) else None)
        self.bay_bad = ''              # 받은 칸 이름이 bays.yaml 에 없으면 그 이름
        self.bay_raw = ''              # /dock/bay 로 받은 그대로 ('2-2', '2-2@out', '2-2@out:90')
        self.out_req, self.out_prefer = False, None   # 다음 요청이 칸에서 나오기인지, 나온 뒤 바랄 지도 방향(rad)
        self.undock = False            # 지금 도킹이 나오기인지
        self.track = None              # 도킹 중 따라가는 칸 입구 가운데 (라이다 좌표, 움직임만큼 옮겨 둠)
        self.n_rej = {'jump': 0, 'map': 0}
        # 옆 칸 로봇 (12-15): 이웃 칸 입구 밖으로 점이 찍히면 '로봇이 서 있음' 으로 보고 몸 크기 상자를 막힌 곳으로 넣음
        self.nb_occ = {}               # 칸 이름 → 처음 본 점 수 (이번 도킹 동안 유지: 몸이 가려도 있다고 봄)
        self.nb_box = None             # 상자 테두리 점 (인식 좌표 = 라이다 + offset), body_points 에 더함
        self.rot_hold = None           # (시각, yaw) 회전 명령인데 안 돌고 있는지 (막힘) 보는 기준
        self.hint = None               # 지정 칸 (입구 x, y, 열린 방향 x, y) 라이다(dock) 좌표, 정지 상태에서만
        self.blocked = None            # 지정 칸 자리는 찾았는데 차 있으면 그 이유
        self.hidden = None             # 지정 칸 자리는 찾았는데 뒤판이 덜 보이면 (점 수·폭)
        self.t_lidar = 0.0             # 라이다로 대상을 마지막으로 잡은 시각 (지도 대신 쓰기는 0.4초 넘게 못 잡을 때만)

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
        self.hist_key = None
        self.meas, self.t_meas = None, 0.0    # 마지막 측정 (평활 전). 회전 감시는 이걸로 (평활 est 는 돌 때 몇 도 늦음)
        self.was_running = False
        self.run_no = self.next_run_no()
        self.trace = None
        self.run_info = None
        self.retry = 0
        self.final_start = None
        self.recentered = False        # 복도와 나란한 채로 돌 여유가 없어 선반을 등지고(맞은편 보고) 다시 했는지
        self.turn_then_rotate = False
        # 칸에서 비켜서기 (12-11): 이번 도킹에서 했는지 / 계획 / 목표 방향 / 출발 위치 / 못 한 이유
        self.laned, self.lane, self.lane_t1, self.lane_start, self.lane_why = False, None, 0.0, None, ''
        self.lane_y0 = 0.0
        self.lane_geo = lane_plan.Geo(rot_off=self.rot_off, front_len=self.front_len, rear_len=self.rear_len)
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
            tp = f'{pre}/{args.topic}'                # 12-14: 도킹 노드 두 개 (칸 = dock, 충전 V = cdock)
            self.create_subscription(Bool, f'{tp}/enable', self.on_enable, 10)
            self.status_pub = self.create_publisher(String, f'{tp}/status', 10)
            if self.bay is not None:
                self.create_subscription(String, f'{tp}/bay', self.on_bay, 10)

    # ---------- 원격 모드 ----------
    def on_bay(self, m):
        """지정 칸 이름 (오케스트레이터가 요청 전에·요청 중에 계속 보냄). 도킹 중엔 안 바꿈"""
        raw = m.data.strip()
        if raw == self.bay_raw or self.state not in ('IDLE', 'DONE', 'FAIL', 'WAIT'):
            return
        # '<칸>@out[:<지도 방향°>]' = 그 칸에서 나오기 (12-11)
        name, _, mode = raw.partition('@')
        self.out_req, self.out_prefer = False, None
        if mode.startswith('out'):
            self.out_req = True
            _, _, deg = mode.partition(':')
            try:
                self.out_prefer = math.radians(float(deg)) if deg else None
            except ValueError:
                self.out_prefer = None
        self.bay_raw = raw
        if name == (self.bay.bay_id or '') and self.bay.entry is not None:
            self.bay_bad = ''
            return
        if not self.bay.set_bay(name):
            # 없는 이름 → 앞 칸으로도 가지 않게 칸을 비움 (요청이 와도 '칸 이름 못 받음'으로 시작 안 함)
            self.bay_bad = name
            self.bay.bay_id, self.bay.entry = None, None
            self.res, self.est, self.meas, self.t_seen, self.hint = None, None, None, 0.0, None
            return
        self.bay_bad = ''
        # 앞 칸 기준으로 잡은 결과로 시작하지 않게 지움 (다음 스캔부터 새 칸으로 다시 찾음)
        self.res, self.est, self.meas, self.t_seen, self.hint = None, None, None, 0.0, None
        print(f'  지정 칸 → {name}: 입구 ({self.bay.entry[0]:.3f}, {self.bay.entry[1]:.3f}) m, '
              f'열린 방향 {math.degrees(self.bay.entry[2]):+.1f}°')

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
                    self.start_deadline = now + self.args.start_wait
                    if self.args.idle_skip:
                        # 대기 중엔 인식을 안 했고, 겹쳐 둔 스캔은 로봇이 움직이던 때 것일 수 있음 → 지금부터 새로 (12-14)
                        self.hist.clear()
                        self.res, self.est, self.meas, self.t_seen = None, None, None, 0.0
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
                self.state, self.msg = 'FAIL', self.not_seen_msg() + f' ({self.args.start_wait:.0f}초)'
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
        bay = ''
        if self.bay is not None:
            bay = f' bay={("!" + self.bay_bad) if self.bay_bad else (self.bay_raw or self.bay.bay_id or "-")}'   # ! = bays.yaml 에 없는 이름
        self.status_pub.publish(String(data=f'{self.state} req={self.req} run={run}{bay} {est} | {self.msg}'))

    # ---------- 입력 ----------
    def on_odom(self, m):
        p = m.pose.pose.position
        self.odom = (p.x, p.y)
        now = time.time()
        self.odom_hist.append((now, p.x, p.y))
        while self.odom_hist and now - self.odom_hist[0][0] > 2.0:
            self.odom_hist.popleft()

    def on_scan(self, m):
        """예상 못 한 오류가 나도 프로그램이 죽지 않게: 정지 명령 + FAIL 로 끝내고 계속 대기 (12-04 run 24·29 뒤 멈춤)"""
        try:
            self._on_scan(m)
        except Exception as e:
            traceback.print_exc()
            self.cmd = (0.0, 0.0)
            try:
                self.send(0.0, 0.0)
            except Exception:
                pass
            if self.state not in ('IDLE', 'DONE', 'FAIL', 'WAIT'):
                try:
                    self.finish('FAIL', f'내부 오류 {type(e).__name__}: {e}'[:120])
                except Exception:
                    self.state = 'FAIL'
            self.hist.clear()

    def _on_scan(self, m):
        now = time.time()
        self.t_scan = now
        self.scan = (list(m.ranges), m.angle_min, m.angle_increment)
        # 도킹 중에는 직전에 고른 대상 근처만 봄 (이웃 선반으로 목표가 바뀌지 않게) — 선반만
        running = self.state not in ('IDLE', 'DONE', 'FAIL', 'WAIT')
        # 12-11: 마지막으로 받아들인 칸 위치(track)를 움직임만큼 옮겨 가며 따라감 (한 프레임 버려도 기준을 잃지 않게)
        if not (self.tg.track and running and self.track is not None and now - self.t_seen < 0.6):
            self.track = None
        prev = self.track
        if prev is not None and self.args.search == 'all':
            dt = min(0.3, max(0.0, now - self.t_prev_scan))
            lin, ang = self.cmd
            # 로봇이 lin 만큼 앞으로(라이다 −x) 가면 대상은 라이다 좌표에서 +x 로, ang 만큼 돌면 회전 중심(라이다 −x 쪽 rot_off)을
            # 중심으로 −ang 만큼 돌아 보임
            px_, py_ = prev[0] + lin * dt + self.rot_off, prev[1]
            ca, sa = math.cos(-ang * dt), math.sin(-ang * dt)
            prev = (ca * px_ - sa * py_ - self.rot_off, sa * px_ + ca * py_)
            self.track = prev
        self.t_prev_scan = now
        rng = np.asarray(m.ranges, dtype=np.float64)
        rng = np.where(np.isfinite(rng), rng, np.inf)
        # 라이다가 가끔 빔 수가 다른 스캔을 보냄 (12-04 run 29 뒤 np.stack ValueError 로 종료).
        # 시작 각·간격이 같으면 같은 번호 = 같은 각도라 짧은 쪽에 맞춰 겹치고, 시작 각·간격이 바뀌면 지난 스캔 버림
        key = (round(float(m.angle_min), 6), round(float(m.angle_increment), 8))
        if key != self.hist_key:
            self.hist.clear()
            self.hist_key = key
        if running:
            # 움직이는 중: 최근 몇 장만 겹침. 후진할 때는 뒤판이 점점 가까워져 최솟값 = 가장 최근 값이라 치우침이 거의 없음
            if not self.was_running:
                self.hist.clear()
            self.hist.append(rng)
            while len(self.hist) > max(1, self.args.run_stack):
                self.hist.popleft()
            rng = stack_min(self.hist)
        else:
            # 정지 상태(시작 전·끝난 뒤): 최근 N개 스캔을 각도별 최솟값으로 겹침
            # → 열린 선반의 얇은 옆판 모서리가 멀리서도 잡힘 (실측: 80cm에서 1장 0/30 → 10장 16/21)
            if self.was_running:
                self.hist.clear()
            self.hist.append(rng)
            rng = stack_min(self.hist)
        self.was_running = running
        if (self.args.idle_skip and not running and self.state != 'WAIT'
                and not (self.args.remote and self.enable_on)):
            # 대기 중엔 인식 안 함 (도킹 노드 두 개가 라이다마다 계산하지 않게, 12-14). 요청이 오면 WAIT 에서 시작
            self.res, self.segs = None, []
            self.step(now)
            return
        t_det = time.perf_counter()
        kw = {}
        if self.bay is not None:
            # 정지 상태: 스캔마다 지도 칸 위치를 라이다 좌표로 (로봇을 옮기면 바로 따라 바뀜). 도킹 중엔 prev 로 따라감
            self.hint = None if running else self.bay.hint(m.header.frame_id, self.args.offset)
            from_map = running and self.res is not None and self.res.corner_src == 'M'
            if from_map:
                # 지금까지 지도 위치로 왔으면 라이다 칸도 '직전 위치 10cm 안'이 아니라 지도 칸 규칙(±hint-max·열린 방향)으로 고름
                # (지도 오차 5cm + 직전 10cm 면 옆 칸(14.75cm)을 잡을 수 있음, 시뮬 12-09)
                prev = None
                self.hint = self.bay.hint(m.header.frame_id, self.args.offset)
            if not running or from_map:
                info = {}
                kw = dict(hint=self.hint, hint_max=self.args.hint_max / 100.0, info=info, relax=True)
            else:
                kw = dict(relax=True)         # 도킹 중 추적도 뒤판이 덜 보여도 (12-09)
        if self.bay is not None and (not running or prev is None) and self.hint is None:
            res, segs = None, []           # 지도 위치를 모르면 '가장 가까운 칸' 으로 대신하지 않음
        else:
            res, segs = self.tg.detect(rng, m.angle_min, m.angle_increment, self.vp, prev_apex=prev,
                                       search=self.args.search, **kw)
        if self.bay is not None and not running:
            self.blocked = kw['info'].get('blocked') if (kw and res is None) else None
            self.hidden = kw['info'].get('hidden') if (kw and res is None) else None
            if self.out_req:
                # 나오기: 칸 안의 물체 = 로봇 자신 → '사용 중' 으로 보지 않음. 라이다로 칸이 안 잡히면 지도 위치로 시작 (12-11)
                self.blocked = self.hidden = None
        if res is not None and getattr(res, 'corner_src', '') == 'B0':
            # 옆판·가림막 없이 뒤판만으로 이어 간 추정 → 0.5초(5프레임)까지만 믿음
            self.coast_n += 1
            if self.coast_n > 5:
                res = None
        elif res is not None:
            self.coast_n = 0
        if res is not None:
            self.t_lidar = now
        if (res is None and self.bay is not None and self.args.map_fallback > 0 and self.state != 'FINAL'
                and not (not running and self.blocked) and (not running or now - self.t_lidar > 0.4)):
            # 지정 칸이 라이다로 안 잡히면 지도 위치(TF)로 대신 (12-09: 관제가 빈 칸만 보내니 '잘 안 보임'으로 멈추지 않게).
            # 칸 앞까지 오면 라이다가 잡아 그쪽으로 넘어감(추적은 직전 위치 10cm 안). 정렬 검사(FINAL 들어가기)는 라이다로만
            h = self.hint if not running else self.bay.hint(m.header.frame_id, self.args.offset)
            if h is not None and math.hypot(h[0], h[1]) < self.args.map_fallback / 100.0:
                res = map_result(h, self.vp.depth)
        if (running and res is not None and prev is not None and self.args.track_jump > 0
                and getattr(res, 'corner_src', '') != 'M'):          # 지도 위치(M)는 지정 칸 그 자체라 튐 검사 안 함
            j = math.hypot(res.apex[0] - prev[0], res.apex[1] - prev[1])
            if j > self.args.track_jump / 100.0:
                # 한 프레임에 칸이 튐 = 다른 물체·옆 칸을 잡은 것 → 버리고 기준(track)은 그대로 (12-11 mate5 run 7)
                self.n_rej['jump'] += 1
                res = None
        if (running and res is not None and self.bay is not None and self.args.track_map > 0
                and getattr(res, 'corner_src', '') != 'M'):
            h = self.bay.hint(m.header.frame_id, self.args.offset)
            if h is not None and math.hypot(res.apex[0] - h[0], res.apex[1] - h[1]) > self.args.track_map / 100.0:
                self.n_rej['map'] += 1                  # 지도 칸 위치에서 멀다 = 옆 칸
                res = None
        if res is not None and running:
            self.track = res.apex
        self.proc_ms = (time.perf_counter() - t_det) * 1000.0
        if running and res is None and self.res is not None:
            self.res, self.segs = self.res, segs        # 버린 프레임: 직전 결과 유지 (est·t_seen 은 안 바꿈 → 오래면 '놓침')
            self.step(now)
            return
        self.res, self.segs = res, segs
        self.nb_update(res)
        if res:
            yaw = wrap(res.yaw_err - math.radians(self.args.yaw_bias))
            # lat_bias: 로봇 몸체가 대상 가운데에 있을 때 라이다가 읽는 lat (라이다가 몸체 중심에서 벗어난 만큼)
            meas = (res.dist, res.lateral - self.args.lat_bias / 100.0, yaw)
            self.meas, self.t_meas = meas, now
            if self.est is None or now - self.t_seen > 0.5:
                self.est = meas
            else:
                a = 0.6
                est = [a * m_ + (1 - a) * e for m_, e in zip(meas, self.est)]
                if abs(meas[2] - self.est[2]) > math.pi:
                    # 대상이 앞쪽(yaw ≈ ±180°)일 때 −179°와 +179°를 그냥 평균하면 0° 가 됨 → 차이를 감아서 평균 (2026-12-03)
                    est[2] = wrap(self.est[2] + a * wrap(meas[2] - self.est[2]))
                self.est = tuple(est)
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
        if self.bay is not None and self.run_info is not None:
            msg = f'[{self.bay.bay_id}] {msg}'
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
            if state == 'FAIL' and self.scan is not None:
                # 왜 멈췄는지 나중에 볼 수 있게 마지막 스캔 저장 (scan_check 와 같은 형식, dock_offline 으로 열림)
                try:
                    os.makedirs(self.trace_dir, exist_ok=True)
                    rng_, a0, inc = self.scan
                    with open(f'{self.trace_dir}/run_{self.run_no:02d}_failscan.csv', 'w', newline='') as f:
                        w = csv.writer(f)
                        w.writerow(['frame', 'angle_deg', 'range_m'])
                        for i, r_ in enumerate(rng_):
                            w.writerow([0, f'{math.degrees(a0 + i * inc):.3f}', f'{r_:.4f}'])
                except Exception:
                    pass
            if self.n_rej['jump'] or self.n_rej['map']:
                print(f'  [run {self.run_no:02d}] 버린 인식: 튐 {self.n_rej["jump"]} · 지도 칸과 멂 {self.n_rej["map"]}')
            print(f'  [run {self.run_no:02d}] {state} ({msg})  끝: dist {e[0] * 100:.1f}cm  '
                  f'lat {e[1] * 100:+.1f}cm  yaw {math.degrees(e[2]):+.1f}°  {dur:.1f}s  재시도 {self.retry}')
            self.run_info = None
            if self.trace:
                self.trace[0].close()
                self.trace = None
            self.run_no += 1

    def not_seen_msg(self):
        if self.bay is not None:
            b = self.bay.bay_id
            if b is None:
                return '지정 칸 이름을 아직 못 받음 (/dock/bay)'
            if self.hint is None:
                return f'{b}: 로봇 위치 모름 — {self.bay.err}'
            if self.blocked:
                return f'{b} 사용 중: {self.blocked}'
            if self.hidden:
                return f'{b} 칸 뒤판이 덜 보임 ({self.hidden}) — 칸 정면 쪽에서 다시'
            return f'{b} 안 보임 (지도 위치 ±{self.args.hint_max:.0f}cm 안에 칸 없음)'
        return f'{self.tg.name}{"가" if self.tg.key == "v" else "이"} 안 보여서 시작 못 함'

    def save_scan(self, name):
        """지금 스캔을 trace 폴더에 (scan_check 형식, dock_offline 으로 열림)"""
        if self.scan is None:
            return None
        try:
            os.makedirs(self.trace_dir, exist_ok=True)
            path = f'{self.trace_dir}/{name}.csv'
            rng_, a0, inc = self.scan
            with open(path, 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow(['frame', 'angle_deg', 'range_m'])
                for i, r_ in enumerate(rng_):
                    w.writerow([0, f'{math.degrees(a0 + i * inc):.3f}', f'{r_:.4f}'])
            return path
        except Exception:
            return None

    def start(self):
        if self.est is None or time.time() - self.t_seen > 0.5:
            self.msg = self.not_seen_msg()
            if self.bay is not None:
                # 지정 칸을 못 잡아 시작 못 함 → 원인 볼 수 있게 스캔과 지도 위치 저장 (12-09)
                p = self.save_scan(f'nostart_{self.bay.bay_id}_{time.strftime("%H%M%S")}')
                rb = self.bay.robot
                if p:
                    self.msg += f'  [스캔 {p}' + (f', 라이다 지도 위치 {rb[0]:.3f} {rb[1]:.3f} {math.degrees(rb[2]):+.1f}°]' if rb else ']')
            print('  ' + self.msg)
            return
        d, l, y = self.est
        self.active_run = self.run_no
        self.run_info = {'t0': time.time(), 'start': (d * 100, l * 100, math.degrees(y))}
        self.retry = 0
        self.final_start = None
        self.slid = False
        self.recentered = False
        self.turn_then_rotate = False
        self.rot_planned = False
        self.rot_sign = None
        self.coast_n = 0
        self.laned, self.lane, self.lane_start, self.lane_why = False, None, None, ''
        self.track = self.res.apex if self.res is not None else None
        self.n_rej = {'jump': 0, 'map': 0}
        self.nb_occ, self.rot_hold = {}, None
        self.undock = self.out_req
        self.out_req = False
        os.makedirs(self.trace_dir, exist_ok=True)
        f = open(f'{self.trace_dir}/run_{self.run_no:02d}.csv', 'w', newline='')
        w = csv.writer(f)
        w.writerow(['t', 'state', 'det', 'dist', 'lat', 'yaw_deg', 'cmd_v', 'cmd_w', 'odom_x', 'odom_y', 'proc_ms'])
        self.trace = (f, w)
        self.state = 'OUT' if self.undock else 'APPROACH'
        self.msg = ''
        if self.bay is not None:
            print(f'  [run {self.run_no:02d}] 지정 칸 {self.bay.bay_id}')
        print(f'  [run {self.run_no:02d}] 시작: dist {d * 100:.1f}cm  lat {l * 100:+.1f}cm  yaw {math.degrees(y):+.1f}°'
              f'{"  (DRY RUN)" if self.args.dry_run else ""}')

    def step(self, now):
        c = self.c
        if self.state in ('IDLE', 'DONE', 'FAIL', 'WAIT'):
            self.cmd = (0.0, 0.0)
            return
        if getattr(self.args, 'aligned_only', False):
            why = aligned_only_guard(self.state)
            if why:
                return self.finish('FAIL', why)
        if now - self.run_info['t0'] > self.args.max_time:
            return self.finish('FAIL', '시간 초과')
        lost = now - self.t_seen > 0.6
        if lost:
            return self.finish('FAIL', f'{self.state} 중 {self.tg.name} 놓침')
        d, l, y = self.est
        v = w = 0.0   # v = 가상 전진(실제 후진) 속도
        # 회전 중심 기준 옆 오차: 라이다가 회전 중심에서 rot_off 떨어져 있어 옆으로 서 있으면 lat 이 rot_off·sin(yaw) 만큼 달리 보임
        # → 돌고 난 뒤(yaw 0) 의 lat 을 미리 계산 (12-03 run 12: 옆에서 −0.3 → 돌고 나서 +1.2cm)
        lc = l - self.rot_off * math.sin(y)

        if (self.state == 'APPROACH' and self.corr and not self.slid
                and abs(lc) > self.args.slide_tol / 100.0 and d > c.d_stop + 0.05):
            # 복도: 옆 오차를 후진하며 고칠 거리가 없음 → 대상 앞면과 나란히 서서 복도를 따라 앞뒤로 움직여 먼저 맞춤
            if abs(math.sin(y)) >= math.sin(math.radians(60)):
                self.state = 'SLIDE'
            else:
                self.state = 'TURN90'
            self.turn_target = math.copysign(math.pi / 2, y if abs(y) > 1e-6 else 1.0)

        if self.state not in ('ROTATE', 'TURN90', 'SHIFT'):
            self.rot_planned = False
            self.rot_sign = None
        if self.state == 'SHIFT':
            moved = math.hypot(self.odom[0] - self.shift_start[0], self.odom[1] - self.shift_start[1])
            if moved >= abs(self.shift_len) - 0.001:
                self.state = self.shift_back

        if self.state == 'OUT':
            # 칸에서 나오기: 방향(yaw 0 = 칸 축과 나란히) 유지하며 앞으로, 꼬리가 칸 입구를 3cm 넘으면 통로 방향으로 돌기
            if d >= self.rear_len + 0.03:
                self.state = 'TURN90'
                self.turn_target = self.out_turn_target(y)
                self.rot_planned = False
                self.rot_sign = None
                print(f'  [run {self.run_no:02d}] 칸에서 나옴 (dist {d * 100:.1f}cm) → 통로 방향 {math.degrees(self.turn_target):+.0f}°')
            else:
                v = -0.02                        # v = 가상 전진(실제 후진) → 실제 앞으로
                w = max(-0.3, min(0.3, 1.0 * wrap(y)))

        if self.state == 'TURN90':
            self.plan_rotation()
        if self.state == 'TURN90':
            r = self.rot_remaining()
            if r < math.radians(4.0) or r > 2 * math.pi - math.radians(8.0):
                self.rot_sign = None
                if self.undock:
                    return self.finish('DONE', f'칸에서 나와 통로 방향으로 섬 (yaw {math.degrees(y):+.0f}°)')
                if self.turn_then_rotate:            # 선반을 마주보고 섰음 → 앞뒤 위치 조정 후 대상 쪽으로 반 바퀴
                    self.turn_then_rotate = False
                    self.rot_planned = False
                    self.state = 'ROTATE'
                    self.plan_rotation()
                else:
                    self.rot_planned = False         # 12-04 run 24: SLIDE 가 바로 끝나 같은 틱에 ROTATE 로 가면 계획 없이 돌다 멈춤
                    self.state = 'SLIDE'
            else:
                w = self.rot_sign * max(0.15, min(c.w_max, 1.5 * r))

        if self.state == 'SLIDE':
            # 앞으로 ds 가면 lat 이 (−sin y)·ds 만큼 변함 → 돌고 난 뒤 lat(lc) → 0 이 되도록 앞/뒤로. 방향은 앞면과 나란히 유지
            if abs(lc) < self.args.slide_tol / 200.0:
                self.slid = True
                self.rot_planned = False
                self.rot_sign = None
                self.state = 'ROTATE'
            else:
                fwd = 1.5 * lc / (math.sin(y) if abs(math.sin(y)) > 0.3 else math.copysign(0.3, math.sin(y) or 1.0))
                fwd = math.copysign(min(0.02, max(0.006, abs(fwd))), fwd)
                v = -fwd                        # v = 가상 전진(실제 후진) → 실제 앞으로 = −v
                w = max(-0.3, min(0.3, 1.0 * wrap(y - self.turn_target)))

        if self.state == 'APPROACH':
            e = steer(d, l, y, c)
            if abs(math.degrees(e)) > c.rot_first_deg and (d > c.d_gate or self.corr):
                self.state = 'ROTATE'
            elif d < c.d_gate and self.bay is not None and (self.res is None or self.res.corner_src == 'M'):
                # 정렬 검사 거리까지 왔는데 라이다가 아직 칸을 못 잡음 → 지도 위치만으로 칸에 넣지 않음
                return self.finish('FAIL', '칸 앞까지 왔지만 라이다로 칸이 안 잡힘 (지도 위치로만 옴)')
            elif d < c.d_gate:
                if abs(l) > c.gate_lat or abs(math.degrees(y)) > c.gate_yaw_deg:
                    if self.retry >= (3 if self.corr else c.max_retry):
                        return self.finish('FAIL', f'{self.tg.gate_fail} (lat {l * 100:+.1f}, yaw {math.degrees(y):+.1f})')
                    self.retry += 1
                    if self.corr:
                        # 복도: 복도 가운데보다 대상 쪽이면 가운데까지만 나온 뒤, 옆이 틀리면 복도 따라 다시, 각도만 틀리면 제자리 회전
                        if d < self.args.corridor / 200.0 - 0.03:
                            self.state = 'BACKOFF'
                        elif abs(lc) > self.args.slide_tol / 100.0:
                            self.slid = False
                            self.state = 'TURN90'
                            self.turn_target = math.copysign(math.pi / 2, y if abs(y) > 1e-6 else 1.0)
                        else:
                            self.state = 'ROTATE'
                        return self.step(now)
                    self.state = 'BACKOFF'
                else:
                    self.state = 'FINAL'
                    self.final_start = self.odom
            else:
                v, w = approach_cmd(d, l, y, c)

        if getattr(self.args, 'aligned_only', False):
            why = aligned_only_guard(self.state)
            if why:
                return self.finish('FAIL', why)

        if self.state == 'ROTATE':
            self.plan_rotation()
        if self.state == 'ROTATE' and self.corr:
            # 복도: 회전 뒤 바로 정렬 검사 → 옆 오차를 후진하며 고칠 비스듬한 방향이 아니라 대상 축과 나란히(yaw 0) 2° 안까지
            # (12-03 run 12: 비스듬한 목표 −4.6° + 허용 2° 로 −6° 에서 멈춰 정렬 검사 5° 에 걸려 3번 반복)
            # 도는 방향은 계획 때 정한 쪽으로 고정 (짧은 쪽이 막혀 있으면 긴 쪽으로, 12-03 텀블러)
            r = self.rot_remaining()
            if r < math.radians(2.0) or r > 2 * math.pi - math.radians(8.0):
                self.state = 'APPROACH'
            else:
                w = self.rot_sign * max(0.15, min(c.w_max, 1.5 * r))
        elif self.state == 'ROTATE':
            e = steer(d, l, y, c)
            if abs(math.degrees(e)) < c.rot_done_deg:
                self.state = 'APPROACH'
            else:
                w = max(-c.w_max, min(c.w_max, 1.5 * e))
                w = math.copysign(max(abs(w), 0.15), w)

        if self.state in ('LANE_T1', 'LANE_T2'):
            # 비켜서기 틀기 / 되돌리기: 제자리 회전 (w > 0 이면 yaw 가 줄어듦). 회전 감시는 corridor_guard → sweep_guard
            e = self.rot_err()
            if abs(e) < math.radians(2.0):
                if self.state == 'LANE_T1':
                    self.state, self.lane_start = 'LANE_GO', self.odom
                else:
                    # 나란히 돌아옴 → 칸 정면으로 다시 (SLIDE) → 돌기 전 계획(이번엔 비켜서기 안 함) → ROTATE
                    self.state = 'SLIDE'
                    self.turn_target = self.lane_y0             # SLIDE 는 이 방향을 유지하며 앞뒤로
                    self.slid = False
                    self.rot_planned = False
                    self.rot_sign = None
                    print(f'  [run {self.run_no:02d}] 비켜서기 끝 → 칸 정면으로 (dist {d * 100:.1f}cm)')
            else:
                w = math.copysign(max(0.15, min(c.w_max, 1.5 * abs(e))), e)
                self.rot_sign = 1.0 if w > 0 else -1.0
        if self.state == 'LANE_GO':
            moved = math.hypot(self.odom[0] - self.lane_start[0], self.odom[1] - self.lane_start[1])
            if moved >= self.lane.length - 0.002:
                self.state = 'LANE_T2'
                e = self.rot_err()
                w = math.copysign(max(0.15, min(c.w_max, 1.5 * abs(e))), e)
                self.rot_sign = 1.0 if w > 0 else -1.0
            else:
                v = self.lane.a * 0.015          # v = 가상 전진(바구니 쪽) → a=+1 후진, a=−1 전진
                w = max(-0.3, min(0.3, 1.0 * wrap(y - self.lane_t1)))

        if self.state == 'SHIFT':
            v = -math.copysign(0.015, self.shift_len)       # v = 가상 전진(실제 후진) → 실제 앞으로 = −v
            w = 0.0

        if self.state == 'BACKOFF':
            if d >= (min(c.d_backoff, self.args.corridor / 200.0) if self.corr else c.d_backoff):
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
        if getattr(self.args, 'aligned_only', False):
            why = aligned_only_guard(self.state, lin, ang)
            if why:
                return self.finish('FAIL', why)
        why = self.rot_stall(now, lin, ang, y)
        if why:
            return self.finish('FAIL', why)
        if self.corr:
            why = self.corridor_guard(lin, ang)
            if why:
                return self.finish('FAIL', why)
        self.cmd = (lin, ang)
        if self.trace:
            o = self.odom or (float('nan'), float('nan'))
            self.trace[1].writerow([f'{now:.3f}', self.state, int(self.res is not None), f'{d:.4f}', f'{l:.4f}',
                                    f'{math.degrees(y):.2f}', f'{lin:.3f}', f'{ang:.3f}', f'{o[0]:.4f}', f'{o[1]:.4f}',
                                    f'{self.proc_ms:.1f}'])

    def sector_min(self, center_deg, half_deg):
        """라이다 원래 각도(+offset) 기준 center_deg ± half_deg 안 가장 가까운 거리 [m]"""
        rng, amin, inc = self.scan
        r = np.asarray(rng, dtype=np.float64)
        a = amin + np.arange(len(r)) * inc + math.radians(self.args.offset)
        da = (a - math.radians(center_deg) + math.pi) % (2 * math.pi) - math.pi
        ok = np.isfinite(r) & (r > 0.05) & (np.abs(da) <= math.radians(half_deg))
        return float(r[ok].min()) if ok.any() else float('inf')

    def body_points(self):
        """스캔 → 로봇 몸 좌표 (x = 바구니 쪽, 원점 = 몸 가운데 줄 위 라이다 높이). 라이다가 몸보다 yaw_bias(2.9°) 돌아 있고
        몸 가운데 줄에서 lat_bias(0.7cm) 옆에 달려 있음 → 길·회전 감시는 몸 기준으로 (12-04)"""
        rng, amin, inc = self.scan
        r = np.asarray(rng, dtype=np.float64)
        a = amin + np.arange(len(r)) * inc + math.radians(self.args.offset) - math.radians(self.args.yaw_bias)
        ok = np.isfinite(r) & (r > 0.05)
        # 몸 가운데가 대상 축 위일 때 라이다가 lat_bias 로 읽음 → 몸 가운데 줄 = 라이다 y 로 lat_bias (lat + 쪽 = 라이다 −y)
        x, y = r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok]) - self.args.lat_bias / 100.0
        if self.nb_box is not None and len(self.nb_box):
            # 옆 칸 로봇 상자 (인식 좌표) → 몸 좌표: yaw_bias 만큼 돌리고 lat_bias 빼기 (스캔 점과 같게)
            yb = math.radians(self.args.yaw_bias)
            c, s_ = math.cos(yb), math.sin(yb)
            bx, by = self.nb_box[:, 0], self.nb_box[:, 1]
            x = np.concatenate([x, c * bx + s_ * by])
            y = np.concatenate([y, -s_ * bx + c * by - self.args.lat_bias / 100.0])
        return x, y

    def nb_update(self, res):
        """옆 칸 로봇 (12-15, mate2 1-3 도킹 중 1-2 의 mate1 을 침): 라이다 높이에서 서 있는 로봇은 라이다 머리 · 바퀴 몇 점만 보여
        돌 여유 계산(sweep_clear · 비켜서기)이 그 몸을 모름. → 지정 칸 둘레(nb_radius 안, 맞은편 줄 포함) 칸마다
        입구 밖 nb_out 까지 · 칸 폭 안에 점이 nb_pts 개 넘게 있으면 '로봇 있음' 으로 보고, 칸 입구에서 nb_out 까지
        로봇 폭(±nb_half) 상자를 막힌 곳으로 넣음 (025 의 '다른 로봇 = 보수적 상자' 와 같은 생각).
        칸 위치는 지금 인식한 지정 칸 + 지도(bays) 의 칸 사이 상대 위치 (AMCL 안 씀). 한 번 보면 이번 도킹 동안 유지"""
        a_ = self.args
        bays = getattr(self.bay, 'bays', None) or {}
        if (a_.nb_out <= 0 or self.bay is None or getattr(self.bay, 'bay_id', None) not in bays or res is None
                or self.scan is None):
            if res is not None or self.state in ('IDLE', 'DONE', 'FAIL', 'WAIT'):
                self.nb_box = None if self.state in ('IDLE', 'DONE', 'FAIL', 'WAIT') else self.nb_box
            return
        tx, ty, tyaw = bays[self.bay.bay_id]
        nx, ny = -math.cos(res.yaw_err), -math.sin(res.yaw_err)          # 지정 칸 열린 방향 (인식 좌표)
        rho = math.atan2(ny, nx) - tyaw                                  # 지도 → 인식 좌표 회전
        cr, sr = math.cos(rho), math.sin(rho)
        ax, ay = res.apex
        rng, amin, inc = self.scan
        r = np.asarray(rng, dtype=np.float64)
        ang = amin + np.arange(len(r)) * inc + math.radians(a_.offset)
        ok = np.isfinite(r) & (r > 0.05)
        px, py = r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])
        out, half = a_.nb_out / 100.0, a_.nb_half / 100.0
        boxes = []
        for name, (bx, by, byaw) in bays.items():
            if name == self.bay.bay_id:
                continue
            dx, dy = bx - tx, by - ty
            if math.hypot(dx, dy) > a_.nb_radius / 100.0:
                continue
            ex, ey = ax + cr * dx - sr * dy, ay + sr * dx + cr * dy     # 그 칸 입구 가운데 (인식 좌표)
            oa = byaw + rho
            ox, oy = math.cos(oa), math.sin(oa)                         # 그 칸 열린 방향
            ux, uy = -oy, ox
            if name not in self.nb_occ:
                t = (px - ex) * ox + (py - ey) * oy
                s_ = (px - ex) * ux + (py - ey) * uy
                # 찾는 곳은 상자보다 좁게: 칸 가운데 ±5cm, 입구 밖 3cm 부터 (칸막이 앞 모서리 · 지도 칸 위치 1~2cm 오차로
                # 칸막이 점을 로봇으로 보지 않게). 서 있는 로봇의 라이다 머리는 입구 밖 약 3~10cm, 가운데
                n = int(((np.abs(s_) < 0.05) & (t > 0.03) & (t < out + 0.01)).sum())
                if n >= a_.nb_pts:
                    self.nb_occ[name] = n
                    print(f'  [run {self.run_no:02d}] 옆 칸 {name} 에 로봇 있음 (입구 밖 점 {n}개) → 몸 크기 상자로 막힌 곳 처리')
            if name in self.nb_occ:
                ts = np.r_[np.full(15, -0.02), np.linspace(-0.02, out, 30), np.full(15, out), np.linspace(-0.02, out, 30)]
                ss = np.r_[np.linspace(-half, half, 15), np.full(30, half), np.linspace(-half, half, 15), np.full(30, -half)]
                boxes.append(np.c_[ex + ts * ox + ss * ux, ey + ts * oy + ss * uy])
        self.nb_box = np.vstack(boxes) if boxes else None

    def lane_min(self, forward, half=0.065):
        """로봇이 앞(forward)/뒤로 곧게 갈 때 지나갈 길 안 가장 가까운 물체까지 라이다 x 거리 [m].
        길 폭 = 몸체(±5.5cm)+1cm, 뒤쪽 바구니 구간(라이다 뒤 6cm 부터)은 바구니(±4cm)+1cm
        (12-03: ±35° 부채꼴은 옆을 스치는 텀블러·옆 로봇까지 막힘으로 봄 → 로봇 폭 길만.
         12-04 run 30·31: 바구니 옆에 붙은 텀블러를 몸체 폭으로 재서 '뒤 막힘' → 바구니 구간은 바구니 폭으로)"""
        x, yy = self.body_points()
        hw = np.where((x > 0.06) & (not forward), 0.05, half)
        sel = (np.abs(yy) < hw) & ((x < 0) if forward else (x > 0))
        return float(np.abs(x[sel]).min()) if sel.any() else float('inf')

    def rot_stall(self, now, lin, ang, y):
        """제자리 회전 명령인데 라이다로 본 방향이 rot_stall_s 초 동안 2° 도 안 바뀜 = 무언가에 막혀 밀고 있음 → FAIL
        (12-15 run 11: 비켜서기 틀기 중 옆 칸 mate1 에 닿아 0.15rad/s 명령으로 3초 넘게 74° 에서 멈춰 있었음)"""
        if self.args.rot_stall_s <= 0 or abs(ang) < 0.1 or abs(lin) > 0.005:
            self.rot_hold = None
            return None
        if self.rot_hold is None or abs(wrap(y - self.rot_hold[1])) > math.radians(2.0):
            self.rot_hold = (now, y)
            return None
        if now - self.rot_hold[0] > self.args.rot_stall_s:
            return f'회전 명령에도 안 돎 ({now - self.rot_hold[0]:.1f}s, 무언가에 막힘)'
        return None

    def corridor_guard(self, lin, ang):
        """복도 모드 안전 감시: 앞으로 갈 때 앞 길, 복도 따라 뒤로 갈 때 뒤 길, 제자리 회전 때 쓸고 갈 곳"""
        if self.scan is None:
            return None
        gap = 0.01 if self.state == 'SHIFT' else 0.02
        if lin > 0.001:                                   # 실제 전진 → 로봇 앞(라이다 −x)
            m = self.lane_min(True)
            if m < self.front_len + gap:
                return f'앞 막힘 ({m * 100:.1f}cm)'
        if lin < -0.001 and self.state in ('SLIDE', 'SHIFT', 'LANE_GO'):   # 복도 따라 후진 / 회전 전 위치 조정 / 비켜서기 → 바구니 쪽
            m = self.lane_min(False)
            if m < self.rear_len + gap:
                return f'뒤 막힘 ({m * 100:.1f}cm)'
        if abs(ang) > 0.05 and abs(lin) < 0.005 and self.state in ('ROTATE', 'TURN90', 'LANE_T1', 'LANE_T2'):
            return self.sweep_guard(ang)
        return None

    def sweep_clear(self, sweep, shift=0.0, dy=0.0, start=0.0):
        """회전 중심 기준, 지금 방향에서 start → start+sweep [rad] 로 돌 때 바구니·로봇 앞(직사각형)이 쓸고 갈 곳 안
        물체까지의 최소 여유 [m]. shift: 돌기 전에 로봇이 앞(+)/뒤(−)로 움직일 거리, dy: 라이다 y 방향으로 옮겨 간 뒤(복도 따라
        옆 맞춤) 라면 그 거리. 물체 없으면 inf.
        12-04: 바구니를 반지름 19cm 부채꼴로 보면 회전이 끝날 때 바구니 옆 모서리 바깥(칸 옆판 앞 모서리 등)까지 막힘으로 봄
        (run 34 여유 0.3cm 로 정지) → 직사각형이 그 방향으로 실제로 닿는 거리로 계산"""
        x, yy = self.body_points()
        x = x + self.rot_off + shift                      # 회전 중심 기준. 로봇이 앞으로 가면 물체는 +x 로
        yy = yy - dy
        rho = np.hypot(x, yy)
        phi = np.arctan2(yy, x)
        lo, hi = sorted((start, start + sweep))
        span = hi - lo
        two = 2 * math.pi
        best = float('inf'); who = ''
        for name, base, x_end, hw in (('바구니', 0.0, self.rear_len + self.rot_off, 0.04),
                                      ('로봇 앞', math.pi, max(0.01, self.front_len - self.rot_off), 0.055)):
            a_c = math.atan2(hw, x_end)                      # 모서리 방향
            # 로봇이 θ 돌면 물체는 축에서 (phi − base − θ) 방향 → θ ∈ [lo, hi] 동안 a1 = phi−base−hi … a1+span
            a1 = (phi - base - hi + math.pi) % two - math.pi

            def ext(al):
                al = (al + math.pi) % two - math.pi
                aa = np.abs(al)
                with np.errstate(divide='ignore', invalid='ignore'):
                    e = np.minimum(x_end / np.cos(aa), np.where(aa > 1e-9, hw / np.sin(aa), np.inf))
                return np.where(aa < math.pi / 2, e, 0.0)
            m = np.maximum(ext(a1), ext(a1 + span))
            for ac in (a_c, -a_c):
                inside = ((ac - a1) % two) <= span
                m = np.where(inside, np.maximum(m, math.hypot(x_end, hw)), m)
            sel = m > 0
            if sel.any():
                c = float((rho[sel] - m[sel]).min())
                if c < best:
                    best, who = c, name
        return best, who

    def rot_err(self, latest=False):
        """이번 회전 목표까지 yaw 차 (ROTATE = yaw 0, TURN90 = turn_target).
        latest: 평활 전 마지막 측정으로 (0.5rad/s 로 돌 때 평활 est 가 3~5° 늦어 감시가 회전 끝 위치를 잘못 봄, 12-04 run 34)"""
        d, l, y = self.est
        if latest and self.meas is not None and time.time() - self.t_meas < 0.3:
            y = self.meas[2]
        if self.state == 'LANE_T1':
            return wrap(y - self.lane_t1)
        if self.state == 'LANE_T2':
            return wrap(y - self.lane_y0)
        return y if self.state == 'ROTATE' else wrap(y - self.turn_target)

    def rot_remaining(self, sign=None, latest=False):
        """sign(w 부호) 쪽으로 돌 때 남은 각도 [0, 2π). w>0 이면 yaw 가 줄어듦"""
        if sign is None:
            sign = self.rot_sign
        if sign is None:                                 # 계획 전이면 짧은 쪽 (예비)
            sign = 1.0 if self.rot_err() >= 0 else -1.0
        return (sign * self.rot_err(latest)) % (2 * math.pi)

    def sweep_angle(self, latest=False):
        """지금 회전 상태에서 앞으로 돌 각도 [rad, 부호 = w 부호]. 로봇이 +θ(반시계) 돌면 바구니(라이다 +x)는 지금 좌표의
        0 → +θ 를 쓸고 감"""
        if self.rot_sign is None:
            e = self.rot_err(latest)
            return math.copysign(min(math.pi, abs(e) + math.radians(3.0)), e)
        return self.rot_sign * min(2 * math.pi, self.rot_remaining(latest=latest) + math.radians(3.0))

    def sweep_guard(self, ang):
        """제자리 회전: 남은 회전 동안 실제로 쓸고 지나갈 곳에 물체가 (여유 0.6cm 안으로) 있으면 막힘.
        (12-03: 둘레 전체를 보면 40cm 복도 가운데서도 늘 막힘 → 지나갈 곳만 봄)"""
        c, who = self.sweep_clear(math.copysign(abs(self.sweep_angle(latest=True)), ang))
        if c < 0.006:   # 40cm 복도에서 선반 마주보고 출발하면 기하학적으로 여유가 최대 1.5cm 쯤 → 감시는 0.6cm
            return f'회전 공간 부족 ({who} 쪽 여유 {c * 100:.1f}cm < 0.6cm)'
        return None

    def best_shift(self, clear, allow):
        """앞뒤로 ±8cm 옮겨 clear(shift) 가 가장 큰 곳 (12-04: 5 → 8, 복도 가운데에서 7cm 치우쳐 출발해도 가운데로). 반환 (shift, 여유). 여유 2cm 넘으면 같은 것으로 보고 덜 움직이는 쪽"""
        c0 = clear(0.0)
        if not allow or c0 >= 0.015:
            return 0.0, c0
        # 회전 전 위치 조정은 아주 천천히 1~2cm 라 앞뒤 1.5cm 까지 다가가도 됨 (감시는 1cm)
        room_f = self.lane_min(True) - self.front_len - 0.015
        room_b = self.lane_min(False) - self.rear_len - 0.015
        best_s, best_c = 0.0, c0
        for s_ in np.arange(-0.08, 0.08001, 0.0025):
            if s_ > room_f or -s_ > room_b:
                continue
            c = clear(s_)
            cc, bc = min(c, 0.02), min(best_c, 0.02)
            if cc > bc + 1e-4 or (abs(cc - bc) <= 1e-4 and abs(s_) < abs(best_s)):
                best_s, best_c = float(s_), c
        if abs(best_s) < 0.003 or best_c <= c0 + 0.002:
            return 0.0, c0
        return best_s, best_c

    def plan_rotation(self):
        """복도: 돌기 전에 한 번, 도는 방향(짧게/길게, 옆으로 설 때 ±90°)과 앞뒤 위치를 쓸고 갈 곳의 여유가 가장 큰 쪽으로.
        (12-03 텀블러: 짧은 쪽으로만 돌다 텀블러에 막혀 FAIL → 반대 방향이 비어 있으면 그쪽으로)"""
        if self.rot_planned and self.rot_sign is not None:
            return
        self.rot_planned = True
        if not self.corr or self.scan is None:
            e = self.rot_err()
            self.rot_sign = 1.0 if e >= 0 else -1.0
            return
        t, sg, cl, sh, facing, y = self._rot_best()
        if (self.state == 'ROTATE' and not facing and cl < 0.012 and not self.laned and self.args.lane_max > 0
                and self.res is not None and self.odom is not None):
            # 12-11: 통로와 나란히 선 채로는 칸에서 멀어질 수 없음 → 먼저 칸에서 비켜서기 (선반 마주보기 우회보다 먼저)
            if self.start_lane(cl, y):
                return
        if (self.state == 'ROTATE' and not facing and cl < 0.012 and not self.recentered):
            # 복도와 나란한 채로는 앞뒤로 옮길 수 없음(옆 맞춘 게 틀어짐). 어느 쪽으로 돌아도 여유가 1.2cm 안 되면
            # 선반을 마주보고 선 뒤 → 앞뒤로 옮겨 → 반 바퀴.
            # 12-09 run 39~41: 바로 도는 쪽 여유 1.2cm(감시 0.6cm 통과) 인데 마주보기 계획이 0.3cm 라 FAIL
            # → 마주보기 계획이 실제로 더 나을 때만 그쪽으로, 아니면 바로 돎
            saved = (self.state, self.turn_target, self.turn_then_rotate)
            self.recentered = True
            self.turn_then_rotate = True
            self.turn_target = math.copysign(math.pi, y)
            self.state = 'TURN90'
            r = self._rot_best()
            if r[2] > cl + 0.002:
                self.rot_planned = False
                return self.plan_rotation()
            self.state, self.turn_target, self.turn_then_rotate = saved
        if t is not None:
            self.turn_target = t
        self.rot_sign = sg
        if cl < 0.006:
            # 어느 쪽으로, 앞뒤 어디서 돌아도 바구니·로봇 앞이 0.6cm 안으로 스침 → 돌기 시작했다 중간에 멈추지 말고 지금 멈춤 (12-04 run 34)
            extra = f'. 비켜서기: {self.lane_why}' if self.lane_why else ''
            if self.nb_occ:
                extra += f'. 옆 칸 {", ".join(sorted(self.nb_occ))} 에 로봇 → 이 방향에서는 못 돎 (반대쪽에서 들어오거나 그 로봇이 빠진 뒤)'
            self.finish('FAIL', f'회전할 공간 없음 (가장 넓은 쪽 여유 {cl * 100:.1f}cm){extra}. 복도 가운데·장애물에서 떨어진 곳에서 다시')
            return
        if sh != 0.0 and self.odom is not None:
            self.shift_back, self.shift_len, self.shift_start = self.state, sh, self.odom
            self.state = 'SHIFT'

    def start_lane(self, cl, y):
        """칸에서 비켜서기 계획 (lane_plan.py) → 되면 LANE_T1 로. 반환: 시작했는지"""
        self.laned = True
        x, yy = self.body_points()
        side = 1.0 if self.res.apex[1] > 0 else -1.0          # 칸이 라이다 +y 쪽이면 +1
        e = self.rot_err()
        pad = math.radians(3.0)
        sweeps = [sg * (((sg * e) % (2 * math.pi)) + pad) for sg in (1.0, -1.0)]
        self.cmd = (0.0, 0.0)
        self.send(0.0, 0.0)                                     # 계산하는 동안 서 있게 (라즈베리파이에서 0.3~0.6초)
        t0 = time.perf_counter()
        p, why = lane_plan.plan(x, yy, side, self.lane_geo, sweeps,
                                max_shift=self.args.lane_max / 100.0,
                                angles=[math.radians(a) for a in np.arange(self.args.lane_angle, 19.9, -5.0)],
                                margin=self.args.lane_margin / 100.0, now_clear=cl)
        ms = (time.perf_counter() - t0) * 1000.0
        self.t_scan = time.time()                               # 계산 시간 때문에 '/scan 끊김' 으로 오인하지 않게 (서 있었음)
        if p is None:
            self.lane_why = why
            print(f'  [run {self.run_no:02d}] 비켜서기 못 함: {why} ({ms:.0f}ms)')
            return False
        self.lane = p
        self.lane_y0 = y                                        # 지금(통로와 나란한) 방향 → 되돌릴 때 목표
        self.lane_t1 = wrap(y - p.phi)                          # 반시계 φ 돌면 yaw 가 φ 줄어듦
        self.state = 'LANE_T1'
        self.rot_sign = 1.0 if wrap(y - self.lane_t1) > 0 else -1.0
        self.msg = f'비켜서기 {p.delta * 100:.1f}cm'
        print(f'  [run {self.run_no:02d}] 회전 여유 {cl * 100:.1f}cm → {p.text()} ({ms:.0f}ms)')
        self.save_scan(f'run_{self.run_no:02d}_lanescan')
        return True

    def out_turn_target(self, y):
        """나오기: 통로 방향(±90°) 중 어느 쪽으로 설지. 바라는 지도 방향이 있으면 그쪽 (돌 여유는 plan_rotation 이 다시 봄).
        반시계로 돌면 yaw 가 줄어듦 → 지도 방향이 지금보다 +90° 쪽이면 −90°"""
        if self.out_prefer is not None and self.bay is not None and self.bay.robot is not None:
            # 로봇 지도 방향 ≈ 라이다 지도 방향 + 180° (라이다가 뒤를 봄) — robot 은 hint() 가 채운 라이다 자세
            th = wrap(self.bay.robot[2] + math.pi - math.radians(self.args.offset))
            return -math.pi / 2 if wrap(self.out_prefer - th) > 0 else math.pi / 2
        return math.pi / 2

    def _rot_best(self):
        """지금 상태(ROTATE / TURN90)에서 도는 방향·앞뒤 위치 후보 중 여유가 가장 큰 것 (목표, 부호, 여유, shift, facing, yaw). 상태는 안 바꿈"""
        d, l, y = self.est
        facing = abs(math.sin(y)) <= 0.5                 # 선반 쪽/맞은편을 보고 있음 → 앞뒤로 옮겨도 옆 맞춘 게 안 틀어짐
        pad = math.radians(3.0)
        ay = self.res.apex[1] if self.res is not None else 0.0
        opts = []                                        # (목표, 부호, 여유, shift) — 첫 번째가 기본(짧은 쪽)
        if self.state == 'TURN90':
            targets = [self.turn_target]
            if not self.turn_then_rotate:
                targets.append(wrap(self.turn_target + math.pi))   # ±90° 반대쪽으로 서기
            for t in targets:
                e = wrap(y - t)
                signs = [1.0 if e >= 0 else -1.0]
                if self.turn_then_rotate:
                    signs.append(-signs[0])
                for sg in signs:
                    e1 = sg * (((sg * e) % (2 * math.pi)) + pad)
                    if self.turn_then_rotate or self.undock:
                        def clear(s_, e1=e1):
                            return self.sweep_clear(e1, s_)[0]
                    else:
                        # 옆으로 선 뒤 → 복도 따라 칸 정면으로(라이다 y 로 대상 꼭짓점만큼) → 다시 대상 쪽으로 (어느 쪽이든 넓은 쪽)
                        def clear(s_, e1=e1, t=t):
                            sec = max(self.sweep_clear(s2 * (((s2 * t) % (2 * math.pi)) + pad), s_, dy=ay, start=e1)[0]
                                      for s2 in (1.0, -1.0))
                            return min(self.sweep_clear(e1, s_)[0], sec)
                    sh, cl = self.best_shift(clear, facing)
                    opts.append((t, sg, cl, sh))
        else:
            e = self.rot_err()
            s0 = 1.0 if e >= 0 else -1.0
            for sg in (s0, -s0):
                sw = sg * (((sg * e) % (2 * math.pi)) + pad)
                sh, cl = self.best_shift(lambda s_, sw=sw: self.sweep_clear(sw, s_)[0], facing)
                opts.append((None, sg, cl, sh))
        best = opts[0]
        for o in opts[1:]:
            if min(o[2], 0.02) > min(best[2], 0.02) + 0.002:
                best = o
        t, sg, cl, sh = best
        return t, sg, cl, sh, facing, y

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
    ap.add_argument('--target', choices=list(TARGETS), default=tg.key, help='도킹 대상')
    ap.add_argument('--dry-run', action='store_true', help='계산만, 로봇은 정지 명령만 받음')
    ap.add_argument('--offset', type=float, default=0.0, help='라이다 각도 보정 (후면 주차 = 0)')
    ap.add_argument('--yaw-bias', type=float, default=2.9, help='측정 yaw에서 뺄 값(도). 라이다 장착 치우침 약 +2.9°')
    ap.add_argument('--max-time', type=float, default=60.0)
    ap.add_argument('--scan-timeout', type=float, default=0.5,
                    help='도킹 중 /scan 이 이 시간(초) 넘게 안 오면 FAIL. Gazebo 는 1.0 권장 (계산·시뮬 속도 흔들림)')
    ap.add_argument('--remote', action='store_true', help='오케스트레이터용: /dock/enable 하트비트로 시작, /dock/status 발행, 창 없음')
    ap.add_argument('--d-stop', type=float, default=d['d_stop'], help='대상까지 거리(cm)가 이 값 이하면 정지')
    ap.add_argument('--d-gate', type=float, default=d['d_gate'], help='이 거리(cm)에서 정렬 검사 후 FINAL')
    ap.add_argument('--d-backoff', type=float, default=d['d_backoff'], help='게이트 실패 시 이 거리(cm)까지 빠져나옴')
    ap.add_argument('--gate-lat', type=float, default=d.get('gate_lat', 3.0), help='정렬 검사 통과: 옆 오차(cm) 이내')
    ap.add_argument('--gate-yaw', type=float, default=d.get('gate_yaw', 6.0), help='정렬 검사 통과: 각도(도) 이내')
    ap.add_argument('--look', type=float, default=d['look'],
                    help='접근 때 축 위 몇 cm 앞을 겨냥할지 (작을수록 옆 오차를 급하게 꺾어 휘청임)')
    ap.add_argument('--k-w', type=float, default=d['k_w'], help='접근 때 방향 오차 → 회전 이득')
    ap.add_argument('--lat-bias', type=float, default=d['lat_bias'],
                    help='로봇 몸체가 대상 가운데일 때 라이다가 읽는 lat(cm). 도킹은 lat이 이 값이 되도록 맞춤')
    ap.add_argument('--stack', type=int, default=d['stack'], help='정지 상태에서 겹칠 스캔 수 (처음 인식용, 1 = 겹치지 않음)')
    ap.add_argument('--run-stack', type=int, default=d['run_stack'], help='움직이는 중 겹칠 스캔 수 (3은 회전 지연으로 휘청임)')
    ap.add_argument('--search', choices=['rear', 'all'], default=d.get('search', 'rear'),
                    help='rear = 로봇 뒤쪽만 (예전), all = 앞·옆·뒤 360°에서 가장 가까운 대상을 찾아 돌아서 후진')
    ap.add_argument('--corridor', type=float, default=0.0,
                    help='대상 앞 복도 폭(cm). 주면 --search all + 빠져나옴·정렬 검사 거리를 복도 안으로 제한 + '
                         '옆 오차는 복도를 따라 움직여 먼저 맞춤 + 앞/뒤/회전 공간 감시. 0 = 안 씀')
    ap.add_argument('--front-len', type=float, default=5.0, help='라이다 중심 → 로봇 앞 끝 (cm). 고정 5cm (12-03)')
    ap.add_argument('--rear-len', type=float, default=16.8, help='라이다 중심 → 바구니 뒤 끝 (cm, 11-27 실측 16.76)')
    ap.add_argument('--rot-offset', type=float, default=1.8,
                    help='회전 중심(바퀴 축)이 라이다보다 로봇 앞쪽으로 떨어진 거리 (cm, 12-03 실주행 추정 1.8)')
    ap.add_argument('--slide-tol', type=float, default=1.0, help='복도 모드: 옆 오차가 이보다 크면 복도를 따라 먼저 맞춤 (cm)')
    ap.add_argument('--lane-max', type=float, default=8.0,
                    help='복도 모드: 돌 자리가 모자라면 칸에서 최대 이만큼(cm) 비켜선 뒤 돎 (12-11). 0 = 안 함 (예전처럼 FAIL)')
    ap.add_argument('--lane-angle', type=float, default=45.0,
                    help='비켜설 때 통로에서 틀 최대 각도 (도). 이 각도부터 5° 씩 20° 까지, 통로를 따라 가는 거리가 가장 짧은 것')
    ap.add_argument('--track-jump', type=float, default=6.0,
                    help='도킹 중 칸 위치가 한 프레임에 이 거리(cm) 넘게 튀면 그 인식을 버림 (옆 칸·오인식). 0 = 안 함')
    ap.add_argument('--track-map', type=float, default=9.0,
                    help='지정 칸: 도킹 중 인식한 칸 입구가 지도 칸 위치에서 이 거리(cm) 넘게 멀면 버림 (칸 간격 14.5). 0 = 안 함')
    ap.add_argument('--nb-out', type=float, default=12.0,
                    help='옆 칸 로봇 상자: 칸 입구에서 통로로 튀어나온 길이 (cm, 칸 도킹한 로봇 실측 약 11.8). 0 = 끔 (12-15)')
    ap.add_argument('--nb-half', type=float, default=6.5, help='옆 칸 로봇 상자 반폭 (cm, 몸 5.6 + 칸 안 치우침)')
    ap.add_argument('--nb-pts', type=int, default=3, help='옆 칸 입구 밖 점이 이만큼 있으면 로봇 있음')
    ap.add_argument('--nb-radius', type=float, default=40.0, help='지정 칸에서 이 거리(cm) 안 칸만 봄 (이웃 · 맞은편)')
    ap.add_argument('--rot-stall-s', type=float, default=1.5,
                    help='제자리 회전 명령인데 이 시간(s) 동안 2° 도 안 돌면 FAIL (막힘). 0 = 끔 (12-15)')
    ap.add_argument('--lane-margin', type=float, default=2.0, help='비켜선 뒤 목표 회전 여유 (cm). 가장 작게 비켜서 이 여유가 되는 곳')
    ap.add_argument('--ns', default='', help='로봇 이름표 (예: mate4 → /mate4/scan, /mate4/odom, /mate4/cmd_vel, /mate4/tf). 기본 없음')
    ap.add_argument('--bay-id', default='', help='지정 칸 이름 (bays.yaml, 예: S4). 칸(--target bay)만. 지도 위치(TF)로 그 칸만 고름')
    ap.add_argument('--bays', default='bays.yaml', help='칸 좌표 파일 (지도 m, rad). 상대 경로면 dock.py 옆에서도 찾음')
    ap.add_argument('--map-frame', default=None, help='지도 frame (기본: bays.yaml 의 frame, 보통 map)')
    ap.add_argument('--map-fallback', type=float, default=60.0,
                    help='지정 칸: 라이다로 칸이 안 잡히면 지도 위치로 대신 출발·접근 (칸 입구가 이 거리(cm) 안일 때만, 0 = 안 함). '
                         '정렬 검사(FINAL)는 라이다로 잡혀야 함')
    ap.add_argument('--topic', default='dock',
                    help='원격 모드 토픽 이름 (/<ns>/<topic>/enable · status · bay). 칸 도킹 = dock, 충전 V = cdock (12-14)')
    ap.add_argument('--start-wait', type=float, default=1.0, help='원격 모드: 요청 뒤 대상을 찾을 최대 시간 (s)')
    ap.add_argument('--idle-skip', action='store_true',
                    help='원격 모드: 대기 중엔 인식 계산 안 함 (요청 받으면 스캔 겹침을 비우고 새로 찾음)')
    ap.add_argument('--aligned-only', action='store_true',
                    help='정렬된 충전소 인계: 후진 접근·최종 도킹만 허용, 제자리 회전·전진 재시도는 실패 정지')
    ap.add_argument('--pick-lat', type=float, default=0.0,
                    help='park: 빈 V 중 옆 오차가 가장 작은 V, 이 거리(cm) 넘게 옆인 V 는 버림 (충전 칸 지정, 0 = 예전 가장 가까운 V)')
    ap.add_argument('--pick-yaw', type=float, default=30.0, help='park --pick-lat: V 가 이 각도(도) 넘게 틀어져 있으면 버림')
    ap.add_argument('--hint-max', type=float, default=7.0,
                    help='지정 칸: 지도에서 계산한 입구 위치와 라이다로 찾은 칸 입구가 이 거리(cm) 안이어야 함 (칸 간격 14.75 의 절반 아래)')
    tg.add_args(ap)
    args = ap.parse_args(argv)
    if args.bay_id and tg.key != 'bay':
        ap.error('--bay-id 는 --target bay 에서만 됩니다')
    if args.bay_id or (args.remote and tg.key == 'bay'):
        args.search = 'all'          # 칸이 로봇 앞·옆·뒤 어디에 있든 (지도 방향으로 찾음)
        args.bay = 'auto'
    if args.corridor > 0:
        args.search = 'all'
    if args.search == 'all' and not tg.track:
        ap.error(f'--search all / --corridor 는 도킹 중 대상을 따라가는 대상(shelf, bay, charger)만 됩니다 ({tg.key})')
    return tg, args


def main(argv=None, default_target=None):
    tg, args = build_args(argv, default_target)

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Dock(args, tg)
    last_tick = 0.0
    if args.remote:
        pre = f'/{args.ns}' if args.ns else ''
        print(f'  원격 모드: {pre}/{args.topic}/enable 하트비트를 기다림 (대상 {tg.name}){"  [DRY RUN]" if args.dry_run else ""}')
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
                # 360° 탐색이면 라이다를 화면 가운데에 (12-03: 아래쪽 15%만 로봇 앞이라 앞에 있는 선반이 창 밖·글자 밑으로 가려짐)
                img = tg.draw(rng, amin, inc, node.res, node.segs, node.vp, '', S=700, view=1.0,
                              cy_frac=0.5 if args.search == 'all' else 0.85)
            else:
                img = np.zeros((700, 700, 3), np.uint8)
                pre = f'/{args.ns}' if args.ns else ''
                cv2.putText(img, f'waiting for {pre}/scan (ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID", "0")})',
                            (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 200, 255), 1)
            if node.bay is not None:
                # 지정 칸의 지도 위치 (보라 원 = 입구 가운데 ±hint-max, 선 = 열린 방향). 정지 상태에서만
                S_, cy_ = 700, int(700 * (0.5 if args.search == 'all' else 0.85))
                sc_ = S_ / 2
                pxh = lambda x, y: (int(S_ // 2 - y * sc_), int(cy_ - x * sc_))
                if node.hint is not None:
                    hx, hy, ox_, oy_ = node.hint
                    cv2.circle(img, pxh(hx, hy), int(args.hint_max / 100 * sc_), (255, 0, 255), 1)
                    cv2.line(img, pxh(hx, hy), pxh(hx + 0.08 * ox_, hy + 0.08 * oy_), (255, 0, 255), 2)
                    cv2.putText(img, node.bay.bay_id, pxh(hx + 0.1 * ox_, hy + 0.1 * oy_), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 255), 2)
                rb = node.bay.robot
                btxt = (f'{node.bay.bay_id}  robot map ({rb[0]:.2f}, {rb[1]:.2f}, {math.degrees(rb[2]):+.0f}deg)' if rb
                        else f'{node.bay.bay_id}  no TF: {node.bay.err}')
                if node.blocked and node.state in ('IDLE', 'DONE', 'FAIL'):
                    btxt += '  BLOCKED'
                cv2.putText(img, btxt, (10, 575), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 1)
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
