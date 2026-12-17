#!/usr/bin/env python3
"""
[PC 또는 로봇] 관제(FM) move_cmd 받는 노드 (2026-12-09) — FM 문서 'move_cmd_test.md' 의 '로봇 파트가 만드는 노드'

  구독  /<ns>/move_cmd    farmmate_msgs/MoveCommand  (FM → 로봇, Reliable)
        /<ns>/follow_cmd  farmmate_msgs/FollowCommand (FM → 로봇, 12-16: 추종 상태 전환만. 따라가기는 추종 프로그램)
  발행  /<ns>/move_status farmmate_msgs/MoveStatus   (로봇 → FM, Reliable)
  추종 상태 (12-16): follow_cmd START → /<ns>/controller_server · velocity_smoother 값을 읽어 두고 추종 값(move_config
        follow_nav2 = nav2_follow.yaml)으로 → STOP 또는 move_cmd → 읽어 둔 값으로 되돌린 뒤 이동 시작.
        추종 프로그램은 팀 Nav2 를 쓰는 모드로: person_following_v3/run.sh photo --fms N --ns /mateN --team-nav2 1
  실행  move_core.py (MoveCommand → 오케스트레이터 구간) + orchestrator.py 의 RosIO (Nav2 · 비전 · 도킹 · TF)

미리 띄울 것 (오늘 S8 성공 때와 같음):
  로봇: ~/mate4/start.sh · 카메라 · 비전 노드(path_follow_onboard.py --cmd-topic /mate4/cmd_vel --scan-topic /mate4/scan)
  PC:   cd ~/pinky_pro/dock && python3 dock.py --target bay --remote --ns mate4 --corridor 40 --scan-timeout 0.8
  메시지: farmmate_msgs (MoveCommand · MoveStatus 포함, fms_repo_2 fms 브랜치 3f43c1b) 를 빌드해 source

사용법:
  python3 move_node.py --ns mate4 --check     # 연결 확인 (TF · Nav2 · 비전 · 도킹 노드)
  python3 move_node.py --ns mate4            # FM 명령 기다림 (Ctrl+C 로 멈추고 종료)
  설정: move_config.yaml (칸 · 비전 길). 기록: move_trace/run_XX.csv (0.1초마다), move_events.csv (보고)
"""
import argparse
import csv
import math
import os
import re
import signal
import subprocess
import threading
import time
from datetime import datetime

import rclpy
from farmmate_msgs.msg import MoveCommand, MoveStatus
from rcl_interfaces.msg import Parameter as RosParameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy

import move_core as mc
import orchestrator as orch
from orchestrator import NAV_STATUS, RosIO

RELIABLE = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)


class MoveIO(RosIO):
    """RosIO + move_cmd/move_status. Nav2 목표마다 번호를 매겨, 새 목표로 바뀐(선점된) 앞 목표의 결과는 무시"""

    def __init__(self, map_frame, base_frame, cmd_topic, ns, robot_id):
        super().__init__(map_frame, base_frame, cmd_topic, sim=False, ns=ns)
        self.robot_id = robot_id
        self.goal_no = 0
        self.local_cancel_no = None
        self.local_cancel_no = None
        self.cmd_lock = threading.Lock()
        self.cmd_queue = []
        self.create_subscription(MoveCommand, f'{self.pre}/move_cmd', self._on_move_cmd, RELIABLE)
        self.status_pub = self.create_publisher(MoveStatus, f'{self.pre}/move_status', RELIABLE)
        # 경유 지점은 서지 않고 지나가기 (12-11): NavigateThroughPoses. 피드백 number_of_poses_remaining → 경유 PASSED
        from nav2_msgs.action import NavigateThroughPoses
        from rclpy.action import ActionClient
        self.navt = ActionClient(self, NavigateThroughPoses,
                                 f'{self.pre}/navigate_through_poses' if ns else 'navigate_through_poses')
        self.remaining = None
        # 추종 (12-16): follow_cmd 구독 (메시지가 없는 빌드면 끔) + Nav2 파라미터 서비스
        self.follow_queue = []
        try:
            from farmmate_msgs.msg import FollowCommand
            self.create_subscription(FollowCommand, f'{self.pre}/follow_cmd', self._on_follow_cmd, RELIABLE)
            self.follow_ok = True
        except ImportError:
            self.follow_ok = False
            self.log('farmmate_msgs 에 FollowCommand 없음 → 추종 상태 전환 끔 (fms_repo_2 main 의 farmmate_msgs 로 빌드)')
        # 추종 등록 (12-17 사용자): FM 이 LCD 에 "앞에 서세요" 를 띄우면 = 추종 등록 시작 → 카메라 켬. 다음 move_cmd 가 오면 풂
        self.registering = False
        try:
            from farmmate_msgs.msg import LcdDisplay
            self.create_subscription(LcdDisplay, f'{self.pre}/display', self._on_display, RELIABLE)
        except ImportError:
            pass
        self.pclients, self.pjobs, self.pno = {}, {}, 0

    # ---- 추종 (12-16) ----
    def _on_display(self, m):
        if int(m.robot_id) in (0, int(self.robot_id)) and REGISTER_TEXT in str(m.text):
            with self.cmd_lock:
                if not self.registering:
                    self.log(f'FM 화면 "{m.text}" → 추종 등록 시작')
                self.registering = True

    def _on_follow_cmd(self, m):
        with self.cmd_lock:
            self.follow_queue.append((int(m.robot_id), int(m.action), int(m.reason), str(m.person_id)))

    def take_follow(self):
        with self.cmd_lock:
            q, self.follow_queue = self.follow_queue, []
        return q

    def _pclient(self, node, kind):
        key = (node, kind)
        if key not in self.pclients:
            srv = GetParameters if kind == 'get' else SetParameters
            self.pclients[key] = self.create_client(srv, f'{self.pre}/{node}/{kind}_parameters')
        return self.pclients[key]

    def _pjob(self, client, req, done):
        self.pno += 1
        no = self.pno
        if not client.service_is_ready():
            self.pjobs[no] = ('err', f'서비스 없음 {client.srv_name}')
            return no
        self.pjobs[no] = None
        client.call_async(req).add_done_callback(lambda fut, no=no: self.pjobs.__setitem__(no, done(fut)))
        return no

    def param_get(self, node, names):
        req = GetParameters.Request()
        req.names = list(names)

        def done(fut):
            try:
                vals = fut.result().values
            except Exception as e:      # noqa: BLE001 — 서비스 실패는 이유만 남김
                return ('err', str(e))
            if len(vals) != len(names) or any(v.type == ParameterType.PARAMETER_NOT_SET for v in vals):
                return ('err', f'없는 이름: {[n for n, v in zip(names, vals) if v.type == ParameterType.PARAMETER_NOT_SET]}')
            try:
                return ('ok', {n: from_pv(v) for n, v in zip(names, vals)})
            except ValueError as e:
                return ('err', str(e))
        return self._pjob(self._pclient(node, 'get'), req, done)

    def param_set(self, node, values):
        req = SetParameters.Request()
        req.parameters = [RosParameter(name=n, value=to_pv(v)) for n, v in values.items()]

        def done(fut):
            try:
                res = fut.result().results
            except Exception as e:      # noqa: BLE001
                return ('err', str(e))
            bad = [f'{n}: {r.reason}' for n, r in zip(values, res) if not r.successful]
            return ('err', '; '.join(bad)) if bad else ('ok', None)
        return self._pjob(self._pclient(node, 'set'), req, done)

    def param_poll(self, no):
        r = self.pjobs.get(no)
        if r is not None:
            self.pjobs.pop(no, None)
        return r

    # ---- Nav2 (선점 안전) ----
    def nav_send(self, x, y, yaw):
        from nav2_msgs.action import NavigateToPose
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = self.map_frame
        g.pose.header.stamp = self.get_clock().now().to_msg()
        g.pose.pose.position.x, g.pose.pose.position.y = float(x), float(y)
        g.pose.pose.orientation.z = math.sin(yaw / 2.0)
        g.pose.pose.orientation.w = math.cos(yaw / 2.0)
        with self.lock:
            self.goal_no += 1
            no = self.goal_no
            self.nav_state, self.goal_handle = 'PENDING', None
        self.nav.send_goal_async(g).add_done_callback(lambda fut, no=no: self._on_goal_no(fut, no))

    def path_send(self, poses, controller='FollowPathGraph', checker='general_goal_checker'):
        g = self._path_goal(poses, controller, checker)
        with self.lock:
            self.goal_no += 1
            no = self.goal_no
            self.nav_state, self.goal_handle = 'PENDING', None
        self.fp.send_goal_async(g).add_done_callback(lambda fut, no=no: self._on_goal_no(fut, no))

    def nav_ready(self, through=False):
        return self.navt.server_is_ready() if through else self.nav.server_is_ready()

    def nav_send_through(self, poses):
        """poses = [(x, y, yaw), ...] — 앞 것들은 지나가고 마지막에 섬. 앞 목표가 NavigateToPose 면 먼저 취소해야 함 (move_core 가 지킴)"""
        from geometry_msgs.msg import PoseStamped
        from nav2_msgs.action import NavigateThroughPoses
        g = NavigateThroughPoses.Goal()
        stamp = self.get_clock().now().to_msg()
        for x, y, yaw in poses:
            ps = PoseStamped()
            ps.header.frame_id, ps.header.stamp = self.map_frame, stamp
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
            (g.poses.goals if hasattr(g.poses, 'goals') else g.poses).append(ps)   # Jazzy: PoseStamped[] / Kilted~: nav_msgs/Goals
        with self.lock:
            self.goal_no += 1
            no = self.goal_no
            self.nav_state, self.goal_handle, self.remaining = 'PENDING', None, len(poses)
        self.navt.send_goal_async(g, feedback_callback=lambda fb, no=no: self._on_fb_no(fb, no)).add_done_callback(
            lambda fut, no=no: self._on_goal_no(fut, no))

    def _on_fb_no(self, fb, no):
        with self.lock:
            if no == self.goal_no:
                self.remaining = int(fb.feedback.number_of_poses_remaining)

    def nav_remaining(self):
        with self.lock:
            return self.remaining

    def _on_goal_no(self, fut, no):
        gh = fut.result()
        with self.lock:
            if no != self.goal_no:
                return                                   # 이미 새 목표를 보냄 (Nav2 가 이 목표를 선점으로 끝냄)
            if not gh.accepted:
                self.nav_state = 'REJECTED'
                return
            self.goal_handle, self.nav_state = gh, 'ACTIVE'
        gh.get_result_async().add_done_callback(lambda f, no=no: self._on_result_no(f, no))
        if self.local_cancel_no == no:
            gh.cancel_goal_async()
        if self.local_cancel_no == no:
            gh.cancel_goal_async()

    def local_cancel(self):
        # Cancel even when the FollowPath goal acceptance callback is pending.
        with self.lock:
            self.local_cancel_no = self.goal_no
        self.nav_cancel()

    def local_cancel(self):
        with self.lock:
            self.local_cancel_no = self.goal_no
        self.nav_cancel()

    def _on_result_no(self, fut, no):
        st = fut.result().status
        with self.lock:
            if no == self.goal_no:
                self.nav_state = NAV_STATUS.get(st, f'STATUS_{st}')

    # ---- FM ----
    def _on_move_cmd(self, m):
        with self.cmd_lock:
            self.registering = False          # 등록이 끝나거나 취소되면 FM 이 로봇을 움직임
            self.cmd_queue.append(mc.Cmd.from_msg(m))

    def take_cmds(self):
        with self.cmd_lock:
            q, self.cmd_queue = self.cmd_queue, []
        return q

    def send_status(self, state, cmd_no, node, message):
        m = MoveStatus()
        m.robot_id, m.cmd_no, m.state = int(self.robot_id), int(cmd_no), int(state)
        m.node, m.message = str(node), str(message)[:200]
        m.stamp = self.get_clock().now().to_msg()
        self.status_pub.publish(m)


def to_pv(v):
    """파이썬 값 → rcl_interfaces/ParameterValue (Nav2 값: 실수 · 실수 배열 · 정수 · 불 · 문자열)"""
    pv = ParameterValue()
    if isinstance(v, bool):
        pv.type, pv.bool_value = ParameterType.PARAMETER_BOOL, v
    elif isinstance(v, int):
        pv.type, pv.integer_value = ParameterType.PARAMETER_INTEGER, v
    elif isinstance(v, float):
        pv.type, pv.double_value = ParameterType.PARAMETER_DOUBLE, v
    elif isinstance(v, str):
        pv.type, pv.string_value = ParameterType.PARAMETER_STRING, v
    elif isinstance(v, (list, tuple)):
        pv.type, pv.double_array_value = ParameterType.PARAMETER_DOUBLE_ARRAY, [float(x) for x in v]
    else:
        raise ValueError(f'파라미터 값 형식 모름: {v!r}')
    return pv


def from_pv(pv):
    t = pv.type
    if t == ParameterType.PARAMETER_BOOL:
        return bool(pv.bool_value)
    if t == ParameterType.PARAMETER_INTEGER:
        return int(pv.integer_value)
    if t == ParameterType.PARAMETER_DOUBLE:
        return float(pv.double_value)
    if t == ParameterType.PARAMETER_STRING:
        return str(pv.string_value)
    if t == ParameterType.PARAMETER_DOUBLE_ARRAY:
        return [float(x) for x in pv.double_array_value]
    if t == ParameterType.PARAMETER_INTEGER_ARRAY:
        return [int(x) for x in pv.integer_array_value]
    raise ValueError(f'파라미터 형식 {t} 는 되돌리기 지원 안 함')


def next_run_id(trace_dir):
    os.makedirs(trace_dir, exist_ok=True)
    n = 1
    while os.path.exists(os.path.join(trace_dir, f'run_{n:02d}.csv')):
        n += 1
    return n


REGISTER_TEXT = '앞에 서세요'   # FM manager.py 추종 등록 문구 (바뀌면 카메라가 안 켜짐)


class ChildProc:
    """추종 때만 켜는 프로그램 하나 (12-17 사용자: 충전소에서 대기 중엔 안 켬).
    want 가 참이 되면 켜고, 거짓이 되면 Ctrl+C (5초 뒤 SIGTERM, 다시 3초 뒤 SIGKILL).
    죽으면 다시 켜지 않음 (같은 추종 중 반복 시작 방지). want 가 거짓이 됐다가 다시 참이 되면 다시 켬"""
    def __init__(self, io, folder, label, on_text, off_text):
        self.io, self.folder, self.label = io, os.path.expanduser(folder), label
        self.on_text, self.off_text = on_text, off_text
        self.proc, self.kill_at, self.done = None, None, False

    def tick(self, want, cmd_fn):
        p = self.proc
        if p is not None and p.poll() is not None:
            self.io.log(f'{self.label} 꺼짐 (exit {p.returncode})')
            self.proc, self.kill_at, p = None, None, None
        if want and p is None and not self.done:
            cmd = cmd_fn()
            self.io.log(f'{self.on_text} → {self.label} 켬: {" ".join(cmd)} ({self.folder})')
            self.proc = subprocess.Popen(cmd, cwd=self.folder, start_new_session=True)
            self.done = True
        elif not want:
            self.done = False
            if p is not None and self.kill_at is None:
                self.io.log(f'{self.off_text} → {self.label} 끔 (Ctrl+C)')
                self._signal(signal.SIGINT)
                self.kill_at = (time.monotonic() + 5.0, signal.SIGTERM)
            elif p is not None and time.monotonic() >= self.kill_at[0]:
                self._signal(self.kill_at[1])
                self.kill_at = (time.monotonic() + 3.0, signal.SIGKILL)

    def _signal(self, sig):
        try:
            os.killpg(self.proc.pid, sig)
        except ProcessLookupError:
            pass

    def close(self):
        """오케스트레이터가 꺼질 때: 켜져 있으면 Ctrl+C 하고 최대 8초 기다림"""
        if self.proc is None or self.proc.poll() is not None:
            return
        self._signal(signal.SIGINT)
        try:
            self.proc.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            self._signal(signal.SIGTERM)
            try:
                self.proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                self._signal(signal.SIGKILL)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ns', required=True, help='로봇 이름표 (mate4)')
    ap.add_argument('--robot-id', type=int, default=0, help='기본: 이름표의 숫자 (mate4 → 4)')
    ap.add_argument('--config', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), 'move_config.yaml'))
    ap.add_argument('--check', action='store_true', help='연결 확인만 하고 종료')
    ap.add_argument('--rate', type=float, default=10.0)
    ap.add_argument('--map-frame', default='map')
    ap.add_argument('--base-frame', default='base_footprint')
    ap.add_argument('--trace-dir', default='move_trace')
    ap.add_argument('--follow-dir', default='',
                    help='추종 폴더 (person_following_v3/photo). 주면 FM 이 "앞에 서세요" 를 띄울 때 카메라 전송 (cam_udp.py) 을, '
                         'FM 추종 START 때 추종 프로그램 (run.sh) 을 켜고, 추종이 끝나면 둘 다 끔 (12-17)')
    ap.add_argument('--fm-host', default='fmserver.local', help='카메라 사진 보낼 FM 서버 (--follow-dir 와 같이)')
    args = ap.parse_args()
    rid = args.robot_id or int((re.findall(r'\d+', args.ns) or ['0'])[-1])
    if not 1 <= rid <= 255:
        raise SystemExit('robot_id 를 알 수 없음: --robot-id 를 주세요')

    cfg, bays = mc.load_config(args.config)       # 설정 오타는 ROS 켜기 전에 바로 에러
    print(f'설정 {args.config}: 칸 {len(bays or {})}개, 비전 길 {len(cfg["vision_edges"])}개, '
          f'robot_id {rid}, /{args.ns}/move_cmd → /{args.ns}/move_status')
    for (a, b) in cfg['vision_edges']:
        print(f'  비전 길 {a} → {b}')

    rclpy.init()
    io = MoveIO(args.map_frame, args.base_frame, f'/{args.ns}/cmd_vel', args.ns, rid)
    # path 모드 돈 뒤 방향 확인(turn_check)도 라이다 감시기의 스캔 · 지도를 씀 → 감시를 안 켜도 준비만
    # 12-16 jiu: path 모드 제자리 회전 중 라이다 감시(path_turn_guard)도 감시기 스캔 · 지도를 씀
    if cfg.get('obstacle_stop') or (cfg.get('drive_mode') == 'path' and cfg.get('map_path')
                                    and (cfg.get('path_turn_check') or cfg.get('path_turn_guard') or cfg.get('path_obstacle_stop'))):
        io.setup_obstacle(cfg['map_path'], tuple(cfg['footprint']), fixtures=cfg['obstacle_fixtures'])
    executor = SingleThreadedExecutor()
    executor.add_node(io)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    stop_flag = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop_flag.set())
    runner = mc.MoveRunner(cfg, bays, robot_id=rid)
    from call_server import LocalServer
    local = LocalServer(io, runner, cfg)
    from call_server import LocalServer
    local = LocalServer(io, runner, cfg)
    fproc = cproc = None
    if args.follow_dir:
        fproc = ChildProc(io, args.follow_dir, '추종 프로그램', '추종 시작', '추종 끝')
        cproc = ChildProc(io, args.follow_dir, '카메라 전송', '추종 등록 · 추종 중', '추종 등록 · 추종 끝')
    try:
        orch.check_needs.update(vision=bool(cfg['vision_edges']) or bool(cfg.get('obstacle_avoid')), dock=True, bay=True,
                                cdock=cfg.get('charger_mode') == 'lidar' and bool(cfg.get('chargers')))
        ok = orch.check(io, timeout=5.0 if args.check else 3.0)
        if args.check:
            print('준비 완료' if ok else '빠진 것이 있음')
            return
        if not ok:
            print('[주의] 빠진 것이 있음 — 그 기능이 필요한 명령은 FAILED 로 보고됨')

        run_id = next_run_id(args.trace_dir)
        trace_path = os.path.join(args.trace_dir, f'run_{run_id:02d}.csv')
        new_ev = not os.path.exists('move_events.csv')
        io.log(f'FM 명령 기다림 (run {run_id:02d} → {trace_path})')
        period = 1.0 / args.rate
        t0 = time.monotonic()
        with open(trace_path, 'w', newline='') as tf, open('move_events.csv', 'a', newline='') as ef:
            tw, ew = csv.writer(tf), csv.writer(ef)
            tw.writerow(['t', 'cmd_no', 'type', 'seg', 'kind', 'name', 'phase', 'x', 'y', 'yaw_deg', 'vision', 'note'])
            if new_ev:
                ew.writerow(['time', 'run', 'cmd_no', 'state', 'node', 'message'])
            while rclpy.ok() and not stop_flag.is_set():
                now = time.monotonic()
                for rid_, action, reason, person in io.take_follow():
                    was = runner.follow.state
                    runner.follow_cmd(io, rid_, action, reason, person, now)
                    if runner.follow.state != was:
                        ew.writerow([datetime.now().strftime('%H:%M:%S'), f'{run_id:02d}', '',
                                     f'추종 {mc.F_NAME.get(action, action)}({mc.F_REASON.get(reason, reason)})',
                                     runner.follow.state, person])
                # Keep graph execution and the local-coordinate action mutually exclusive.
                with local.lock:
                    for c in io.take_cmds():
                        if local.claimed:
                            if c.type == mc.STOP:
                                local.stop()
                            else:
                                io.send_status(mc.FAILED, c.cmd_no, runner.last_node or '', 'LOCAL_BUSY')
                            continue
                        if runner.command(io, c, now):
                            ew.writerow([datetime.now().strftime('%H:%M:%S'), f'{run_id:02d}', c.cmd_no,
                                         f'받음 {mc.TYPE_NAME.get(c.type, c.type)}', ' '.join(c.nodes), c.slot_id])
                    if local.claimed:
                        local.tick(now)
                    else:
                        runner.tick(io, now)
                if fproc is not None:
                    following = runner.follow.state in (mc.FollowMode.ENTER, mc.FollowMode.ON)
                    if following:
                        io.registering = False   # 등록 끝 → 이제 추종 상태가 카메라를 붙잡음
                    fproc.tick(following, lambda: ['bash', 'run.sh', '--fms', str(rid), '--ns', '/' + args.ns,
                                                   '--team-nav2', '1', '--fms-start', runner.follow.person or '-'])
                    cproc.tick(following or io.registering,
                               lambda: ['python3', 'cam_udp.py', str(rid), '--to', args.fm_host])
                for state, no, node, msg in runner.events:
                    io.send_status(state, no, node, msg)
                    io.log(f'→ FM #{no} {mc.STATE_NAME[state]} {node} {msg}'.rstrip())
                    ew.writerow([datetime.now().strftime('%H:%M:%S'), f'{run_id:02d}', no, mc.STATE_NAME[state], node, msg])
                    ef.flush()
                runner.events.clear()
                m = runner.mission
                c = m.cur if m else None
                io.publish_status(f'#{runner.cmd.cmd_no} {m.status_text()}' if m else
                                  (runner.follow.text() if runner.follow.active() else 'IDLE'))
                if m is None and runner.follow.active():
                    pose = io.pose()
                    tw.writerow([f'{now - t0:.2f}', '', 'FOLLOW', '', 'follow', runner.follow.person, runner.follow.state,
                                 *([f'{pose[0]:.3f}', f'{pose[1]:.3f}', f'{math.degrees(pose[2]):.1f}'] if pose else ['', '', '']),
                                 '', runner.follow.note])
                if m is not None:
                    pose = io.pose()
                    vt, va = io.vision_status()
                    tw.writerow([f'{now - t0:.2f}', runner.cmd.cmd_no, mc.TYPE_NAME.get(runner.cmd.type, ''),
                                 c.idx + 1 if c else '', c.kind if c else '', c.name if c else '', c.phase if c else '',
                                 *([f'{pose[0]:.3f}', f'{pose[1]:.3f}', f'{math.degrees(pose[2]):.1f}'] if pose else ['', '', '']),
                                 ' '.join(vt.split()[:2]) if vt and va < 1.0 else '', c.note if c else ''])
                time.sleep(max(0.0, period - (time.monotonic() - now)))
    except KeyboardInterrupt:
        pass
    finally:
        local.stop()
        local.stop()
        if fproc is not None:
            fproc.close()
            cproc.close()
        if runner.follow.active():           # 추종용 Nav2 값을 남겨 두지 않게 되돌리고 나감 (최대 follow_param_timeout + 1초)
            runner.follow.leave(io, time.monotonic(), '종료')
            t_end = time.monotonic() + float(cfg.get('follow_param_timeout', 3.0)) + 1.0
            while runner.follow.active() and time.monotonic() < t_end:
                runner.follow.tick(io, time.monotonic())
                time.sleep(0.05)
        runner.stop(io)
        for _ in range(5):
            io.vision_enable(False)
            io.dock_enable(False)
            io.dock_enable(False, topic='cdock')
            io.cmd(0.0, 0.0)
            time.sleep(0.05)
        print('\n정지 후 종료')
        executor.shutdown(timeout_sec=1.0)
        spin.join(timeout=1.0)
        io.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
