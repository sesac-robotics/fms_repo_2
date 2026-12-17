#!/usr/bin/env python3
"""
[로봇(Pinky Pro)에서 실행] 오케스트레이터 v1 — Nav2 ↔ 비전 주행 전환

경로 파일(YAML)의 구간을 차례로 실행:  nav(Nav2) → align(제자리 회전) → vision(비전 주행) → nav ...
판단 로직은 orch_core.py, 이 파일은 ROS 연결(액션·TF·토픽)과 기록만 담당.

미리 띄워 둘 것 (로봇 터미널 각각):
  ① ros2 launch pinky_bringup bringup_robot.launch.xml
  ② ros2 launch pinky_navigation bringup_launch.xml map:=<맵>.yaml   (+ RViz 등에서 초기 위치 지정)
  ③ ros2 launch pinky_aruco_parking picamera2.launch.xml
  ④ cd ~/path_follow && python3 path_follow_onboard.py --model path_v4.onnx --scan-front-deg 180 --robot-half-width 0.05
     (※ --max-time 쓰지 말 것. 하트비트는 이제 오케스트레이터가 보냄 → PC의 pc_monitor Space 누르지 말 것)

사용법:
  python3 orchestrator.py route.yaml --check        # 연결 확인만 (TF 위치, Nav2, 비전 노드)
  python3 orchestrator.py route.yaml                # 계획 출력 → Enter 로 시작, Ctrl+C 로 중단
  python3 orchestrator.py route.yaml --start-at 3   # 3번 구간부터
  python3 orchestrator.py route_sim.yaml --sim      # Gazebo (PC ~/pinky/sim_farm, 가짜 비전 노드)
  python3 orchestrator.py route_bay.yaml --ns mate4 # mate4 (토픽·액션·서비스·TF 모두 /mate4/…, 12-09)

토픽:
  발행  [/<ns>]/path_follow/enable (Bool, 비전 구간에서만 10Hz, 12-17 이름표 아래로), [/<ns>]/path_follow/warm (Bool, 라이다로 서서 비켜 가기를 기다리는 동안 — 12-17), /dock/enable (Bool, 도킹 구간에서만), /cmd_vel (align·drive·정지용),
        /orch/status (String)
  구독  [/<ns>]/path_follow/status, /dock/status (String)
  액션  navigate_to_pose (Nav2)   서비스  /global_costmap/clear_entirely_global_costmap, /local_costmap/...
기록:
  orch_trace/run_XX.csv (0.1초마다 위치·구간·비전 상태), orch_runs.csv (회차 요약)
"""
import argparse
import csv
import math
import os
import signal
import threading
import time
from datetime import datetime

import rclpy
import rclpy.time
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav2_msgs.action import FollowPath, NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Bool, String
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Path as NavPath
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener

import orch_core as core

NAV_STATUS = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
              GoalStatus.STATUS_CANCELED: 'CANCELED'}


class RosIO(Node):
    def __init__(self, map_frame, base_frame, cmd_topic, sim=False, ns=''):
        # --sim: Gazebo 시계(/clock)를 씀 → Nav2 목표 시각 등이 시뮬레이터와 맞음
        super().__init__('orchestrator',
                         parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, bool(sim))])
        self.sim = bool(sim)
        self.map_frame, self.base_frame = map_frame, base_frame
        self.pre = pre = f'/{ns}' if ns else ''        # 로봇 이름표 (mate4 → /mate4/…, 12-09)
        self.lock = threading.Lock()
        self.tf_buf = Buffer()
        if ns:
            # TransformListener 는 /tf 만 들음 → /mate4/tf, /mate4/tf_static 을 직접 받아 넣음
            self.tf_listener = None
            self.create_subscription(TFMessage, f'{pre}/tf', self._on_tf, QoSProfile(depth=100))
            self.create_subscription(TFMessage, f'{pre}/tf_static', self._on_tf_static,
                                     QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                                reliability=ReliabilityPolicy.RELIABLE))
        else:
            self.tf_listener = TransformListener(self.tf_buf, self)
        self.nav = ActionClient(self, NavigateToPose, f'{pre}/navigate_to_pose' if ns else 'navigate_to_pose')
        # 12-16: path 구간 — controller_server 의 FollowPath 를 직접 (그래프 경로, bt_navigator 안 거침)
        self.fp = ActionClient(self, FollowPath, f'{pre}/follow_path' if ns else 'follow_path')
        self.path_pub = self.create_publisher(NavPath, f'{pre}/orch/path', 1)     # RViz 확인용 (보낸 경로)
        self.goal_handle = None
        self.nav_state = None          # None / 'PENDING' / 'ACTIVE' / 결과 문자열
        self.cmd_pub = self.create_publisher(Twist, cmd_topic, 10)
        # 12-17 jiu: 비전 토픽을 로봇 이름표 아래로 (/mate1/path_follow/…). 예전엔 /path_follow/… 하나라 같은 도메인에서
        #   두 대가 비켜 가기를 켜면 한 대의 허가(enable)로 다른 로봇 비전도 움직이고, 상태도 섞였음. 이름표 없이 켜면 예전 그대로
        vt = f'{pre}/path_follow' if ns else '/path_follow'
        self.en_pub = self.create_publisher(Bool, f'{vt}/enable', 10)
        self.warm_pub = self.create_publisher(Bool, f'{vt}/warm', 10)   # 12-17 jiu: 비전 --idle 준비 신호
        self.st_pub = self.create_publisher(String, f'{pre}/orch/status', 10)
        self.v_text, self.v_t = None, 0.0
        self.create_subscription(String, f'{vt}/status', self.on_vstatus, 10)
        self.dock_en_pub = self.create_publisher(Bool, f'{pre}/dock/enable', 10)
        self.dock_bay_pub = self.create_publisher(String, f'{pre}/dock/bay', 10)
        self.d_text, self.d_t = None, 0.0
        self.create_subscription(String, f'{pre}/dock/status', self.on_dstatus, 10)
        # 12-14: 충전 칸 V 도킹 노드 (dock.py --target park --topic cdock). 도킹 구간 topic='cdock'
        self.dk2 = {}
        for tp in ('cdock',):
            box = dict(en=self.create_publisher(Bool, f'{pre}/{tp}/enable', 10),
                       bay=self.create_publisher(String, f'{pre}/{tp}/bay', 10), text=None, t=0.0)
            self.create_subscription(String, f'{pre}/{tp}/status',
                                     lambda msg, b=box: self._on_dstatus2(b, msg), 10)
            self.dk2[tp] = box
        self.clear_clients = [self.create_client(ClearEntireCostmap, s) for s in
                              (f'{pre}/global_costmap/clear_entirely_global_costmap',
                               f'{pre}/local_costmap/clear_entirely_local_costmap')]

    def _on_tf(self, m):
        for t in m.transforms:
            try:
                self.tf_buf.set_transform(t, 'orch')
            except Exception:
                pass

    def _on_tf_static(self, m):
        for t in m.transforms:
            try:
                self.tf_buf.set_transform_static(t, 'orch')
            except Exception:
                pass

    # ---- 위치 ----
    def pose(self):
        try:
            t = self.tf_buf.lookup_transform(self.map_frame, self.base_frame, rclpy.time.Time())
        except Exception:
            return None
        tr, q = t.transform.translation, t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return tr.x, tr.y, yaw

    def odom_pose(self):
        """odom 기준 위치 (기록용). Gazebo 에서는 거의 정답 → AMCL 오차 확인에 씀."""
        try:
            t = self.tf_buf.lookup_transform('odom', self.base_frame, rclpy.time.Time())
        except Exception:
            return None
        return t.transform.translation.x, t.transform.translation.y

    # ---- Nav2 ----
    def nav_ready(self):
        return self.nav.server_is_ready()

    def nav_send(self, x, y, yaw):
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = self.map_frame
        g.pose.header.stamp = self.get_clock().now().to_msg()
        g.pose.pose.position.x, g.pose.pose.position.y = float(x), float(y)
        g.pose.pose.orientation.z = math.sin(yaw / 2.0)
        g.pose.pose.orientation.w = math.cos(yaw / 2.0)
        with self.lock:
            self.nav_state, self.goal_handle = 'PENDING', None
        self.nav.send_goal_async(g).add_done_callback(self._on_goal)

    def path_ready(self):
        return self.fp.server_is_ready()

    def _path_goal(self, poses, controller, checker='general_goal_checker'):
        from geometry_msgs.msg import PoseStamped
        g = FollowPath.Goal()
        g.path.header.frame_id = self.map_frame
        g.path.header.stamp = self.get_clock().now().to_msg()
        for x, y, yaw in poses:
            ps = PoseStamped()
            ps.header = g.path.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
            g.path.poses.append(ps)
        g.controller_id = controller
        g.goal_checker_id = checker
        self.path_pub.publish(g.path)
        return g

    def path_send(self, poses, controller='FollowPathGraph', checker='general_goal_checker'):
        """poses = [(x, y, yaw_rad), …] 2cm 경로 (방향 = 로봇이 바라보는 쪽, 후진도). 결과 · 취소는 nav_result / nav_cancel"""
        g = self._path_goal(poses, controller, checker)
        with self.lock:
            self.nav_state, self.goal_handle = 'PENDING', None
        self.fp.send_goal_async(g).add_done_callback(self._on_goal)

    def _on_goal(self, fut):
        gh = fut.result()
        with self.lock:
            if not gh.accepted:
                self.nav_state = 'REJECTED'
                return
            self.goal_handle, self.nav_state = gh, 'ACTIVE'
        gh.get_result_async().add_done_callback(self._on_result)

    def _on_result(self, fut):
        st = fut.result().status
        with self.lock:
            self.nav_state = NAV_STATUS.get(st, f'STATUS_{st}')

    def nav_result(self):
        with self.lock:
            return None if self.nav_state in (None, 'PENDING', 'ACTIVE') else self.nav_state

    def nav_cancel(self):
        with self.lock:
            gh = self.goal_handle
        if gh is not None:
            gh.cancel_goal_async()
            self.log('Nav2 목표 취소 요청')

    def clear_costmaps(self):
        for c in self.clear_clients:
            if c.service_is_ready():
                c.call_async(ClearEntireCostmap.Request())
            else:
                self.log(f'costmap 비우기 서비스 없음: {c.srv_name}')

    # ---- 비전 ----
    def on_vstatus(self, msg):
        with self.lock:
            self.v_text, self.v_t = msg.data, time.monotonic()

    def vision_status(self):
        with self.lock:
            if self.v_text is None:
                return None, math.inf
            return self.v_text, time.monotonic() - self.v_t

    def vision_enable(self, on):
        self.en_pub.publish(Bool(data=bool(on)))

    def vision_warm(self, on):
        """비전 노드(--idle)에 준비 하트비트: 추론만 돌려 영상 · 판단을 채워 둠, 주행은 안 함 (12-17 jiu, 라이다로 선 동안)"""
        self.warm_pub.publish(Bool(data=bool(on)))

    # ---- 도킹 ----
    def on_dstatus(self, msg):
        with self.lock:
            self.d_text, self.d_t = msg.data, time.monotonic()

    def _on_dstatus2(self, box, msg):
        with self.lock:
            box['text'], box['t'] = msg.data, time.monotonic()

    def dock_status(self, topic='dock'):
        with self.lock:
            if topic != 'dock':
                b = self.dk2[topic]
                return (None, math.inf) if b['text'] is None else (b['text'], time.monotonic() - b['t'])
            if self.d_text is None:
                return None, math.inf
            return self.d_text, time.monotonic() - self.d_t

    def dock_enable(self, on, topic='dock'):
        (self.dock_en_pub if topic == 'dock' else self.dk2[topic]['en']).publish(Bool(data=bool(on)))

    def dock_bay(self, name, topic='dock'):
        (self.dock_bay_pub if topic == 'dock' else self.dk2[topic]['bay']).publish(String(data=str(name)))

    # ---- 기타 ----
    def cmd(self, lin, ang):
        t = Twist()
        t.linear.x, t.angular.z = float(lin), float(ang)
        self.cmd_pub.publish(t)

    def publish_status(self, text):
        self.st_pub.publish(String(data=text))

    # ---- 라이다 정지 감시 (12-16, won5 scan_monitor 그대로) ----
    def setup_obstacle(self, map_yaml, footprint=(0.055, -0.177, 0.055), lookahead=0.25, fixtures=(),
                       sensor=(-0.017, 0.0, math.pi)):
        """nav 구간 obstacle: true 를 쓰기 전에 한 번. map_yaml = 지도 (예: map_farm_1cm.yaml),
        footprint = (앞, 뒤(음수), 반폭) m base 기준 (바구니 포함 기본) 또는 꼭짓점 [[x, y], …] (12-16 move_config body), fixtures = [(x, y, r)] 지도에 없는 고정 설비
        (충전 스테이션 V 팔 — 이 원 안 차체 뒤쪽 점은 무시), sensor = base 에서 라이다 (x, y, yaw), 뒤 보고 달림 = π"""
        from nav_msgs.msg import Path as NavPath
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan
        import yaml as _yaml
        from rpp_replay import OccupancyMap1cm
        from scan_monitor import ScanPathMonitor
        with open(map_yaml, encoding='utf-8') as f:
            image = _yaml.safe_load(f)['image']
        occ = OccupancyMap1cm(os.path.join(os.path.dirname(os.path.abspath(map_yaml)), image), map_yaml)
        from path_plan import body_corners
        corners = body_corners(footprint)
        self.mon = ScanPathMonitor(0, corners, occ_map=occ, lookahead=lookahead, fixtures=list(fixtures))
        self.mon_sensor, self.mon_watch, self.mon_goal, self.mon_plan_t = sensor, False, None, None
        self.create_subscription(LaserScan, f'{self.pre}/scan', self._on_mon_scan, qos_profile_sensor_data)
        self.create_subscription(NavPath, f'{self.pre}/plan', self._on_mon_plan, 10)
        xs, ys = [c[0] for c in corners], [c[1] for c in corners]
        self.log(f'라이다 정지 감시 준비: 지도 {os.path.basename(map_yaml)}, 몸 앞 {max(xs) * 100:.1f} 뒤 {min(xs) * 100:.1f} '
                 f'반폭 {max(ys) * 100:.1f}cm ({len(corners)}점), 앞 {lookahead * 100:.0f}cm, 고정 설비 {len(fixtures)}개')

    def _on_mon_scan(self, msg):
        pose = self.pose()
        if pose is None:
            return
        with self.lock:
            self.mon.receive_scan(stamp_ns=msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec,
                                  rx_mono=time.monotonic(), angle_min=msg.angle_min,
                                  angle_increment=msg.angle_increment, range_min=msg.range_min,
                                  range_max=msg.range_max, ranges=msg.ranges, capture_map_pose=pose,
                                  sensor_offset_xy_yaw=self.mon_sensor)

    def _on_mon_plan(self, msg):
        if not self.mon_watch or getattr(self, 'mon_fixed', False) or len(msg.poses) < 2:
            return
        poses = []
        for ps in msg.poses:
            q = ps.pose.orientation
            poses.append((ps.pose.position.x, ps.pose.position.y,
                          math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))))
        with self.lock:
            self.mon.track_path(poses)
            self.mon_plan_t = time.monotonic()

    def _mon_pose(self):
        from scan_monitor import PoseSample
        pose = self.pose()
        if pose is not None:
            with self.lock:
                self.mon.update_pose(PoseSample(self.get_clock().now().nanoseconds, (pose[0], pose[1]), pose[2]))
        return pose

    def obstacle_watch(self, goal, path=None, reverse=False):
        """path (12-16, path 구간) = [(x, y, yaw)] 감시할 경로 — 주면 Nav2 /plan 대신 이것만 (FollowPath 는 /plan 이 안 나옴)"""
        if not hasattr(self, 'mon'):
            raise RuntimeError('obstacle: true 구간인데 setup_obstacle() 을 안 함 (--obstacle-map / move_config obstacle_stop)')
        with self.lock:
            self.mon.clear_tracking()
            self.mon_watch, self.mon_goal, self.mon_plan_t = goal is not None, goal, None
            self.mon_fixed = bool(path) and goal is not None
        self._mon_pose()   # 감시를 쉬는 동안(도킹 등) 멈춰 있던 마지막 위치로 새 경로를 맞추면 '지도 위치 급변'
                           #   (12-16 mate4: 38.8초 전 위치와 21.5cm 차이로 FAIL) → 지금 위치부터 (추적 없음 = 위치만 갱신)
        if self.mon_fixed:
            with self.lock:
                self.mon.track_path(list(path), reverse=bool(reverse))
            self._mon_pose()
        elif goal is not None:
            pose = self.pose()
            if pose is not None:   # Nav2 경로(/plan)가 오기 전까지는 지금 자리 → 목표 직선
                n = max(2, int(math.hypot(goal[0] - pose[0], goal[1] - pose[1]) / 0.02) + 1)
                yaw = math.atan2(goal[1] - pose[1], goal[0] - pose[0])
                line = [(pose[0] + (goal[0] - pose[0]) * i / (n - 1), pose[1] + (goal[1] - pose[1]) * i / (n - 1), yaw)
                        for i in range(n)]
                with self.lock:
                    self.mon.track_path(line)
            self._mon_pose()

    def obstacle_check(self, now):
        if not self.mon_watch:
            return None
        self._mon_pose()
        with self.lock:
            self.mon_last = self.mon.evaluate(time.monotonic(), self.get_clock().now().nanoseconds)
            if self.mon_last and self.mon.last_hit:
                return f'{self.mon_last} ({self.mon.last_hit})'
            return self.mon_last

    def obstacle_clear(self, now):
        if not self.mon_watch:
            return False
        self._mon_pose()
        with self.lock:
            t_ns = self.get_clock().now().nanoseconds
            self.mon_last = self.mon.evaluate(time.monotonic(), t_ns)
            return self.mon.ready_to_resume(time.monotonic(), t_ns)

    def heading_check(self, since):
        """돈 뒤 라이다로 방향 확인 (12-16 R4, turn_check). since = 멈춘 시각(monotonic).
        반환: None = 못 함(감시 준비 안 됨) / 'wait' = 멈춘 뒤 새 스캔 아직 / (고칠 각 rad 또는 None, 정보 문자열)"""
        if not hasattr(self, 'mon') or self.mon.known is None:
            return None
        with self.lock:
            sd, rx = self.mon.scan_data, self.mon.scan_rx_mono
            if sd is None or rx < since + 0.6:
                return 'wait'
            sd = dict(sd)
        from turn_check import heading_error
        fix, now_s, best_s, best_d = heading_error(sd, self.mon.bounds, self.mon.known)
        return fix, f'점수 {now_s} → {best_d:+d}° 에서 {best_s}' if now_s is not None else '점 부족'

    def sweep_check(self, yaw_from, yaw_to, foot=None):
        """제자리 회전 중 라이다 감시 (12-16 jiu). 몸(foot)이 yaw_from → yaw_to 로 돌며 쓸고 가는 자리에
        지도에 없는 라이다 점이 있으면 이유, 비었으면 None. 감시기가 없으면 None (예전처럼 지도만 봄)"""
        if not hasattr(self, 'mon'):
            return None
        pose = self.pose()
        if pose is None:
            return None
        with self.lock:
            sd, rx = self.mon.scan_data, self.mon.scan_rx_mono
        if sd is None or time.monotonic() - rx > 0.6:
            return '라이다 수신 지연'
        from path_plan import sweep_hits
        try:
            mx, my = self.mon._project_scan(sd)
        except RuntimeError as e:
            return str(e)
        if self.mon.known is not None and mx.size:
            keep = self.mon._unknown_mask(mx, my)
            mx, my = mx[keep], my[keep]
        hit = sweep_hits(mx, my, pose, yaw_from, yaw_to, foot)
        return None if hit is None else f'회전 자리의 장애물 감지 ({hit})'

    def set_heading(self, yaw):
        """AMCL 에 지금 자리 · 고친 방향을 알려 줌 (/initialpose)"""
        from geometry_msgs.msg import PoseWithCovarianceStamped
        pose = self.pose()
        if pose is None:
            return False
        if not hasattr(self, 'ip_pub'):
            self.ip_pub = self.create_publisher(PoseWithCovarianceStamped, f'{self.pre}/initialpose', 10)
        m = PoseWithCovarianceStamped()
        m.header.frame_id = self.map_frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = float(pose[0]), float(pose[1])
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        for i in (0, 7):
            m.pose.covariance[i] = 0.0025
        m.pose.covariance[35] = 0.01
        self.ip_pub.publish(m)
        return True

    def obstacle_is_object(self):
        with self.lock:
            return getattr(self, 'mon_last', None) == '진행 경로의 장애물 감지'

    def obstacle_hit_xy(self):
        """마지막으로 막은 장애물 점 (지도 x, y) — 진행 경로에서 본 것만. 없으면 None (12-16 044, 비켜 가기 끝 판단)"""
        with self.lock:
            if getattr(self, 'mon_last', None) != '진행 경로의 장애물 감지':
                return None
            return getattr(self.mon, 'last_hit_xy', None)

    def log(self, text):
        self.get_logger().info(text)


check_needs = {}   # main 에서 경로에 있는 구간 종류로 채움 (vision / dock)


def check(io, timeout=5.0):
    """연결 확인: TF 위치, Nav2 액션 서버, costmap 비우기 서비스, 비전 노드 상태."""
    t0 = time.monotonic()
    pose = None
    while time.monotonic() - t0 < timeout:
        pose = io.pose()
        if pose and io.nav_ready() and (io.vision_status()[0] is not None or not check_needs.get('vision', True)) \
                and (io.dock_status()[0] is not None or not check_needs.get('dock')):
            break
        time.sleep(0.2)
    ok = True

    def line(good, text, required=True):
        nonlocal ok
        if required:
            ok &= good
        print(('  [OK]   ' if good else ('  [없음] ' if required else '  [주의] ')) + text)

    print('연결 확인')
    line(pose is not None, f'TF {io.map_frame}→{io.base_frame}' +
         (f'  x={pose[0]:.2f} y={pose[1]:.2f} yaw={math.degrees(pose[2]):.0f}°' if pose else
          '  (Nav2·AMCL 실행 + 초기 위치 지정 필요)'))
    line(io.nav_ready(), f'Nav2 액션 서버 {io.pre}/navigate_to_pose')
    for c in io.clear_clients:
        line(c.service_is_ready(), f'서비스 {c.srv_name} (없어도 동작, 앞 구간 장애물이 costmap 에 남을 수 있음)',
             required=False)
    text, age = io.vision_status()
    line(text is not None, '비전 노드 /path_follow/status' + (f'  "{text[:60]}" ({age:.1f}s 전)' if text else
                                                         '  (path_follow_onboard.py 실행 필요)'),
         required=check_needs.get('vision', True))
    if check_needs.get('dock'):
        dt, da = io.dock_status()
        line(dt is not None, f'도킹 노드 {io.pre}/dock/status' + (f'  "{dt[:70]}" ({da:.1f}s 전)' if dt else
                                                                 '  (dock.py --remote 실행 필요)'))
        if check_needs.get('bay'):
            line(dt is not None and core.dock_status_bay(dt) is not None,
                 '도킹 노드가 지정 칸을 받는지 (상태에 bay=…)' + ('' if dt is None or core.dock_status_bay(dt) is not None
                                                          else '  → dock.py --remote --target bay --ns … 로 다시'))
    if check_needs.get('cdock'):
        dt, da = io.dock_status('cdock')
        line(dt is not None, f'충전 V 도킹 노드 {io.pre}/cdock/status' + (f'  "{dt[:70]}" ({da:.1f}s 전)' if dt else
                                                                        '  (launch charger_v:=true 필요)'))
    # 같은 프레임 TF 를 두 곳에서 보내면 TF_OLD_DATA (예: 같은 도메인의 실제 로봇, 안 꺼진 Gazebo)
    for topic, expect_one in (('/clock', True), (f'{io.pre}/tf', False)):
        try:
            names = sorted({i.node_namespace.rstrip('/') + '/' + i.node_name
                            for i in io.get_publishers_info_by_topic(topic)})
        except Exception:
            continue
        good = len(names) >= 1 and (len(names) == 1 or not expect_one)
        line(good, f'{topic} 발행 노드 {len(names)}개: {", ".join(names) or "-"}', required=expect_one and io.sim)
    print('  ※ /tf 목록에 실제 핑키 노드가 보이거나 /clock 이 2개 이상이면 → 다른 로봇·시뮬레이터가 같은 도메인에 있음')
    return ok


def next_run_id(trace_dir):
    os.makedirs(trace_dir, exist_ok=True)
    n = 1
    while os.path.exists(os.path.join(trace_dir, f'run_{n:02d}.csv')):
        n += 1
    return n


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('route', help='경로 파일 (YAML)')
    ap.add_argument('--check', action='store_true', help='연결 확인만 하고 종료')
    ap.add_argument('--start-at', type=int, default=1, help='N번 구간부터 시작 (1부터)')
    ap.add_argument('--yes', action='store_true', help='Enter 기다리지 않고 바로 시작')
    ap.add_argument('--rate', type=float, default=10.0, help='판단 주기 (Hz)')
    ap.add_argument('--cmd-topic', default=None, help='align·정지 명령 토픽 (기본 /cmd_vel, --ns 면 /<ns>/cmd_vel)')
    ap.add_argument('--ns', default='', help='로봇 이름표 (예: mate4 → /mate4/navigate_to_pose, /mate4/tf, /mate4/dock/… )')
    ap.add_argument('--trace-dir', default='orch_trace')
    ap.add_argument('--sim', action='store_true', help='Gazebo 시뮬레이션 (use_sim_time)')
    ap.add_argument('--force', action='store_true', help='연결 확인에 [없음] 이 있어도 시작')
    ap.add_argument('--obstacle-map', default=None,
                    help='nav 구간 obstacle: true 용 지도 yaml (예: map_farm_1cm.yaml). 지도에 없는 라이다 점만 장애물')
    ap.add_argument('--footprint', type=float, nargs=3, default=(0.055, -0.177, 0.055), metavar=('FRONT', 'REAR', 'HALF'),
                    help='라이다 정지 감시 몸 (m, base 기준). 기본 = 바구니 포함 (뒤 16cm + 라이다 1.7cm)')
    args = ap.parse_args()
    if args.cmd_topic is None:
        args.cmd_topic = f'/{args.ns}/cmd_vel' if args.ns else '/cmd_vel'

    frames, segs = core.load_route(args.route)   # 오타는 ROS 켜기 전에 바로 에러
    if not 1 <= args.start_at <= len(segs):
        raise SystemExit(f'--start-at 은 1~{len(segs)}')
    print(f'경로 {args.route}  (frame {frames["map"]} → {frames["base"]})')
    for s in segs:
        mark = '  ' if s.idx + 1 >= args.start_at else '건너뜀 '
        print(f'  {mark}{s.idx + 1}. {s.kind:6s} {s.name}: {core.describe(s)}')

    kinds = {s.kind for s in segs}
    check_needs.update(vision='vision' in kinds, dock='dock' in kinds,
                       bay=any(s.kind == 'dock' and s.p.get('bay') for s in segs))
    watch = any(s.kind == 'nav' and s.p.get('obstacle') for s in segs)
    if watch and not args.obstacle_map:
        raise SystemExit('nav 구간에 obstacle: true 가 있음 → --obstacle-map <지도 yaml> 필요')
    if any(s.kind == 'nav' and s.p.get('avoid') for s in segs):
        check_needs['vision'] = True      # 비켜 가기는 비전 노드(--lidar-guard --avoid-planner)가 있어야 함
    rclpy.init()
    io = RosIO(frames['map'], frames['base'], args.cmd_topic, sim=args.sim, ns=args.ns)
    if watch:
        io.setup_obstacle(args.obstacle_map, tuple(args.footprint))
    executor = SingleThreadedExecutor()
    executor.add_node(io)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    stop_flag = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop_flag.set())

    mission = None
    try:
        if args.check:
            ok = check(io)
            print('준비 완료' if ok else '빠진 것이 있음')
            return
        if not args.yes:
            if not check(io, timeout=3.0) and not args.force:
                print('\n[없음] 항목이 있어서 시작하지 않음. 고친 뒤 다시 실행 (무시하고 시작: --force)')
                return
            input('\nEnter 로 시작 (Ctrl+C 취소) ')

        run_id = next_run_id(args.trace_dir)
        trace_path = os.path.join(args.trace_dir, f'run_{run_id:02d}.csv')
        started = datetime.now().strftime('%Y-%m-%d %H:%M:%S')
        mission = core.Mission(segs, start_at=args.start_at - 1)
        period = 1.0 / args.rate
        t_start = time.monotonic()
        io.log(f'run {run_id:02d} 시작 → {trace_path}')
        with open(trace_path, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t', 'seg', 'type', 'name', 'phase', 'x', 'y', 'yaw_deg', 'vision', 'note', 'odom_x', 'odom_y'])
            result = core.RUNNING
            try:
                while rclpy.ok() and not stop_flag.is_set():
                    now = time.monotonic()
                    result = mission.tick(io, now)
                    io.publish_status(mission.status_text())
                    pose = io.pose()
                    c = mission.cur
                    vtext, vage = io.vision_status()
                    xy = [f'{pose[0]:.3f}', f'{pose[1]:.3f}', f'{math.degrees(pose[2]):.1f}'] if pose else ['', '', '']
                    w.writerow([f'{now - t_start:.2f}',
                                c.idx + 1 if c else '', c.kind if c else '', c.name if c else '',
                                c.phase if c else '', *xy,
                                ' '.join(vtext.split()[:2]) if vtext and vage < 1.0 else '',
                                c.note if c else '',
                                *([f'{v:.3f}' for v in op] if (op := io.odom_pose()) else ['', ''])])
                    if result != core.RUNNING:
                        break
                    time.sleep(max(0.0, period - (time.monotonic() - now)))
            except KeyboardInterrupt:
                print('\nCtrl+C')
            if result == core.RUNNING:
                mission.abort(io)
                result = 'ABORT'
                io.log('중단 — 현재 구간 정지')
        total = time.monotonic() - t_start
        print(f'\n결과: {result}  ({total:.1f}s)')
        for idx, kind, name, r, dt, note in mission.results:
            print(f'  {idx + 1}. {kind:6s} {name}: {r} {dt:.1f}s {note}')
        failed = next((x for x in mission.results if x[3] != core.DONE), None)
        new = not os.path.exists('orch_runs.csv')
        with open('orch_runs.csv', 'a', newline='') as f:
            w = csv.writer(f)
            if new:
                w.writerow(['run', 'started', 'route', 'start_at', 'result', 'total_s', 'stopped_at', 'note'])
            w.writerow([f'{run_id:02d}', started, args.route, args.start_at, result, f'{total:.1f}',
                        f'{failed[0] + 1}.{failed[1]} {failed[2]}' if failed else '',
                        failed[5] if failed else ''])
    except KeyboardInterrupt:
        if mission is not None and mission.state == core.RUNNING:
            mission.abort(io)
            print('\n중단 — 현재 구간 정지')
    finally:
        for _ in range(5):              # 무엇을 하던 중이든 정지
            io.vision_enable(False)
            io.dock_enable(False)
            io.cmd(0.0, 0.0)
            time.sleep(0.05)
        executor.shutdown(timeout_sec=1.0)   # 수신 스레드를 먼저 멈춤 (안 하면 종료 때 core dump)
        spin_thread.join(timeout=1.0)
        io.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
