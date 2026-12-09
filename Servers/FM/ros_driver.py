"""실제 로봇과 ROS 2 로 주고받기 (farmmate_msgs). 토픽 · 액션 표는 README.md"""
from __future__ import annotations

import json
import math
import os
import queue
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import FollowPath, NavigateThroughPoses
from nav_msgs.msg import Path as NavPath
import os

import graph_path       # 촘촘한 경로 (FM_NAV=follow)

FM_NAV = os.environ.get("FM_NAV", "poses")   # poses (기본) | follow
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_srvs.srv import SetBool

from farmmate_msgs.action import Dock
from farmmate_msgs.msg import BatteryStatus, FollowCommand, LcdDisplay, RobotEvent, RobotPose

BEST = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
RELIABLE = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
EVENT = {RobotEvent.READY: "READY", RobotEvent.BATTERY_LOW: "BATTERY_LOW", RobotEvent.BATTERY_OK: "BATTERY_OK",
         RobotEvent.ESTOP_ON: "ESTOP_ON", RobotEvent.ESTOP_OFF: "ESTOP_OFF"}
FOLLOW = {"START": FollowCommand.START, "UPDATE": FollowCommand.UPDATE, "PAUSE": FollowCommand.PAUSE, "STOP": FollowCommand.STOP}
REASON = {None: 0, "": 0, "NONE": 0, "LOST": 1, "PAUSED": 2, "FOUND": 3, "RESUMED": 4}


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def _load_clearance():
    try:
        return json.load(open(os.environ.get("FM_GRAPH", ""))).get("clearance_cm", {})
    except (OSError, ValueError):
        return {}


CLEAR = _load_clearance()


def _corner_radius(node):
    """좁은 길(벽까지 15 cm 미만) 모퉁이는 반지름 5 cm 로 거의 직각으로, 넓은 곳은 18 cm (팀원 방식)"""
    return 0.05 if node is not None and CLEAR.get(node, 99) < 15 else 0.18


class Bot:
    def __init__(self, rid, home):
        self.id, self.home = rid, home
        self.pose = None                # (x, y, yaw) — 로봇이 MP 로 알려 준 것
        self.no = None                  # 지금 MN 번호
        self.heard = set()              # 처음 받은 메시지 종류 (기록용)


class RosDriver(Node):
    def __init__(self, g, robots: dict[int, str], home_yaw: dict[str, float] | None = None):
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        super().__init__("fm")
        self.g, self.m, self.q = g, None, queue.Queue()
        self.home_yaw = home_yaw or {}      # 충전소마다 바라보는 방향 (그래프 파일의 home_yaw). 없으면 남쪽 (테스트베드)
        self.bots = {i: Bot(i, n) for i, n in robots.items()}
        for b in self.bots.values():
            ns = f"/mate{b.id}"
            self.create_subscription(BatteryStatus, f"{ns}/battery_status", lambda m, b=b: self._on_battery(b, m), BEST)
            self.create_subscription(RobotPose, f"{ns}/robot_pose", lambda m, b=b: self._on_pose(b, m), BEST)
            self.create_subscription(RobotEvent, f"{ns}/robot_event", lambda m, b=b: self._on_event(b, m), RELIABLE)
            b.nav = ActionClient(self, NavigateThroughPoses, f"{ns}/navigate_through_poses")
            b.fp = ActionClient(self, FollowPath, f"{ns}/follow_path")
            b.dock = ActionClient(self, Dock, f"{ns}/dock")
            b.mf = self.create_publisher(FollowCommand, f"{ns}/follow_cmd", RELIABLE)
            b.md = self.create_publisher(LcdDisplay, f"{ns}/display", RELIABLE)
            b.ma = self.create_publisher(PoseWithCovarianceStamped, f"{ns}/initialpose", RELIABLE)
            b.mx = self.create_client(SetBool, f"{ns}/emergency_stop")

    def bind(self, manager):
        self.m = manager

    # ---------- Manager 가 부르는 것 (줄에 넣기만) ----------
    def navigate(self, rid, no, poses, prev=None):
        """prev = (노드, x, y): 방금 '지났다'고 본 노드. FollowPath 에서 아직 거기 못 갔으면 그 점을 경로에 넣어 모퉁이를 안 자름"""
        self.q.put(("nav", rid, no, poses, prev))

    def dock(self, rid, no, direction, slot):
        self.q.put(("dock", rid, no, direction, slot))

    def display(self, rid, text):
        self.q.put(("display", rid, None, text))

    def follow(self, rid, action, reason, person_id, theta, dist):
        self.q.put(("follow", rid, None, action, reason, person_id, theta, dist))

    def estop(self, rid, on):
        self.q.put(("estop", rid, None, on))

    def initial_pose(self, rid):
        self.q.put(("initial", rid, None))

    @property
    def pos(self):                      # 가짜 AI 가 로봇 위치를 볼 때
        return {i: b.pose or (0.0, 0.0, 0.0) for i, b in self.bots.items()}

    # ---------- ROS ----------
    def start(self):
        self.create_timer(0.05, self._work)
        self._ex = SingleThreadedExecutor()
        self._ex.add_node(self)
        self._th = threading.Thread(target=self._ex.spin, daemon=True)
        self._th.start()

    def stop(self):
        self._ex.shutdown()
        self._th.join(3)
        self.destroy_node()
        rclpy.try_shutdown()

    def _first(self, b, kind, **d):
        if kind not in b.heard:
            b.heard.add(kind)
            self.m.robot_heard(b.id, kind, d)

    def _on_battery(self, b, m):
        if m.robot_id != b.id:
            return self.get_logger().warn(f"/mate{b.id}/battery_status 의 robot_id 가 {m.robot_id} (무시)")
        self._first(b, "MB", percent=round(m.percent, 1), voltage=round(m.voltage, 2))
        self.m.on_battery(b.id, m.percent)

    def _on_pose(self, b, m):
        if m.robot_id != b.id:
            return self.get_logger().warn(f"/mate{b.id}/robot_pose 의 robot_id 가 {m.robot_id} (무시)")
        if m.localized:
            b.pose = (m.x, m.y, m.yaw)
        self._first(b, "MP", localized=m.localized, x=round(m.x, 3), y=round(m.y, 3))
        self.m.on_pose(b.id, m.localized, m.x, m.y, m.yaw)

    def _on_event(self, b, m):
        if m.robot_id != b.id:
            return self.get_logger().warn(f"/mate{b.id}/robot_event 의 robot_id 가 {m.robot_id} (무시)")
        name = EVENT.get(m.event, f"알 수 없음 {m.event}")
        self.m.on_robot_event(b.id, name, m.battery)
        if m.event == RobotEvent.READY:
            self._initial(b)

    def _work(self):
        while not self.q.empty():
            kind, rid, no, *a = self.q.get()
            b = self.bots[rid]
            try:
                {"nav": self._nav, "dock": self._dock, "display": self._display, "follow": self._follow,
                 "estop": self._estop, "initial": lambda b, _: self._initial(b)}[kind](b, no, *a)
            except Exception as e:                      # 하나가 잘못돼도 다른 명령은 계속
                self.get_logger().error(f"mate{rid} {kind} 보내기 실패: {e}")

    # ---------- MA 초기 위치 ----------
    def _initial(self, b, *_):
        n = self.g.nodes[b.home]
        m = PoseWithCovarianceStamped()
        m.header.frame_id, m.header.stamp = "map", self.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = n.x, n.y
        yaw = self.home_yaw.get(b.home, -math.pi / 2)
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        for i in (0, 7, 35):
            m.pose.covariance[i] = 0.01
        b.ma.publish(m)
        self.m.robot_sent(b.id, "MA", {"x": n.x, "y": n.y, "yaw": round(yaw, 3)})

    # ---------- MD · MF · MX ----------
    def _display(self, b, _, text):
        m = LcdDisplay()
        m.robot_id, m.text = b.id, text
        m.color = m.led = LcdDisplay.COLOR_YELLOW if "대기" in text else LcdDisplay.COLOR_WHITE
        b.md.publish(m)

    def _follow(self, b, _, action, reason, person_id, theta, dist):
        m = FollowCommand()
        m.robot_id, m.action, m.reason = b.id, FOLLOW[action], REASON.get(reason, 0)
        m.person_id = person_id or ""
        m.theta_deg, m.distance_m = float(theta or 0.0), float(dist or 0.0)
        m.stamp = self.get_clock().now().to_msg()
        b.mf.publish(m)

    def _estop(self, b, _, on):
        if not b.mx.service_is_ready():
            return self.get_logger().error(f"mate{b.id} 비상 정지 서비스가 없음")
        b.mx.call_async(SetBool.Request(data=bool(on)))

    # ---------- MN 이동 ----------
    def _nav(self, b, no, poses, prev=None):
        if FM_NAV == "follow":
            return self._follow_path(b, no, poses, prev)
        goal = NavigateThroughPoses.Goal()
        for _, x, y, yaw in poses:
            p = PoseStamped()
            p.header.frame_id = "map"          # 시각 비움 (시뮬 시계와 달라도 됨)
            p.pose.position.x, p.pose.position.y = x, y
            p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            goal.poses.append(p)
        b.no = no
        if not b.nav.server_is_ready():
            self.get_logger().warn(f"mate{b.id} Nav2 가 안 보임")
            return self.m.nav_result(b.id, no, False)
        b.nav.send_goal_async(goal).add_done_callback(lambda f: self._nav_accepted(b, no, f))

    def _follow_path(self, b, no, poses, prev=None):
        """구간 노드들 → 로봇 지금 자리부터 2 cm 점 경로 (꺾이는 곳 둥글게) → FollowPath
        관제는 노드 10 cm 앞에서 '지남' 으로 보고 다음 구간을 보낸다. 로봇이 아직 그 노드(prev)에 못 갔으면
        prev 를 경로에 넣는다 — 안 넣으면 지금 자리에서 다음 노드로 대각선이 되어 좁은 모퉁이를 잘라 벽에 걸림 (12-07)"""
        pts = [(x, y) for _, x, y, _ in poses]
        names = [n for n, *_ in poses]
        if prev is not None and b.pose:
            pn, px, py = prev
            if math.hypot(b.pose[0] - px, b.pose[1] - py) > 0.02 and \
                    math.hypot(b.pose[0] - pts[0][0], b.pose[1] - pts[0][1]) > math.hypot(px - pts[0][0], py - pts[0][1]) - 0.01:
                pts, names = [(px, py)] + pts, [pn] + names            # 아직 prev 앞 → prev 를 거쳐 감
        if b.pose and math.hypot(b.pose[0] - pts[0][0], b.pose[1] - pts[0][1]) > 0.03:
            pts, names = [b.pose[:2]] + pts, [None] + names
        dense = graph_path.dense_path(pts, radii=[_corner_radius(n) for n in names])
        path = NavPath(); path.header.frame_id = "map"          # 시각 비움 = 로봇이 최신 TF 로 (시뮬 시계와 달라도 됨)
        for (x, y), yaw in zip(dense, graph_path.yaws(dense)):
            p = PoseStamped(); p.header = path.header
            p.pose.position.x, p.pose.position.y = float(x), float(y)
            p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            path.poses.append(p)
        goal = FollowPath.Goal(); goal.path = path
        goal.controller_id, goal.goal_checker_id = "FollowPath", "general_goal_checker"
        b.no = no
        if not b.fp.server_is_ready():
            self.get_logger().warn(f"mate{b.id} follow_path 가 안 보임")
            return self.m.nav_result(b.id, no, False)
        b.fp.send_goal_async(goal).add_done_callback(lambda f: self._nav_accepted(b, no, f))

    def _nav_accepted(self, b, no, f):
        h = f.result()
        if h is None or not h.accepted:
            return self.m.nav_result(b.id, no, False)
        self.m.nav_accepted(b.id, no)
        h.get_result_async().add_done_callback(lambda r: self.m.nav_result(b.id, no, r.result() is not None and r.result().status == GoalStatus.STATUS_SUCCEEDED))

    # ---------- MK 도킹 ----------
    def _dock(self, b, no, direction, slot):
        goal = Dock.Goal()
        goal.robot_id, goal.direction, goal.slot_id = b.id, Dock.Goal.IN if direction == "IN" else Dock.Goal.OUT, slot
        if not b.dock.server_is_ready():
            return self.m.dock_result(b.id, no, False, "로봇 도킹 기능이 안 보임")
        b.dock.send_goal_async(goal).add_done_callback(lambda f: self._dock_accepted(b, no, f))

    def _dock_accepted(self, b, no, f):
        h = f.result()
        if h is None or not h.accepted:
            return self.m.dock_result(b.id, no, False, "로봇이 거절")
        self.m.dock_accepted(b.id, no)

        def done(r):
            res = r.result()
            ok = res is not None and res.status == GoalStatus.STATUS_SUCCEEDED and res.result.success
            self.m.dock_result(b.id, no, ok, "" if ok else (res.result.message if res is not None else "답 없음"))
        h.get_result_async().add_done_callback(done)
