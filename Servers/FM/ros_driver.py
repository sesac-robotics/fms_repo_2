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
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist, Vector3
from nav2_msgs.action import FollowPath, NavigateThroughPoses
from nav_msgs.msg import Path as NavPath
import os

import graph_path       # 촘촘한 경로 (FM_NAV=follow)

FM_NAV = os.environ.get("FM_NAV", "poses")   # (FM_LINK=nav2 일 때) poses (기본) | follow
FM_LINK = os.environ.get("FM_LINK", "cmd")   # cmd (기본) = 노드 순서만 move_cmd 로, 주행 · 도킹은 로봇이 · nav2 = FM 이 Nav2 · Dock 액션을 직접 (옛 방식, 시뮬)
#   035: follow = 026 로봇 연결. 주행은 FollowPath(2cm 경로, 후진은 FollowPathReverse), 선반 칸은 운전팀 dock.py 토픽(/<ns>/dock/…),
#        충전 칸 들어가기는 충전 V 라이다 도킹(/<ns>/cdock/…), 충전 칸 나오기는 곧게 빼냄(cmd_vel). 관제 규칙 · 교통은 main 그대로
FOLLOW_LINK = FM_LINK == "follow"
SCAN_GUARD = FOLLOW_LINK and os.environ.get("FM_SCAN_GUARD", "0") == "1"
FM_DOCK_TIMEOUT = float(os.environ.get("FM_DOCK_TIMEOUT", "120"))      # 026: 도킹 한 번 최대 초
FM_CHARGER_DOCK = os.environ.get("FM_CHARGER_DOCK", "lidar")          # 026: lidar = 충전 V 라이다 도킹 · off = 충전 칸 앞에서 끝 (시험용)
POSE_STALE_S = float(os.environ.get("FM_POSE_STALE_S", "0.8"))       # 041: 충전 칸 출입 중 위치가 이만큼 안 오면 멈춤
POSE_LOST_FAIL_S = float(os.environ.get("FM_POSE_LOST_FAIL_S", "8"))   # 041: 이만큼 계속 안 오면 실패
CHARGER_EXIT_V = float(os.environ.get("FM_CHARGER_EXIT_V", "0.03"))    # 026: 충전 칸 곧게 나오기 속도 (m/s)
CHARGER_EXIT_MAX = 0.30                                                # 충전 칸 → 접근 노드 최대 (팀 charger_out_max, C4 → CA4 18.6cm)
TURN_FIRST_DEG = float(os.environ.get("FM_TURN_FIRST_DEG", "30"))     # 041: 그래프 주행 시작 방향이 이보다 틀리면 제자리에서 먼저 돎 (0 = 끔)
ARC_FIT = os.environ.get("FM_ARC_FIT", "1") == "1"                     # 041: 모퉁이마다 지도로 통로 폭에 맞는 호 반지름 (arc_fit.py)
LONG_ARC = os.environ.get("FM_LONG_ARC", "1") == "1"                   # 041: 짧은 구간 옆 모퉁이 호를 0.45 로 자르지 않음 (지도 확인 후)
TURN_NEAR_M = 0.08                                                     # 041: 노드에서 이 안이면 노드를 다시 거치지 않고 돌아서 바로 감
TURN_AHEAD_M = 0.15                                                    # 041: 돌 방향 = 경로에서 이만큼 앞 점 쪽
TURN_W = float(os.environ.get("FM_TURN_W", "0.2"))                      # 041: 먼저 돌기 최대 각속도 rad/s (12-16 mate4 0.5 에서 미끄러짐)
TURN_CHECK = os.environ.get("FM_TURN_CHECK", "1") == "1"               # 041: 돈 뒤 라이다로 실제 방향 확인 · 고침
TURN_CHECK_MAX = 2                                                     # 고쳐서 다시 도는 최대 횟수
TURN_FIRST_S = 45.0                                                    # 먼저 돌기 최대 초
EXIT_FWD_DEG = float(os.environ.get("FM_EXIT_FWD_DEG", "20"))         # 041: 출차 직후 다음 노드가 이 각도 안 정면이면 바로 전진 (0 = 끔)
NAV_ACCEPT_S = float(os.environ.get("FM_NAV_ACCEPT_S", "8"))          # 026: 주행 목표 수락 응답을 기다리는 최대 초 (재부팅 직후 Nav2)
REV_CONTROLLER = os.environ.get("FM_REV_CONTROLLER", "FollowPathReverse")
REV_CHECKER = os.environ.get("FM_REV_GOAL_CHECKER", "reverse_goal_checker")
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool

from farmmate_msgs.action import Dock
from farmmate_msgs.msg import BatteryStatus, FollowCommand, LcdDisplay, MoveCommand, MoveStatus, RobotEvent, RobotPose

BEST = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
RELIABLE = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
EVENT = {RobotEvent.READY: "READY", RobotEvent.BATTERY_LOW: "BATTERY_LOW", RobotEvent.BATTERY_OK: "BATTERY_OK",
         RobotEvent.ESTOP_ON: "ESTOP_ON", RobotEvent.ESTOP_OFF: "ESTOP_OFF"}
FOLLOW = {"START": FollowCommand.START, "UPDATE": FollowCommand.UPDATE, "PAUSE": FollowCommand.PAUSE, "STOP": FollowCommand.STOP}
MOVE_STATE = {MoveStatus.ACCEPTED: "ACCEPTED", MoveStatus.PASSED: "PASSED", MoveStatus.ARRIVED: "ARRIVED",
              MoveStatus.DONE: "DONE", MoveStatus.FAILED: "FAILED"}
REASON = {None: 0, "": 0, "NONE": 0, "LOST": 1, "PAUSED": 2, "FOUND": 3, "RESUMED": 4,
          "YIELD": 5}   # 5 = 비켜 서기 (12-10): PAUSE+5 = 줄 한쪽으로 붙어 멈춤, START+5 = 비켜 섬 끝 · 다시 따라감. FollowCommand.msg 에 REASON_YIELD=5 추가 필요 (로봇 팀)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def _load_clearance():
    try:
        return json.load(open(os.environ.get("FM_GRAPH", ""))).get("clearance_cm", {})
    except (OSError, ValueError):
        return {}


CLEAR = _load_clearance()


def _load_base_offset():
    try:
        return float(json.load(open(os.environ.get("FM_GRAPH", ""))).get("base_offset_m", 0.0))
    except (OSError, ValueError, TypeError):
        return 0.0


MA_START = os.environ.get("FM_MA_START") == "1"     # 켤 때 집 충전소 근처에 있는 로봇에게 충전소 위치를 다시 알려 줌
MA_OK = 0.10                                        # READY 때 로봇이 집에서 이 거리(m) 안을 이미 알고 있으면 MA 안 보냄 (12-14)
MA_GAP = 10.0                                       # READY 로 MA 를 보낸 뒤 이 시간(s) 안의 READY 는 무시 (12-14)
MA_NEAR = 0.5                                       # (FM_MA_START) 집 충전소에서 이 거리(m) 안이면 충전소에 있는 것으로 봄
BASE_OFFSET = _load_base_offset()   # 로봇 ROS 위치(base_link) − 몸 가운데, 바라보는 쪽 (m). 그래프 파일의 base_offset_m (final_map 0.065)


def _load_tf():
    """로봇마다 지도가 다를 때: 관제 좌표(그래프) → 그 로봇 SLAM 지도 좌표 변환 (Tools/robot_fit.py 가 만든 robot_tf.json).
    파일이 없거나 그 로봇 칸이 없으면 바꾸지 않는다 (로봇과 관제가 같은 지도)."""
    if os.environ.get("FM_ROBOT_TF") == "none":                   # 시뮬 · 시험용 로봇: 도면 좌표 그대로 (12-14)
        return {}
    path = os.environ.get("FM_ROBOT_TF") or os.path.join(os.path.dirname(os.environ.get("FM_GRAPH", "")), "robot_tf.json")
    try:
        return {k: v for k, v in json.load(open(path)).items() if not k.startswith("_")}
    except (OSError, ValueError):
        return {}


TF = _load_tf()


def _corner_radius(node):
    """좁은 길(벽까지 15 cm 미만) 모퉁이는 반지름 5 cm 로 거의 직각으로, 넓은 곳은 18 cm (팀원 방식)"""
    return 0.05 if node is not None and CLEAR.get(node, 99) < 15 else 0.18


class Bot:
    def __init__(self, rid, home):
        self.id, self.home = rid, home
        self.pose = None                # (x, y, yaw) — 로봇이 MP 로 알려 준 것
        self.pose_t = 0.0               # 041: 마지막으로 localized 위치를 받은 시각 (monotonic)
        self.pose_lost = None           # 041: 충전 칸 출입 중 위치가 끊긴 시각
        self.no = None                  # 지금 MN 번호
        self.heard = set()              # 처음 받은 메시지 종류 (기록용)
        self.ma_at = 0.0                # 마지막으로 MA(초기 위치)를 보낸 시각 (원점 (0, 0) 으로 온 로봇에게 다시 보낼 때)
        self.ma_start = 0               # FM_MA_START=1: FM 켤 때 집 충전소 위치(MA)를 보낸 횟수 (2번, 3초 간격)
        self.kind = {}                  # cmd_no → "nav" | "dock" (MS 를 어디로 넘길지)
        self.dock_job = None            # 035(026): (명령 번호, DockJob) — dock.py 토픽 도킹 중
        self.dock_status = {}           # 035(026): topic → (상태 문자열, 받은 시각)
        self.dock_pubs = {}             # 035(026): topic → (enable, bay) 발행기
        self.charger_exit = None        # 035(026): 충전 칸에서 곧게 나오는 중 {no, start, dist, t0}
        self.charger_in = None          # 035: 충전 칸 앞 자세 잡는 중 (명령 번호, charger_in.ChargerIn)
        self.after_charger = None       # 035: 방금 충전 칸에서 곧게 나옴 → 다음 첫 주행은 출차 3단계 (접근 노드 CA 이름)
        self.exit_seq = None            # 035: 출차 3단계 진행 {no, phase, plan, goal, poses, t0}
        self.pre_turn = None            # 041: FollowPath 전 제자리 회전 {no, poses, prev, target, t0}
        self.nav_sent_at = {}           # 035(026): 명령 번호 → 보낸 시각 (수락 응답 감시)
        self.nav_live = {}              # 035: 명령 번호 → 목표 handle (None = 수락 전)
        self.scan_follow = None
        tf = TF.get(str(rid)) or TF.get("all")                        # 로봇 번호 칸이 없으면 "all" (모든 로봇이 같은 지도)
        self.A = tf and [list(map(float, r)) for r in tf["A"]]          # 관제 → 로봇 지도 (None = 같은 지도)
        self.t = tf and list(map(float, tf["t"]))
        if self.A:
            (a, b), (c, d) = self.A
            det = a * d - b * c
            self.Ai = [[d / det, -b / det], [-c / det, a / det]]

    def to_robot(self, x, y, yaw=0.0):
        if not self.A:
            return x, y, yaw
        (a, b), (c, d) = self.A
        vx, vy = a * math.cos(yaw) + b * math.sin(yaw), c * math.cos(yaw) + d * math.sin(yaw)
        return a * x + b * y + self.t[0], c * x + d * y + self.t[1], math.atan2(vy, vx)

    def from_robot(self, x, y, yaw=0.0):
        if not self.A:
            return x, y, yaw
        (a, b), (c, d) = self.Ai
        u, v = x - self.t[0], y - self.t[1]
        vx, vy = a * math.cos(yaw) + b * math.sin(yaw), c * math.cos(yaw) + d * math.sin(yaw)
        return a * u + b * v, c * u + d * v, math.atan2(vy, vx)


class RosDriver(Node):
    def __init__(self, g, robots: dict[int, str], home_yaw: dict[str, float] | None = None):
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        super().__init__("fm")
        self.g, self.m, self.q = g, None, queue.Queue()
        self.home_yaw = home_yaw or {}      # 충전소마다 바라보는 방향 (그래프 파일의 home_yaw). 없으면 남쪽 (테스트베드)
        self.bots = {i: Bot(i, n) for i, n in robots.items()}
        self.scan_guard_enabled = SCAN_GUARD
        if SCAN_GUARD:
            from scan_follow import GuardMap, ScanFollow
            if any(b.A for b in self.bots.values()):
                raise ValueError("라이다 정지·재개는 관제와 로봇이 같은 지도를 사용할 때만 지원합니다")
            guard_map = GuardMap(os.environ.get("MAP_DIR", "map"))
            latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            scan_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for b in self.bots.values():
            ns = f"/mate{b.id}"
            self.create_subscription(BatteryStatus, f"{ns}/battery_status", lambda m, b=b: self._on_battery(b, m), BEST)
            self.create_subscription(RobotPose, f"{ns}/robot_pose", lambda m, b=b: self._on_pose(b, m), BEST)
            self.create_subscription(RobotEvent, f"{ns}/robot_event", lambda m, b=b: self._on_event(b, m), RELIABLE)
            b.nav = ActionClient(self, NavigateThroughPoses, f"{ns}/navigate_through_poses")
            b.fp = ActionClient(self, FollowPath, f"{ns}/follow_path")
            if SCAN_GUARD:
                b.scan_follow = ScanFollow(self, b, guard_map, scan_qos, latched, yaw_of)
            b.dock = ActionClient(self, Dock, f"{ns}/dock")
            b.mf = self.create_publisher(FollowCommand, f"{ns}/follow_cmd", RELIABLE)
            b.md = self.create_publisher(LcdDisplay, f"{ns}/display", RELIABLE)
            b.ma = self.create_publisher(PoseWithCovarianceStamped, f"{ns}/initialpose", RELIABLE)
            b.mx = self.create_client(SetBool, f"{ns}/emergency_stop")
            b.mc = self.create_publisher(MoveCommand, f"{ns}/move_cmd", RELIABLE)
            if b.A:
                self.get_logger().info(f"mate{b.id}: 로봇 지도가 달라 좌표를 바꿔 주고받음 (robot_tf.json {(TF.get(str(b.id)) or TF['all']).get('map', '')})")
            self.create_subscription(MoveStatus, f"{ns}/move_status", lambda m, b=b: self._on_move(b, m), RELIABLE)
            if FOLLOW_LINK:                                 # 035(026): 운전팀 dock.py --remote 토픽 · 충전 칸 곧게 나오기
                b.cv = self.create_publisher(Twist, f"{ns}/cmd_vel", 10)
                for tp in ("dock", "cdock"):
                    b.dock_pubs[tp] = (self.create_publisher(Bool, f"{ns}/{tp}/enable", 10),
                                       self.create_publisher(String, f"{ns}/{tp}/bay", 10))
                    self.create_subscription(String, f"{ns}/{tp}/status",
                                             lambda m, b=b, tp=tp: b.dock_status.__setitem__(tp, (m.data, time.monotonic())), 10)
        # RViz: 노드 그래프 (/fm/graph) · MAPF 과정 (/fm/mapf). 늦게 켠 RViz 도 받게 transient local
        from visualization_msgs.msg import MarkerArray
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.viz_graph = self.create_publisher(MarkerArray, "/fm/graph", latched)
        self.viz_mapf = self.create_publisher(MarkerArray, "/fm/mapf", latched)
        self.viz_res = self.create_publisher(MarkerArray, "/fm/reserve", 5)   # 노드 예약 · 남은 경로 · 기다림 (0.5 초마다, 12-15)
        import mapf_viz
        self.viz_graph.publish(mapf_viz.to_msg(mapf_viz.graph_markers(g), self.get_clock().now().to_msg()))

    def bind(self, manager):
        self.m = manager

    def _show_reserve(self):
        """RViz /fm/reserve: 로봇이 잡은 노드 (로봇 색 원판) · 남은 경로 (선) · 기다리는 노드 (빨간 고리 + 'wait')"""
        import mapf_viz
        m = getattr(self, "m", None)
        if m is None:
            return
        try:
            with m.lock:
                held = dict(m.tm.node_holder)
                robots = [(r.id, r.x, r.y, r.localized, [n for n in r.path[1:]] if r.goal else [], r.wait.want if r.wait else None) for r in m.robots.values()]
            self.viz_res.publish(mapf_viz.to_msg(mapf_viz.reserve_markers(self.g, held, robots), self.get_clock().now().to_msg()))
        except Exception as e:                          # 그림 때문에 관제가 멈추면 안 됨
            self.get_logger().warn(f"예약 마커 못 보냄: {e}", throttle_duration_sec=30)

    # ---------- Manager 가 부르는 것 (줄에 넣기만) ----------
    def show_mapf(self, trace):
        """MAPF 계획을 세울 때마다: A* 경로(옅게) · 충돌(빨간 공) · 최종 경로(굵게) · 통과 순서 → /fm/mapf"""
        import mapf_viz
        try:
            self.viz_mapf.publish(mapf_viz.to_msg(mapf_viz.stage_markers(self.g, trace, "all"), self.get_clock().now().to_msg()))
        except Exception as e:                          # 그림 때문에 관제가 멈추면 안 됨
            self.get_logger().warn(f"MAPF 마커 못 보냄: {e}")

    def navigate(self, rid, no, poses, prev=None):
        """prev = (노드, x, y): 방금 '지났다'고 본 노드. FollowPath 에서 아직 거기 못 갔으면 그 점을 경로에 넣어 모퉁이를 안 자름"""
        self.q.put(("nav", rid, no, poses, prev))

    def dock(self, rid, no, direction, slot, way=None):
        """way = [(노드, x, y, yaw), …]: IN = (지나갈 접근 노드 +) 칸 (마지막이 칸), OUT = 칸에서 나와 설 길 노드"""
        self.q.put(("dock", rid, no, direction, slot, way))

    def display(self, rid, text):
        self.q.put(("display", rid, None, text))

    def follow(self, rid, action, reason, person_id, theta, dist):
        self.q.put(("follow", rid, None, action, reason, person_id, theta, dist))

    def estop(self, rid, on):
        self.q.put(("estop", rid, None, on))

    def initial_pose(self, rid, why="관제 요청"):
        self.q.put(("initial", rid, None, why))

    @property
    def pos(self):                      # 가짜 AI 가 로봇 위치를 볼 때
        return {i: b.pose or (0.0, 0.0, 0.0) for i, b in self.bots.items()}

    # ---------- ROS ----------
    def start(self):
        self.create_timer(0.05, self._work)
        self.create_timer(0.5, self._show_reserve)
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
        x, y, yaw = b.from_robot(m.x, m.y, m.yaw)              # 로봇 지도 → 관제 좌표
        if m.localized and abs(m.x) < 1e-3 and abs(m.y) < 1e-3:
            # 지도 원점 (0, 0) 그대로 = AMCL 기본 초기 위치 (set_initial_pose: true, 0 0 0) → 위치를 못 잡은 것으로 보고
            # 집 충전소 초기 위치(MA)를 3초마다 보낸다 (12-11 mate4: 켜자마자 (0, 0) 에 '위치 잡음' 으로 와서 READY 가 안 옴)
            m.localized = False
            if time.monotonic() - b.ma_at >= 3.0:
                b.ma_at = time.monotonic()
                self.q.put(("initial", b.id, None, "로봇이 위치를 못 잡음 (0, 0)", b.pose))
        if MA_START and not m.localized and b.pose is None and time.monotonic() - b.ma_at >= 5.0:
            # 12-14 mate2: 켠 뒤 위치를 아예 못 잡고 localized=False 로만 옴 (START_POSE 가 안 들어감) → 집 충전소 위치를 5초마다 알려 줌
            # 한 번도 위치를 잡은 적 없는 로봇만 (관제 켤 때 로봇은 집 충전소에 있다는 약속, FM_MA_START)
            b.ma_at = time.monotonic()
            self.q.put(("initial", b.id, None, "로봇이 위치를 못 잡음 (localized 아님)", None))
        if MA_START and b.ma_start < 2 and m.localized and time.monotonic() - b.ma_at >= 3.0:
            # FM 켤 때 로봇이 집 충전소 근처(MA_NEAR 안)라고 알려 오면, 충전소 위치를 한 번 더 알려 준다
            # (12-11: 손으로 옮긴 로봇이 예전 AMCL 위치를 조금 틀리게 들고 있어 DOCK_OUT 실패). 처음 것이 연결 전에 사라질 수 있어 3초 뒤 한 번 더
            # 멀리 있으면 충전소에 없는 것 → 덮어쓰지 않고 로봇 위치를 그대로 씀
            n = self.g.nodes[b.home]
            if math.hypot(x - n.x, y - n.y) > MA_NEAR:
                if b.ma_start == 0:
                    self.m.robot_sent(b.id, "MA_SKIP", {"x": round(x, 3), "y": round(y, 3), "home": b.home, "why": f"집에서 {MA_NEAR} m 넘게 떨어짐"})
                b.ma_start = 2
            else:
                b.ma_start += 1
                b.ma_at = time.monotonic()
                self.q.put(("initial", b.id, None, f"관제 켬 · 로봇이 집 {MA_NEAR} m 안", (x, y, yaw)))
                if b.ma_start == 1:
                    return                                      # 이번 위치는 예전 것일 수 있어 쓰지 않음
        if m.localized:
            b.pose, b.pose_t = (x, y, yaw), time.monotonic()
        self._first(b, "MP", localized=m.localized, x=round(m.x, 3), y=round(m.y, 3))
        self.m.on_pose(b.id, m.localized, x, y, yaw)

    def _on_event(self, b, m):
        if m.robot_id != b.id:
            return self.get_logger().warn(f"/mate{b.id}/robot_event 의 robot_id 가 {m.robot_id} (무시)")
        name = EVENT.get(m.event, f"알 수 없음 {m.event}")
        self.m.on_robot_event(b.id, name, m.battery)
        if m.event == RobotEvent.READY:
            n = self.g.nodes[b.home]
            d = math.hypot(b.pose[0] - n.x, b.pose[1] - n.y) if b.pose else None
            if d is not None and d <= MA_OK:
                # 12-14: 이미 집 위치를 잘 알고 있음 → 다시 보내지 않음 (MA → 로봇 READY → MA … 반복으로 위치가 왔다갔다)
                return
            if time.monotonic() - b.ma_at < MA_GAP:
                return                                          # 방금 보냈음 → 반복 막기
            if b.pose and d > 0.3:
                # 이미 지도에서 위치를 잡았고 충전소가 아닌 곳에 있음 → 충전소 좌표로 덮어쓰지 않는다 (12-09: 덮어써서 로봇이 충전소에 있다고 착각)
                self.m.robot_sent(b.id, "MA_SKIP", {"x": round(b.pose[0], 3), "y": round(b.pose[1], 3), "home": b.home})
            else:
                b.ma_at = time.monotonic()
                self._initial(b, "로봇 READY" + (" · 위치 없음" if not b.pose else f" · 집에서 {d:.2f} m"), b.pose)

    def _work(self):
        if FOLLOW_LINK and self.m is not None:
            self._dock_tick()
            self._charger_exit_tick()
            self._charger_in_tick()
            self._exit_tick()
            self._turn_first_tick()
            self._nav_accept_watch()
        while not self.q.empty():
            kind, rid, no, *a = self.q.get()
            b = self.bots[rid]
            try:
                {"nav": self._nav, "dock": self._dock, "display": self._display, "follow": self._follow,
                 "estop": self._estop, "initial": lambda b, _, *w: self._initial(b, *w)}[kind](b, no, *a)
            except Exception as e:                      # 하나가 잘못돼도 다른 명령은 계속
                self.get_logger().error(f"mate{rid} {kind} 보내기 실패: {e}")
        if SCAN_GUARD and self.m is not None:
            for b in self.bots.values():
                try:
                    b.scan_follow.tick()
                except Exception as e:
                    self.get_logger().error(f"mate{b.id} 라이다 감시 처리 실패: {e}")

    # ---------- MA 초기 위치 ----------
    def _initial(self, b, why="", was=None):
        n = self.g.nodes[b.home]
        m = PoseWithCovarianceStamped()
        m.header.frame_id = "map"                       # stamp 0 = 로봇의 최신 TF 로 (12-14 mate2: PC 시계가 로봇보다 빨라 AMCL 이 "extrapolation into the future" 로 버림)
        hy = self.home_yaw.get(b.home, -math.pi / 2)
        bx, by = n.x + BASE_OFFSET * math.cos(hy), n.y + BASE_OFFSET * math.sin(hy)   # 칸 노드 = 몸 가운데 → ROS 위치(base_link)는 바라보는 쪽으로 6.5 cm 앞 (12-11)
        x, y, yaw = b.to_robot(bx, by, hy)                                             # 충전소 → 로봇 지도 좌표
        m.pose.pose.position.x, m.pose.pose.position.y = x, y
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        for i in (0, 7, 35):
            m.pose.covariance[i] = 0.01
        b.ma.publish(m)
        self.m.robot_sent(b.id, "MA", {"x": round(x, 3), "y": round(y, 3), "yaw": round(yaw, 3), "home": b.home, "why": why,
                                       "was": [round(was[0], 3), round(was[1], 3)] if was else None})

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

    # ---------- MC 이동 명령 · MS 이동 상태 (FM_LINK=cmd) ----------
    def _move_cmd(self, b, no, kind, poses, slot=""):
        m = MoveCommand()
        m.robot_id, m.cmd_no, m.type, m.slot_id = b.id, no, kind, slot or ""
        rp = [b.to_robot(x, y, a) for _, x, y, a in poses]          # 관제 좌표 → 로봇 지도
        m.nodes = [n for n, *_ in poses]
        m.x = [float(x) for x, _, _ in rp]
        m.y = [float(y) for _, y, _ in rp]
        m.yaw = [float(a) for *_, a in rp]
        m.stamp = self.get_clock().now().to_msg()
        b.no = no
        b.kind = {k: v for k, v in b.kind.items() if k > no - 20}     # 오래된 번호는 버림
        b.kind[no] = "nav" if kind == MoveCommand.MOVE else "dock"
        b.mc.publish(m)

    def _on_move(self, b, m):
        if m.robot_id != b.id:
            return self.get_logger().warn(f"/mate{b.id}/move_status 의 robot_id 가 {m.robot_id} (무시)")
        state = MOVE_STATE.get(m.state, f"알 수 없음 {m.state}")
        self.m.robot_sent(b.id, "MS", {"no": m.cmd_no, "state": state, "node": m.node, "message": m.message})
        kind = b.kind.get(m.cmd_no)
        if kind is None:
            return                                      # 보낸 적 없는 번호 (FM 재시작 전 명령 등)
        if m.state == MoveStatus.ACCEPTED:
            (self.m.nav_accepted if kind == "nav" else self.m.dock_accepted)(b.id, m.cmd_no)
        elif m.state == MoveStatus.PASSED:
            self.m.node_passed(b.id, m.cmd_no, m.node)
        elif m.state in (MoveStatus.ARRIVED, MoveStatus.DONE):
            self.m.nav_result(b.id, m.cmd_no, True, trust=True) if kind == "nav" else self.m.dock_result(b.id, m.cmd_no, True)
        elif m.state == MoveStatus.FAILED:
            self.m.nav_result(b.id, m.cmd_no, False) if kind == "nav" else self.m.dock_result(b.id, m.cmd_no, False, m.message)

    # ---------- MN 이동 ----------
    def _nav(self, b, no, poses, prev=None):
        if FM_LINK == "cmd":
            return self._move_cmd(b, no, MoveCommand.MOVE, poses)
        if FOLLOW_LINK and b.exit_seq is not None:          # 출차 3단계 중 관제가 다음 구간을 보냄 → 남은 길만 바꿈
            b.exit_seq["no"], b.exit_seq["poses"] = no, poses
            b.no = no
            return self.m.nav_accepted(b.id, no)
        if b.pre_turn is not None:                          # 041: 먼저 돌던 중 새 구간 → 새 경로 기준으로 다시 판단
            b.pre_turn = None
            for _ in range(3):
                b.cv.publish(Twist())
        if FOLLOW_LINK and b.after_charger and poses and self._start_exit(b, no, poses):
            return
        if FM_NAV == "follow" or FOLLOW_LINK:
            return self._follow_path(b, no, poses, prev)
        goal = NavigateThroughPoses.Goal()
        for _, x, y, yaw in poses:
            x, y, yaw = b.to_robot(x, y, yaw)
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

    def _follow_path(self, b, no, poses, prev=None, turned=False):
        """구간 노드들 → 로봇 지금 자리부터 2 cm 점 경로 (꺾이는 곳 둥글게) → FollowPath
        관제는 노드 10 cm 앞에서 '지남' 으로 보고 다음 구간을 보낸다. 로봇이 아직 그 노드(prev)에 못 갔으면
        prev 를 경로에 넣는다 — 안 넣으면 지금 자리에서 다음 노드로 대각선이 되어 좁은 모퉁이를 잘라 벽에 걸림 (12-07)"""
        pts = [(x, y) for _, x, y, _ in poses]
        names = [n for n, *_ in poses]
        if prev is not None and b.pose:
            pn, px, py = prev
            near = math.hypot(b.pose[0] - px, b.pose[1] - py) <= TURN_NEAR_M
            if near and TURN_FIRST_DEG > 0 and (turned or abs(math.remainder(
                    math.atan2(pts[0][1] - b.pose[1], pts[0][0] - b.pose[0]) - b.pose[2], math.tau)) > math.radians(TURN_FIRST_DEG)):
                pass                                    # 041: 노드에 거의 섰고 제자리에서 돌 것 → 노드로 몇 cm 되돌아가는 꺾임을 넣지 않음 (12-16 mate4 R6 134°)
            elif math.hypot(b.pose[0] - px, b.pose[1] - py) > 0.02 and \
                    math.hypot(b.pose[0] - pts[0][0], b.pose[1] - pts[0][1]) > math.hypot(px - pts[0][0], py - pts[0][1]) - 0.01:
                pts, names = [(px, py)] + pts, [pn] + names            # 아직 prev 앞 → prev 를 거쳐 감
        if b.pose and math.hypot(b.pose[0] - pts[0][0], b.pose[1] - pts[0][1]) > 0.03:
            pts, names = [b.pose[:2]] + pts, [None] + names
        dense = self._arc_path(b, no, pts, names)
        dyaws = graph_path.yaws(dense)
        if not turned and self._turn_first(b, no, poses, prev, dense, dyaws):
            return
        path = NavPath(); path.header.frame_id = "map"          # 시각 비움 = 로봇이 최신 TF 로 (시뮬 시계와 달라도 됨)
        for (x, y), yaw in zip(dense, dyaws):
            x, y, yaw = b.to_robot(x, y, yaw)
            p = PoseStamped(); p.header = path.header
            p.pose.position.x, p.pose.position.y = float(x), float(y)
            p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            path.poses.append(p)
        if b.scan_follow is not None:
            b.scan_follow.start(no, path)
        else:
            self._send_follow(b, no, path)

    def _arc_path(self, b, no, pts, names):
        """041: 노드 점들 → 2 cm 경로. 모퉁이마다 통로 폭에 맞는 반지름(arc_fit) → 안 되면 큰 호 허용 → 안 되면 예전 18 cm 방식.
        고른 경로는 지도에서 몸이 다 들어가는지 확인한다."""
        old_radii = [_corner_radius(n) for n in names]
        fit = getattr(self.g, "fit", None)
        if fit is None:
            import footprint
            fit = self.g.fit = footprint.load()

        def fits(d):
            return fit is None or all(fit.fits(x, y, a) for (x, y), a in zip(d, graph_path.yaws(d)))
        tries = []
        corners = []
        if ARC_FIT and fit is not None:
            af = getattr(self.g, "arc_fit", None)
            if af is None:
                from arc_fit import ArcFit
                af = self.g.arc_fit = ArcFit(fit)
            radii = list(old_radii)
            for i in range(1, len(pts) - 1):
                r, m = af.best_radius(pts[i - 1], pts[i], pts[i + 1])
                if r is not None:
                    radii[i] = r
                    corners.append([names[i], round(r * 100), round(m * 100, 1)])
            tries.append(("fit", graph_path.dense_path(pts, radii=radii, long_arc=True)))
        if LONG_ARC:
            tries.append(("wide", graph_path.dense_path(pts, radii=old_radii, long_arc=True)))
        old = graph_path.dense_path(pts, radii=old_radii)
        for kind, d in tries:
            if fits(d):
                if corners:
                    self.m.robot_sent(b.id, "ARC", {"no": no, "kind": kind, "corners": corners})   # [노드, 반지름 cm, 벽 여유 cm]
                return d
        if corners:
            self.m.robot_sent(b.id, "ARC", {"no": no, "kind": "old", "corners": corners})
        return old

    def _turn_first(self, b, no, poses, prev, dense, dyaws):
        """041: 로봇이 보는 방향과 경로 시작 방향이 TURN_FIRST_DEG 넘게 다르면 제자리에서 먼저 돈다.
        FollowPath(RPP) 는 제자리 회전이 꺼져 있어 큰 각도를 앞으로 호를 그리며 돌다 경로를 벗어남
        (12-16 mate4 R6 → R5, mate2 R2 → R3). 그 자리에서 몸이 지도에 다 들어갈 때만 돈다."""
        if TURN_FIRST_DEG <= 0 or b.pose is None or len(dense) < 2:
            return False
        k = next((i for i, p in enumerate(dense) if math.dist(p, dense[0]) >= TURN_AHEAD_M), len(dense) - 1)
        target = math.atan2(dense[k][1] - dense[0][1], dense[k][0] - dense[0][0]) if k else dyaws[0]
        err = math.remainder(target - b.pose[2], math.tau)
        if abs(err) <= math.radians(TURN_FIRST_DEG):
            return False
        from charger_out import sweep_ok
        fit = getattr(self.g, "fit", None)
        if fit is None:
            import footprint
            fit = self.g.fit = footprint.load()
        ok = sweep_ok(fit.fits if fit else None, b.pose[0], b.pose[1], b.pose[2], target)
        self.m.robot_sent(b.id, "TURN_FIRST", {"no": no, "at": [round(v, 3) for v in b.pose[:2]],
                                               "from_deg": round(math.degrees(b.pose[2])), "to_deg": round(math.degrees(target)),
                                               "ok": ok})
        if not ok:
            return False                                  # 돌 자리 없음 → 예전처럼 FollowPath 로
        b.no = no
        b.pre_turn = {"no": no, "poses": poses, "prev": prev, "target": target, "t0": time.monotonic(),
                      "phase": "turn", "checks": 0}
        self.m.nav_accepted(b.id, no)
        return True

    def _turn_first_tick(self):
        """turn (천천히 돌기) → settle (멈추고 새 스캔 기다림) → 라이다로 방향 확인 → 틀리면 AMCL 고치고 다시 turn → FollowPath"""
        from charger_out import rotate_cmd
        now = time.monotonic()
        for b in self.bots.values():
            t = b.pre_turn
            if t is None or b.pose is None:
                continue
            if now - t["t0"] > TURN_FIRST_S:
                b.pre_turn = None
                for _ in range(3):
                    b.cv.publish(Twist())
                self.get_logger().warn(f"mate{b.id} 먼저 돌기 시간 초과")
                self.m.nav_result(b.id, t["no"], False)
                continue
            if t["phase"] == "turn":
                w = rotate_cmd(b.pose[2], t["target"], w_max=TURN_W, w_min=min(0.1, TURN_W))
                if w is not None:
                    b.cv.publish(Twist(angular=Vector3(z=float(w))))
                    continue
                for _ in range(3):
                    b.cv.publish(Twist())
                sf = b.scan_follow
                if not TURN_CHECK or sf is None or not sf.map_ok or sf.monitor.known is None or t["checks"] >= TURN_CHECK_MAX:
                    t["phase"] = "go"
                else:
                    t["phase"], t["stop_at"] = "settle", now
            if t["phase"] == "settle":
                mon = b.scan_follow.monitor
                if mon.scan_data is None or mon.scan_rx_mono < t["stop_at"] + 0.6:
                    if now - t["stop_at"] > 3.0:
                        self.m.robot_sent(b.id, "TURN_CHECK", {"no": t["no"], "skip": "새 라이다 스캔 없음"})
                        t["phase"] = "go"
                    continue
                self._turn_check(b, t, mon, now)
                continue
            if t["phase"] == "amcl":
                if abs(math.remainder(b.pose[2] - t["expect"], math.tau)) < math.radians(4) or now - t["fix_at"] > 3.0:
                    t["phase"] = "turn"                   # AMCL 이 고친 방향으로 → 남은 만큼 다시 돈다
                continue
            if t["phase"] == "go":
                b.pre_turn = None
                self._follow_path(b, t["no"], t["poses"], t["prev"], turned=True)

    def _turn_check(self, b, t, mon, now):
        from turn_check import heading_error
        try:
            fix, before, best, best_deg = heading_error(mon.scan_data, mon.bounds, mon.known)
        except Exception as e:                            # 확인이 안 되면 고치지 않고 간다
            self.m.robot_sent(b.id, "TURN_CHECK", {"no": t["no"], "skip": f"계산 실패 {e}"})
            t["phase"] = "go"
            return
        t["checks"] += 1
        info = {"no": t["no"], "n": t["checks"], "yaw_deg": round(math.degrees(b.pose[2])),
                "score": before, "best_score": best, "best_off_deg": best_deg, "fix": fix is not None}
        if fix is None:
            self.m.robot_sent(b.id, "TURN_CHECK", info)
            t["phase"] = "go"
            return
        p = mon.latest_pose                               # 로봇 지도 좌표 (AMCL) → 방향만 고쳐서 다시 알려 줌
        yaw = p.yaw + fix
        m = PoseWithCovarianceStamped()
        m.header.frame_id = "map"
        m.pose.pose.position.x, m.pose.pose.position.y = float(p.xy[0]), float(p.xy[1])
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        for i in (0, 7):
            m.pose.covariance[i] = 0.0025
        m.pose.covariance[35] = 0.01
        b.ma.publish(m)
        info["set_yaw_deg"] = round(math.degrees(math.remainder(b.pose[2] + fix, math.tau)))
        self.m.robot_sent(b.id, "TURN_CHECK", info)
        t.update(phase="amcl", expect=b.pose[2] + fix, fix_at=now)

    def _path_msg(self, b, triples):
        """[(x, y, 바라보는 방향)] (관제 좌표) → nav_msgs/Path (로봇 지도)"""
        path = NavPath(); path.header.frame_id = "map"
        for x, y, yaw in triples:
            x, y, yaw = b.to_robot(x, y, yaw)
            p = PoseStamped(); p.header = path.header
            p.pose.position.x, p.pose.position.y = float(x), float(y)
            p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            path.poses.append(p)
        return path

    def _send_follow(self, b, no, path, reverse=False, done=None):
        """FollowPath 목표 보내기. reverse = 후진 제어기(FollowPathReverse). done(ok) 를 주면 결과를 관제 대신 거기로 (035 충전 칸 후진)"""
        goal = FollowPath.Goal(); goal.path = path
        goal.controller_id, goal.goal_checker_id = (REV_CONTROLLER, REV_CHECKER) if reverse else ("FollowPath", "general_goal_checker")
        b.no = no
        fail = done or (lambda ok, why="": self.m.nav_result(b.id, no, ok))
        if not b.fp.server_is_ready():
            self.get_logger().warn(f"mate{b.id} follow_path 가 안 보임")
            return fail(False, "follow_path 서버 미연결")
        if FOLLOW_LINK:
            b.nav_sent_at[no], b.nav_live[no] = time.monotonic(), None
        b.fp.send_goal_async(goal).add_done_callback(lambda f: self._nav_accepted(b, no, f, done))

    def _nav_accepted(self, b, no, f, done=None):
        h = f.result()
        if FOLLOW_LINK:
            if no not in b.nav_live:                    # 035(026): 수락이 너무 늦어 이미 실패로 돌린 목표 → 바로 취소
                if h is not None and h.accepted:
                    h.cancel_goal_async()
                return
            b.nav_sent_at.pop(no, None)
            b.nav_live[no] = h
        if h is None or not h.accepted:
            b.nav_live.pop(no, None)
            return done(False, "목표 거절") if done else self.m.nav_result(b.id, no, False)
        if done is None:
            self.m.nav_accepted(b.id, no)

        def finished(r):
            b.nav_live.pop(no, None)
            ok = r.result() is not None and r.result().status == GoalStatus.STATUS_SUCCEEDED
            done(ok, "" if ok else "후진 주행 실패") if done else self.m.nav_result(b.id, no, ok)
        h.get_result_async().add_done_callback(finished)

    # ---------- MK 도킹 ----------
    def _dock(self, b, no, direction, slot, way=None):
        if FM_LINK == "cmd":
            return self._move_cmd(b, no, MoveCommand.DOCK_IN if direction == "IN" else MoveCommand.DOCK_OUT, way or [], slot)
        if FOLLOW_LINK:
            return self._dock_follow(b, no, direction, slot, way or [])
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

    # ---------- 035: FM_LINK=follow 도킹 (026 연결을 main 관제에 얹음) ----------
    def _dock_follow(self, b, no, direction, slot, way):
        """선반 칸 = dock.py 토픽 · 충전 칸 IN = 충전 V 라이다 도킹(cdock) · 충전 칸 OUT = 곧게 빼냄.
        way: IN = (접근 노드 +) 칸, OUT = 칸에서 나와 설 노드 (yaw = 그다음 갈 쪽, 관제 _send_dock)"""
        charger = slot in self.home_yaw
        b.after_charger = None
        if direction == "OUT":
            if charger:
                return self._start_charger_exit(b, no, way)
            deg = None
            if way:
                deg = math.degrees(b.to_robot(way[0][1], way[0][2], way[0][3])[2])
            return self._dock_start(b, no, "dock", f"{slot}@out" if deg is None else f"{slot}@out:{deg:.0f}", FM_DOCK_TIMEOUT)
        if charger:
            if FM_CHARGER_DOCK != "lidar":
                return self.m.dock_accepted(b.id, no) or self.m.dock_result(b.id, no, True)   # 시험용: 충전 칸 앞에서 끝
            # 충전 V 도킹은 CA 줄 위에서 밖을 보고 V 에서 42 ~ 56cm 앞에 선 자세가 전제 → charger_in 으로 자세를 잡은 뒤 cdock
            return self._start_charger_in(b, no, slot, way)
        return self._dock_start(b, no, "dock", slot, FM_DOCK_TIMEOUT)

    def _dock_start(self, b, no, topic, bay, timeout):
        from dock_link import DockJob
        if b.dock_job is not None:
            old_no, old = b.dock_job
            self._dock_send(b, old.topic, old.abort())
            self.m.dock_result(b.id, old_no, False, "새 도킹 명령으로 중단")
        b.no = no
        b.dock_job = (no, DockJob(topic=topic, bay=bay, started=time.monotonic(), timeout=timeout))
        self.get_logger().info(f"mate{b.id} 도킹 #{no} 시작 /mate{b.id}/{topic} bay={bay}")
        self.m.robot_sent(b.id, "DOCK_TOPIC", {"no": no, "topic": topic, "bay": bay})
        self.m.dock_accepted(b.id, no)

    def _dock_send(self, b, topic, step):
        en, bay = b.dock_pubs[topic]
        if step.bay is not None:
            bay.publish(String(data=step.bay))
        if step.enable is not None:
            for _ in range(1 if step.enable else 3):
                en.publish(Bool(data=step.enable))

    def _dock_tick(self):
        now = time.monotonic()
        for b in self.bots.values():
            if b.dock_job is None:
                continue
            no, job = b.dock_job
            text, at = b.dock_status.get(job.topic, (None, -1e9))
            step = job.tick(now, text, now - at)
            self._dock_send(b, job.topic, step)
            if step.result is not None:
                b.dock_job = None
                ok, why = step.result
                self.get_logger().info(f"mate{b.id} 도킹 #{no} {'완료' if ok else '실패'}: {why}")
                self.m.dock_result(b.id, no, ok, "" if ok else why)

    def _nav_accept_watch(self):
        """026: 로봇 Nav2 가 막 켜지는 중이면 수락 응답이 영영 안 올 수 있음 (12-15 재부팅 직후) → NAV_ACCEPT_S 뒤 실패로 돌려 관제가 다시 보내게"""
        now = time.monotonic()
        for b in self.bots.values():
            for no, sent in list(b.nav_sent_at.items()):
                if now - sent > NAV_ACCEPT_S:
                    b.nav_sent_at.pop(no, None)
                    b.nav_live.pop(no, None)
                    self.get_logger().warn(f"mate{b.id} 주행 목표 #{no} 수락 응답 없음 {NAV_ACCEPT_S:.0f}초")
                    if b.exit_seq is not None and b.exit_seq["no"] == no:
                        b.exit_seq = None
                    self.m.nav_result(b.id, no, False)

    def _start_charger_exit(self, b, no, way):
        """충전 칸 → 접근 노드(CA)까지 지금 방향으로 곧게 (팀 move_core DOCK_OUT 과 같은 동작. CA 옆은 벽이라 Nav2 로 돌지 않음).
        거리 = 지금 base 위치에서, 몸 가운데가 CA 에 올 때까지 (base = 몸 가운데 + BASE_OFFSET 앞)"""
        pose = b.pose
        if pose is None or not way:
            return self.m.dock_result(b.id, no, False, "충전 칸 나오기: 위치나 접근 노드 없음")
        _, ax, ay, _ = way[0]
        c, s = math.cos(pose[2]), math.sin(pose[2])
        dist = (ax - pose[0]) * c + (ay - pose[1]) * s + BASE_OFFSET
        lat = -(ax - pose[0]) * s + (ay - pose[1]) * c
        if dist < 0.0 or dist > CHARGER_EXIT_MAX:
            return self.m.dock_result(b.id, no, False, f"충전 칸 나오기 거리 {dist * 100:.1f}cm (0 ~ {CHARGER_EXIT_MAX * 100:.0f}cm 밖)")
        b.no = no
        b.charger_exit = {"no": no, "start": pose, "dist": dist, "t0": time.monotonic(), "ca": way[0][0]}
        self.m.robot_sent(b.id, "CHARGER_EXIT", {"no": no, "dist_cm": round(dist * 100, 1), "lat_cm": round(lat * 100, 1)})
        self.m.dock_accepted(b.id, no)

    def _pose_hold(self, b, job, no, what):
        """041 12-16: 충전 칸 출입은 위치(MP)를 보며 직접 cmd_vel 을 보냄. 위치가 안 오면(로봇이 localized=false · 통신 끊김)
        모르고 계속 가지 않게 세우고 기다림 (15:46 mate4: 위치가 12초 멈춘 동안 0.03 m/s 로 계속 나가 25cm 대신 32cm).
        True = 이번 tick 은 멈춰 있음. 오래 끊기면 실패로 끝냄."""
        now = time.monotonic()
        if now - b.pose_t <= POSE_STALE_S:
            if b.pose_lost is not None:
                self.m.robot_sent(b.id, "POSE_BACK", {"no": no, "what": what, "sec": round(now - b.pose_lost, 1)})
                if isinstance(job, dict):
                    job["t0"] += now - b.pose_lost          # 멈춰 있던 시간은 제한 시간에서 뺌
                b.pose_lost = None
            return False
        b.cv.publish(Twist())
        if b.pose_lost is None:
            b.pose_lost = now
            self.m.robot_sent(b.id, "POSE_STALE", {"no": no, "what": what, "age_s": round(now - b.pose_t, 2)})
        elif now - b.pose_lost > POSE_LOST_FAIL_S:
            b.pose_lost = None
            return None
        return True

    def _charger_exit_tick(self):
        for b in self.bots.values():
            ex = b.charger_exit
            if ex is None:
                continue
            hold = self._pose_hold(b, ex, ex["no"], "exit")
            if hold is None:
                b.charger_exit = None
                self.m.dock_result(b.id, ex["no"], False, f"충전 칸 나오는 중 로봇 위치가 {POSE_LOST_FAIL_S:.0f}초 넘게 안 옴 (로봇 AMCL · 통신 확인)")
                continue
            if hold:
                continue
            pose = b.pose
            sx, sy, syaw = ex["start"]
            moved = (pose[0] - sx) * math.cos(syaw) + (pose[1] - sy) * math.sin(syaw) if pose else 0.0
            late = time.monotonic() - ex["t0"] > ex["dist"] / CHARGER_EXIT_V + 4.0
            if moved < ex["dist"] and not late:
                b.cv.publish(Twist(linear=Vector3(x=CHARGER_EXIT_V)))
                continue
            b.charger_exit = None
            for _ in range(3):
                b.cv.publish(Twist())
            ok = moved >= ex["dist"] - 0.01
            b.after_charger = ex.get("ca") if ok else None
            self.m.dock_result(b.id, ex["no"], ok, "" if ok else f"충전 칸에서 못 나옴 {moved * 100:.1f}/{ex['dist'] * 100:.1f}cm")

    def _start_charger_in(self, b, no, slot, way):
        """035 단계 4: CA 에서 밖을 보고(지도로 돌 자리 확인) → CA 줄 따라 V 시작 거리까지 → 방향 3° 안 → cdock (팀 move_core lidar 순서)"""
        from charger_in import ChargerIn, charger_plan
        ca = next((n for n in self.g.adj[slot] if self.g.nodes[n].kind != "dock"), None)
        if ca is None:
            return self.m.dock_result(b.id, no, False, f"{slot} 접근 노드 없음")
        A, C = self.g.nodes[ca], self.g.nodes[slot]
        out, run_v = charger_plan((A.x, A.y), (C.x, C.y))
        fit = getattr(self.g, "fit", None)
        if fit is None:
            import footprint
            fit = self.g.fit = footprint.load()
        if b.charger_exit is not None or b.dock_job is not None:
            return self.m.dock_result(b.id, no, False, "다른 움직임 중")
        b.no = no
        b.charger_in = (no, ChargerIn((A.x, A.y), out, run_v, time.monotonic(), fits=fit.fits if fit else None))
        self.m.robot_sent(b.id, "CHARGER_IN", {"no": no, "slot": slot, "ca": ca, "out_deg": round(math.degrees(out)),
                                               "run_v_cm": round(run_v * 100, 1), "map_check": fit is not None})
        self.m.dock_accepted(b.id, no)

    def _charger_in_tick(self):
        for b in self.bots.values():
            if b.charger_in is None:
                continue
            no, job = b.charger_in
            hold = self._pose_hold(b, None, no, "in")
            if hold is None:
                b.charger_in = None
                self.m.dock_result(b.id, no, False, f"충전 칸 앞 자세 잡는 중 로봇 위치가 {POSE_LOST_FAIL_S:.0f}초 넘게 안 옴")
                continue
            if hold:
                continue
            lin, ang, res = job.tick(time.monotonic(), b.pose)
            if res is None:
                b.cv.publish(Twist(linear=Vector3(x=float(lin)), angular=Vector3(z=float(ang))))
                continue
            b.charger_in = None
            for _ in range(3):
                b.cv.publish(Twist())
            if res == "cdock":
                self.m.robot_sent(b.id, "CHARGER_IN_READY", {"no": no, "pose": [round(v, 3) for v in b.pose] if b.pose else None})
                self._dock_start(b, no, "cdock", None, min(FM_DOCK_TIMEOUT, 90.0))
            else:
                self.get_logger().warn(f"mate{b.id} 충전 칸 앞 자세 실패: {res[1]}")
                self.m.dock_result(b.id, no, False, res[1])

    # ---------- 035: 충전 칸에서 나온 직후 첫 주행 (charger_out.py) ----------
    def _start_exit(self, b, no, poses):
        """CA 에서 조금 돌기 → 후진 호로 다음 노드 → (중앙통로) 그다음 쪽으로 돌기 → 나머지 전진. 계획이 없으면 보통 주행"""
        from charger_out import plan_exit, forward_ok
        ca, b.after_charger = b.after_charger, None       # 방금 나온 충전 칸의 접근 노드 (CA)
        first = next(((n, x, y) for n, x, y, _ in poses if n != ca), None)
        if b.pose is None or first is None:
            return False
        fit = getattr(self.g, "fit", None)
        if fit is None:
            import footprint
            fit = self.g.fit = footprint.load()
        if EXIT_FWD_DEG > 0 and forward_ok(fit.fits if fit else None, b.pose, (first[1], first[2]), EXIT_FWD_DEG):
            self.m.robot_sent(b.id, "CHARGER_LEAVE", {"no": no, "to": first[0], "forward": True,
                                                      "why": "다음 노드가 정면 → 회전 · 후진 없이 바로 그래프 주행"})
            return False                                  # → _nav 가 보통 FollowPath 로 보냄
        plan = plan_exit(b.pose, (first[1], first[2]), fit.fits if fit else None)
        if plan is None:
            self.m.robot_sent(b.id, "CHARGER_LEAVE", {"no": no, "plan": None, "why": "후진 출차 경로 없음 → 보통 주행"})
            return False
        b.no = no
        b.exit_seq = {"no": no, "phase": "turn", "plan": plan, "goal": first, "poses": poses, "t0": time.monotonic()}
        self.m.robot_sent(b.id, "CHARGER_LEAVE", {"no": no, "to": first[0], "turn_deg": plan["turn_deg"], "rev_cm": len(plan["path"])})
        self.m.nav_accepted(b.id, no)
        return True

    def _exit_end(self, b, ok, why=""):
        seq, b.exit_seq = b.exit_seq, None
        for _ in range(3):
            b.cv.publish(Twist())
        if not ok:
            self.get_logger().warn(f"mate{b.id} 출차 실패: {why}")
        self.m.nav_result(b.id, seq["no"], ok)

    def _exit_tick(self):
        from charger_out import rotate_cmd
        for b in self.bots.values():
            seq = b.exit_seq
            if seq is None:
                continue
            if time.monotonic() - seq["t0"] > 120.0:
                self._exit_end(b, False, "출차 시간 초과 120s")
                continue
            if b.pose is None or seq["phase"] == "rev_wait":
                continue
            if seq["phase"] == "turn":
                w = rotate_cmd(b.pose[2], seq["plan"]["turn_to"], w_max=TURN_W, w_min=min(0.1, TURN_W))   # 041: 천천히 (미끄러짐)
                if w is not None:
                    b.cv.publish(Twist(angular=Vector3(z=float(w))))
                    continue
                b.cv.publish(Twist())
                seq["phase"] = "rev_wait"

                def done(ok, why="", b=b, seq=seq):
                    if b.exit_seq is not seq:
                        return
                    if not ok:
                        return self._exit_end(b, False, why or "후진 출차 실패")
                    seq["phase"] = "turn2"
                self._send_follow(b, seq["no"], self._path_msg(b, seq["plan"]["path"]), reverse=True, done=done)
                continue
            if seq["phase"] == "turn2":
                gn, gx, gy = seq["goal"]
                rest = [p for p in seq["poses"] if p[0] != gn]
                # 041: 다음 노드 쪽 회전은 _follow_path → _turn_first 가 한다 (천천히 + 라이다 방향 확인 · 12-16 mate4 R6 에서 실제 약 60°)
                b.exit_seq = None
                for _ in range(3):
                    b.cv.publish(Twist())
                if not rest:
                    self.m.nav_result(b.id, seq["no"], True)
                else:
                    self._follow_path(b, seq["no"], rest, (gn, gx, gy))

