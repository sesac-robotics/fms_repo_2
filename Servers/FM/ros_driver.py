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
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Path as NavPath
import os

import graph_path       # 촘촘한 경로 (FM_NAV=follow)

FM_NAV = os.environ.get("FM_NAV", "poses")   # (FM_LINK=nav2 일 때) poses (기본) | follow
FM_LINK = os.environ.get("FM_LINK", "cmd")   # cmd (기본) = 노드 순서만 move_cmd 로, 주행 · 도킹은 로봇이 · nav2 = FM 이 Nav2 · Dock 액션을 직접 (옛 방식, 시뮬)
# TEST-DOCK-SKIP (12-15): 로봇에 도킹 서버가 아직 없을 때 (배포판 시험). FM_LINK=nav2 FM_DOCK=skip 이면
#   도킹 OUT = 칸 앞 길 노드까지 Nav2 로 · 도킹 IN = 접근 노드까지만 Nav2 로 (칸 안에는 안 들어감) → 도킹 성공으로 처리. 미션 노드가 합쳐지면 지움
FM_DOCK = os.environ.get("FM_DOCK", "")
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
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
        self.no = None                  # 지금 MN 번호
        self.heard = set()              # 처음 받은 메시지 종류 (기록용)
        self.ma_at = 0.0                # 마지막으로 MA(초기 위치)를 보낸 시각 (원점 (0, 0) 으로 온 로봇에게 다시 보낼 때)
        self.ma_start = 0               # FM_MA_START=1: FM 켤 때 집 충전소 위치(MA)를 보낸 횟수 (2번, 3초 간격)
        self.kind = {}                  # cmd_no → "nav" | "dock" (MS 를 어디로 넘길지)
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
        self._strawberry_limit_refresh: dict[int, float] = {}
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
            b.md_state = self.create_publisher(LcdDisplay, f"{ns}/display_state", RELIABLE)
            b.ma = self.create_publisher(PoseWithCovarianceStamped, f"{ns}/initialpose", RELIABLE)
            b.mx = self.create_client(SetBool, f"{ns}/emergency_stop")
            b.strawberry_camera = self.create_client(SetBool, f"{ns}/strawberry_udp_sender/enable")
            b.speed_limit = self.create_publisher(SpeedLimit, f"{ns}/speed_limit", RELIABLE)
            b.mc = self.create_publisher(MoveCommand, f"{ns}/move_cmd", RELIABLE)
            if b.A:
                self.get_logger().info(f"mate{b.id}: 로봇 지도가 달라 좌표를 바꿔 주고받음 (robot_tf.json {(TF.get(str(b.id)) or TF['all']).get('map', '')})")
            self.create_subscription(MoveStatus, f"{ns}/move_status", lambda m, b=b: self._on_move(b, m), RELIABLE)
            # 추종 상태 (로봇 파트 12-16 제안, 아직 명세 밖): std_msgs/String JSON, 바뀔 때만
            self.create_subscription(String, f"{ns}/follow_status", lambda m, b=b: self._on_follow_status(b, m), RELIABLE)
        # RViz: 노드 그래프 (/fm/graph) · MAPF 과정 (/fm/mapf). 늦게 켠 RViz 도 받게 transient local
        from rclpy.qos import DurabilityPolicy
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

    def display_state(self, rid, text):
        self.q.put(("display_state", rid, None, text))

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

    def set_strawberry_camera(self, rid, enabled):
        client = self.bots[rid].strawberry_camera
        if not client.wait_for_service(timeout_sec=1.0):
            raise RuntimeError("strawberry camera service unavailable")
        future = client.call_async(SetBool.Request(data=enabled))
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(2.0):
            future.cancel()
            raise TimeoutError("strawberry camera acknowledgement timed out")
        response = future.result()
        if not response.success:
            raise RuntimeError(response.message)

    def update_strawberry_speed_limits(self, robot_ids: set[int], percent: int):
        """Refresh limits in the farm and clear them on exit, even after reconnecting."""
        now = time.monotonic()
        refresh = self._strawberry_limit_refresh
        # If Nav2 was absent at exit, keep the reset pending until it is reachable.
        for rid in refresh.keys() - robot_ids:
            publisher = self.bots[rid].speed_limit
            if publisher.get_subscription_count():
                publisher.publish(SpeedLimit(speed_limit=0.0, percentage=True))
                del refresh[rid]
        for rid in robot_ids:
            publisher = self.bots[rid].speed_limit
            if now >= refresh.get(rid, 0.0) and publisher.get_subscription_count():
                publisher.publish(SpeedLimit(speed_limit=float(percent), percentage=True))
                refresh[rid] = now + 1.0

    def stop(self):
        for rid in self._strawberry_limit_refresh:
            publisher = self.bots[rid].speed_limit
            publisher.publish(SpeedLimit(speed_limit=0.0, percentage=True))
            publisher.wait_for_all_acked(Duration(seconds=0.2))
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
            b.pose = (x, y, yaw)
        self._first(b, "MP", localized=m.localized, x=round(m.x, 3), y=round(m.y, 3))
        self.m.on_pose(b.id, m.localized, x, y, yaw)

    def _on_follow_status(self, b, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return self.get_logger().warn(f"/mate{b.id}/follow_status 가 JSON 이 아님: {m.data[:80]}")
        if not isinstance(d, dict):
            return
        if d.get("robot_id") != b.id:
            return self.get_logger().warn(f"/mate{b.id}/follow_status 의 robot_id 가 {d.get('robot_id')} (무시)", throttle_duration_sec=10)
        self._first(b, "FS", state=d.get("state"), wait=d.get("wait"))
        self.m.on_follow_status(b.id, d)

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
        while not self.q.empty():
            kind, rid, no, *a = self.q.get()
            b = self.bots[rid]
            try:
                {"nav": self._nav, "dock": self._dock, "display": self._display, "display_state": self._display_state, "follow": self._follow,
                 "estop": self._estop, "initial": lambda b, _, *w: self._initial(b, *w)}[kind](b, no, *a)
            except Exception as e:                      # 하나가 잘못돼도 다른 명령은 계속
                self.get_logger().error(f"mate{rid} {kind} 보내기 실패: {e}")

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

    def _display_state(self, b, _, text):
        m = LcdDisplay()
        m.robot_id, m.text = b.id, text
        m.color = m.led = LcdDisplay.COLOR_WHITE
        b.md_state.publish(m)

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
            (self.m.nav_accepted if kind == "nav" else self.m.dock_accepted)(b.id, m.cmd_no, m.message)   # 같은 번호 ACCEPTED 다시 = OBSTACLE · RESUME 알림
        elif m.state == MoveStatus.PASSED:
            self.m.node_passed(b.id, m.cmd_no, m.node)
        elif m.state in (MoveStatus.ARRIVED, MoveStatus.DONE):
            self.m.nav_result(b.id, m.cmd_no, True, trust=True) if kind == "nav" else self.m.dock_result(b.id, m.cmd_no, True)
        elif m.state == MoveStatus.FAILED:
            self.m.nav_result(b.id, m.cmd_no, False, message=m.message) if kind == "nav" else self.m.dock_result(b.id, m.cmd_no, False, m.message)   # 실패 이유 (라이다 정지 30s … 등, 12-17)

    # ---------- MN 이동 ----------
    def _nav(self, b, no, poses, prev=None):
        if FM_LINK == "cmd":
            return self._move_cmd(b, no, MoveCommand.MOVE, poses)
        if FM_NAV == "follow":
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
            x, y, yaw = b.to_robot(x, y, yaw)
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
    def _dock(self, b, no, direction, slot, way=None):
        if FM_LINK == "cmd":
            return self._move_cmd(b, no, MoveCommand.DOCK_IN if direction == "IN" else MoveCommand.DOCK_OUT, way or [], slot)
        if FM_DOCK == "skip":                                   # TEST-DOCK-SKIP
            return self._dock_by_nav(b, no, direction, slot, way or [])
        goal = Dock.Goal()
        goal.robot_id, goal.direction, goal.slot_id = b.id, Dock.Goal.IN if direction == "IN" else Dock.Goal.OUT, slot
        if not b.dock.server_is_ready():
            return self.m.dock_result(b.id, no, False, "로봇 도킹 기능이 안 보임")
        b.dock.send_goal_async(goal).add_done_callback(lambda f: self._dock_accepted(b, no, f))

    def _dock_by_nav(self, b, no, direction, slot, way):    # TEST-DOCK-SKIP
        poses = [w for w in way if w[0] != slot]                # 칸 자체는 빼고 (IN: 접근 노드까지만)
        self.get_logger().info(f"[TEST 도킹 건너뜀] mate{b.id} {direction} {slot} → Nav2 로 {[w[0] for w in poses] or '이동 없음'}")
        if not poses:
            return self.m.dock_result(b.id, no, True)
        goal = NavigateThroughPoses.Goal()
        for _, x, y, yaw in poses:
            x, y, yaw = b.to_robot(x, y, yaw)
            p = PoseStamped(); p.header.frame_id = "map"
            p.pose.position.x, p.pose.position.y = float(x), float(y)
            p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            goal.poses.append(p)
        if not b.nav.server_is_ready():
            return self.m.dock_result(b.id, no, False, "Nav2 가 안 보임")

        def accepted(f):
            h = f.result()
            if h is None or not h.accepted:
                return self.m.dock_result(b.id, no, False, "Nav2 가 거절")
            self.m.dock_accepted(b.id, no)
            h.get_result_async().add_done_callback(lambda r: self.m.dock_result(
                b.id, no, r.result() is not None and r.result().status == GoalStatus.STATUS_SUCCEEDED, "Nav2 실패"))
        b.nav.send_goal_async(goal).add_done_callback(accepted)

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
