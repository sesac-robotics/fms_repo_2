"""실제 로봇과 ROS 2 로 주고받기 (farmmate_msgs · FollowPath · 활성 목표 취소 · TF/라이다 감시)."""
from __future__ import annotations

import ast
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
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from nav_msgs.srv import GetMap
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import parameter_value_to_python
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import SetBool
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException

from farmmate_msgs.action import Dock
from farmmate_msgs.msg import BatteryStatus, FollowCommand, LcdDisplay, RobotEvent, RobotPose

import graph_path
from call_planner import build_segment_poses, default_cfg_for_profile
from rpp_replay import OccupancyMap1cm, replay_rpp
from scan_monitor import PoseSample, ScanPathMonitor
from dock_link import DockJob, skip_charger_exit

FM_NAV = os.environ.get("FM_NAV", "poses")                    # poses | follow
FM_SCAN_GUARD = os.environ.get("FM_SCAN_GUARD", "1") != "0"   # follow 모드 기본 활성
# 026: 칸 도킹을 로봇에 맡기는 방법. topic = 운전팀 dock.py --remote (/<ns>/dock/…, 충전 V /<ns>/cdock/…), action = farmmate Dock 액션
FM_DOCK_LINK = os.environ.get("FM_DOCK_LINK", "topic")
FM_DOCK_TIMEOUT = float(os.environ.get("FM_DOCK_TIMEOUT", "120"))
# 026: 충전 V 도킹으로 충전 자리보다 깊이 들어간 로봇은 Nav2 가 옆 V 벽을 충돌로 보고 출발을 거부(104)한다.
#   운전팀 DOCK_OUT 처럼 곧게 앞으로 빼서 충전 자리 앞까지 나온 뒤 경로를 보낸다.
CHARGER_EXIT_V = float(os.environ.get("FM_CHARGER_EXIT_V", "0.03"))      # m/s
CHARGER_EXIT_PAST = 0.03                                                 # 충전 자리보다 이만큼 앞까지 (m)
NAV_ACCEPT_S = float(os.environ.get("FM_NAV_ACCEPT_S", "8"))            # 026: 주행 목표 수락 응답 기다리는 최대 시간
START_TURN_M = 0.15                                                      # 출발 방향 맞추기 구간 (RPP 재생으로 검사)
CHARGER_EXIT_MAX = 0.15                                                  # 최대 이동 (m)

BEST = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
BEST_SCAN = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
RELIABLE = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
TRANSIENT = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
TRANSIENT_MAP = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)

EVENT = {
    RobotEvent.READY: "READY",
    RobotEvent.BATTERY_LOW: "BATTERY_LOW",
    RobotEvent.BATTERY_OK: "BATTERY_OK",
    RobotEvent.ESTOP_ON: "ESTOP_ON",
    RobotEvent.ESTOP_OFF: "ESTOP_OFF",
}
FOLLOW = {
    "START": FollowCommand.START,
    "UPDATE": FollowCommand.UPDATE,
    "PAUSE": FollowCommand.PAUSE,
    "STOP": FollowCommand.STOP,
}
REASON = {None: 0, "": 0, "NONE": 0, "LOST": 1, "PAUSED": 2, "FOUND": 3, "RESUMED": 4}

CONTROLLER_PARAM_MAP = {
    "v": "FollowPath.desired_linear_vel",
    "look_scaled": "FollowPath.use_velocity_scaled_lookahead_dist",
    "look_dist": "FollowPath.lookahead_dist",
    "look_time": "FollowPath.lookahead_time",
    "look_min": "FollowPath.min_lookahead_dist",
    "look_max": "FollowPath.max_lookahead_dist",
    "reverse": "FollowPath.allow_reversing",
    "rotate": "FollowPath.use_rotate_to_heading",
    "collision_check": "FollowPath.use_collision_detection",
    "regulated": "FollowPath.use_regulated_linear_velocity_scaling",
    "reg_radius": "FollowPath.regulated_linear_scaling_min_radius",
    "reg_min": "FollowPath.regulated_linear_scaling_min_speed",
    "approach": "FollowPath.approach_velocity_scaling_dist",
    "approach_min": "FollowPath.min_approach_linear_velocity",
    "search": "FollowPath.max_robot_pose_search_dist",
    "xy_tol": "general_goal_checker.xy_goal_tolerance",
    "yaw_tol": "general_goal_checker.yaw_goal_tolerance",
    "progress_time": "progress_checker.movement_time_allowance",
    "progress_radius": "progress_checker.required_movement_radius",
}

REVERSE_PARAM_MAP = {
    k: v.replace("FollowPath.", "FollowPathReverse.").replace("general_goal_checker", "reverse_goal_checker")
    for k, v in CONTROLLER_PARAM_MAP.items() if not v.startswith("progress_checker")
}
PLUGIN_PARAMS = ["controller_plugins", "goal_checker_plugins"]


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def _load_clearance() -> dict[str, float]:
    try:
        with open(os.environ.get("FM_GRAPH", ""), encoding="utf-8") as fp:
            return json.load(fp).get("clearance_cm", {})
    except (OSError, ValueError):
        return {}


CLEAR = _load_clearance()


def _corner_radius(node: str | None) -> float:
    return 0.05 if node is not None and CLEAR.get(node, 99) < 15 else 0.18


class Bot:
    def __init__(self, rid: int, home: str, profile: str, occ_map: OccupancyMap1cm | None, graph_data: dict | None):
        self.id, self.home, self.profile = rid, home, profile
        self.pose: tuple[float, float, float] | None = None
        self.tf_pose: tuple[float, float, float] | None = None
        self.tf_stamp_ns: int = 0
        self.no: int | None = None
        self.active_no: int | None = None
        self.active_handle = None
        self.dock_job = None            # 026: (명령 번호, DockJob)
        self.nav_sent_at = {}           # 026: 명령 번호 → 보낸 시각 (수락 응답이 안 오면 다시 보냄)
        self.charger_exit = None        # 026: 충전 칸에서 곧게 나오는 중 {no, args, start, dist, t0}
        self.dock_status = {}           # 026: topic → (문자열, 받은 시각)
        self.dock_pubs = {}             # 026: topic → (enable, bay)
        self.pending_cancel_no: int | None = None
        self.nav_goals = {}  # command -> handle, or None before acceptance
        self.nav_finish = None
        self.heard: set[str] = set()
        self.tf_buffer = Buffer()
        self.cmd_prev_sign: int = 0
        self.cmd_sign_flips: int = 0
        self.scan_seen: bool = False
        self.config_probed: bool = False
        self.plugins: set[str] = set()      # 로봇 controller_server 에 실제로 있는 제어기 · 도착 판정기
        self.map_verified: bool = False
        cfg = default_cfg_for_profile(profile, rid, graph_data)
        self.scan_monitor = ScanPathMonitor(
            rid,
            cfg["footprint"],
            spin_check=(profile == "BASIC"),
            occ_map=occ_map,
            max_speed=float(cfg["v"]),
            fixtures=_station_fixture(graph_data, home),
        )


def _station_fixture(graph_data: dict | None, home: str) -> list[tuple[float, float, float]]:
    """026: 충전 스테이션 V 팔은 지도에 없다. 충전 자리 둘레 25cm 를 고정 설비로 본다 (차체 뒤쪽 점만 무시)."""
    xy = (graph_data or {}).get("nodes", {}).get(home)
    return [(float(xy[0]), float(xy[1]), 0.25)] if xy else []


class RosDriver(Node):
    def __init__(
        self,
        g,
        robots: dict[int, str],
        home_yaw: dict[str, float] | None = None,
        occ_map: OccupancyMap1cm | None = None,
        graph_data: dict | None = None,
    ):
        domain_env = os.environ.get("ROS_DOMAIN_ID")
        domain_id = int(domain_env) if (domain_env and domain_env.isdigit()) else None
        rclpy.init(domain_id=domain_id, signal_handler_options=SignalHandlerOptions.NO)
        super().__init__("fm")
        self.g, self.m, self.q = g, None, queue.Queue()
        self.occ_map = occ_map
        self.graph_data = graph_data or {}
        self.home_yaw = home_yaw or {}
        self.domain_id = domain_id if domain_id is not None else int(os.environ.get("ROS_DOMAIN_ID", "0") or 0)
        self.bots = {i: Bot(i, n, g.profile_of(i), occ_map, graph_data) for i, n in robots.items()}

        self.get_logger().info(
            f"FM RosDriver 초기화: ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', 'default')} · "
            f"FM_NAV={FM_NAV} · 지도={getattr(g, 'map_name', 'unknown')} "
            f"({occ_map.sha256[:12] if occ_map else 'no-grid'}) · 로봇={robots}"
        )

        for b in self.bots.values():
            ns = f"/mate{b.id}"
            self.create_subscription(BatteryStatus, f"{ns}/battery_status", lambda m, b=b: self._on_battery(b, m), BEST)
            self.create_subscription(Float32, f"{ns}/battery/percent", lambda m, b=b: self._on_raw_battery(b, m), BEST)
            self.create_subscription(RobotPose, f"{ns}/robot_pose", lambda m, b=b: self._on_pose(b, m), BEST)
            self.create_subscription(RobotEvent, f"{ns}/robot_event", lambda m, b=b: self._on_event(b, m), RELIABLE)
            self.create_subscription(TFMessage, f"{ns}/tf", lambda m, b=b: self._on_tf(b, m, False), BEST)
            self.create_subscription(TFMessage, f"{ns}/tf_static", lambda m, b=b: self._on_tf(b, m, True), TRANSIENT)
            self.create_subscription(LaserScan, f"{ns}/scan", lambda m, b=b: self._on_scan(b, m), BEST_SCAN)
            self.create_subscription(Twist, f"{ns}/cmd_vel", lambda m, b=b: self._on_cmd_vel(b, m), BEST)
            self.create_subscription(Odometry, f"{ns}/odom", lambda m, b=b: self._on_odom(b, m), qos_profile_sensor_data)
            self.create_subscription(String, f"{ns}/aisle_pass/state", lambda m, b=b: self._on_aisle_pass_state(b, m), 1)
            self.create_subscription(OccupancyGrid, f"{ns}/map", lambda m, b=b: self._on_map_msg(b, m), TRANSIENT_MAP)

            b.nav = ActionClient(self, NavigateThroughPoses, f"{ns}/navigate_through_poses")
            b.fp = ActionClient(self, FollowPath, f"{ns}/follow_path")
            b.dock = ActionClient(self, Dock, f"{ns}/dock")
            b.cv = self.create_publisher(Twist, f"{ns}/cmd_vel", 10)
            for tp in ("dock", "cdock"):
                b.dock_pubs[tp] = (self.create_publisher(Bool, f"{ns}/{tp}/enable", 10),
                                   self.create_publisher(String, f"{ns}/{tp}/bay", 10))
                self.create_subscription(String, f"{ns}/{tp}/status",
                                         lambda m, b=b, tp=tp: b.dock_status.__setitem__(tp, (m.data, time.monotonic())), 10)
            b.mf = self.create_publisher(FollowCommand, f"{ns}/follow_cmd", RELIABLE)
            b.md = self.create_publisher(LcdDisplay, f"{ns}/display", RELIABLE)
            b.ma = self.create_publisher(PoseWithCovarianceStamped, f"{ns}/initialpose", RELIABLE)
            b.ap_pub = self.create_publisher(String, f"{ns}/aisle_pass/request", 1)
            b.mx = self.create_client(SetBool, f"{ns}/emergency_stop")
            b.ctrl_params = self.create_client(GetParameters, f"{ns}/controller_server/get_parameters")
            b.cost_params = self.create_client(GetParameters, f"{ns}/local_costmap/local_costmap/get_parameters")
            b.map_srv = self.create_client(GetMap, f"{ns}/map_server/map")

    def bind(self, manager):
        self.m = manager

    # ---------- Manager 호출 인터페이스 (비동기 큐) ----------
    def navigate(self, rid: int, no: int, poses, prev=None, *, prebuilt_poses=None, reverse: bool = False):
        self.q.put(("nav", rid, no, poses, prev, prebuilt_poses, reverse))

    def cancel_nav(self, rid: int, no: int | None = None):
        self.q.put(("cancel", rid, no))

    def dock(self, rid: int, no: int, direction: str, slot: str, out_heading_deg: float | None = None):
        self.q.put(("dock", rid, no, direction, slot, out_heading_deg))

    def charger_dock(self, rid: int, no: int):
        """026: 충전 자리 근처에서 운전팀 충전 V 라이다 도킹(cdock)으로 마무리."""
        self.q.put(("cdock", rid, no))

    def display(self, rid: int, text: str):
        self.q.put(("display", rid, None, text))

    def follow(self, rid: int, action: str, reason: str, person_id: str | None, theta: float, dist: float):
        self.q.put(("follow", rid, None, action, reason, person_id, theta, dist))

    def estop(self, rid: int, on: bool):
        self.q.put(("estop", rid, None, on))

    def initial_pose(self, rid: int):
        self.q.put(("initial", rid, None))

    @property
    def pos(self):
        return {i: b.tf_pose or b.pose or (0.0, 0.0, 0.0) for i, b in self.bots.items()}

    # ---------- ROS 실행 스레드 ----------
    def start(self):
        self.create_timer(0.05, self._work)
        self.create_timer(0.20, self._publish_aisle_pass)
        self._ex = SingleThreadedExecutor()
        self._ex.add_node(self)
        self._th = threading.Thread(target=self._ex.spin, daemon=True)
        self._th.start()

    def stop(self):
        self._ex.shutdown()
        self._th.join(3)
        self.destroy_node()
        rclpy.try_shutdown()

    def _first(self, b: Bot, kind: str, **d):
        if kind not in b.heard:
            b.heard.add(kind)
            self.m.robot_heard(b.id, kind, d | {"ros_domain_id": self.domain_id})

    def _on_battery(self, b: Bot, m: BatteryStatus):
        if m.robot_id != b.id:
            return self.get_logger().warn(f"/mate{b.id}/battery_status 의 robot_id 가 {m.robot_id} (무시)")
        self._first(b, "MB", percent=round(m.percent, 1), voltage=round(m.voltage, 2))
        self.m.on_battery(b.id, m.percent)
        self._maybe_probe_robot(b)

    def _on_raw_battery(self, b: Bot, m: Float32):
        if not math.isfinite(m.data):
            return
        self._first(b, "MB", percent=round(float(m.data), 1), source="battery/percent")
        self.m.on_battery(b.id, float(m.data))
        self._maybe_probe_robot(b)

    def _on_pose(self, b: Bot, m: RobotPose):
        if m.robot_id != b.id:
            return self.get_logger().warn(f"/mate{b.id}/robot_pose 의 robot_id 가 {m.robot_id} (무시)")
        if m.localized:
            b.pose = (m.x, m.y, m.yaw)
        self._first(b, "MP", localized=m.localized, x=round(m.x, 3), y=round(m.y, 3))
        self.m.on_pose(b.id, m.localized, m.x, m.y, m.yaw)
        self._maybe_probe_robot(b)

    def _on_event(self, b: Bot, m: RobotEvent):
        if m.robot_id != b.id:
            return self.get_logger().warn(f"/mate{b.id}/robot_event 의 robot_id 가 {m.robot_id} (무시)")
        name = EVENT.get(m.event, f"알 수 없음 {m.event}")
        self.m.on_robot_event(b.id, name, m.battery)
        if m.event == RobotEvent.READY:
            self._initial(b)

    def _on_cmd_vel(self, b: Bot, m: Twist):
        if b.active_no is None or abs(m.linear.x) < 0.005:
            return
        sgn = 1 if m.linear.x > 0 else -1
        if b.cmd_prev_sign != 0 and sgn != b.cmd_prev_sign:
            b.cmd_sign_flips += 1
        b.cmd_prev_sign = sgn

    def _on_odom(self, b: Bot, m: Odometry):
        if self.m is not None:
            t = m.twist.twist
            self.m.on_odom(b.id, t.linear.x, t.linear.y, t.angular.z)

    def _on_aisle_pass_state(self, b: Bot, m: String):
        if self.m is None:
            return
        try:
            self.m.on_aisle_pass_state(b.id, json.loads(m.data))
        except ValueError:
            pass

    def _publish_aisle_pass(self):
        if self.m is None:
            return
        for b in self.bots.values():
            req = self.m.aisle_pass_request_for(b.id)
            if req is not None:
                b.ap_pub.publish(String(data=json.dumps(req, ensure_ascii=False)))

    def _on_tf(self, b: Bot, msg: TFMessage, static: bool):
        put = b.tf_buffer.set_transform_static if static else b.tf_buffer.set_transform
        for tf in msg.transforms:
            put(tf, f"mate{b.id}")
        if not static:
            self._refresh_tf_pose(b)

    def _refresh_tf_pose(self, b: Bot) -> tuple[tuple[float, float, float] | None, int]:
        try:
            tr = b.tf_buffer.lookup_transform("map", "base_footprint", Time())
        except TransformException:
            return b.tf_pose, b.tf_stamp_ns
        stamp_ns = tr.header.stamp.sec * 1_000_000_000 + tr.header.stamp.nanosec
        xy_yaw = (tr.transform.translation.x, tr.transform.translation.y, yaw_of(tr.transform.rotation))
        b.tf_pose, b.tf_stamp_ns = xy_yaw, stamp_ns
        odom_pose = None
        try:
            otr = b.tf_buffer.lookup_transform("odom", "base_footprint", Time.from_msg(tr.header.stamp))
            odom_pose = (otr.transform.translation.x, otr.transform.translation.y, yaw_of(otr.transform.rotation))
        except TransformException:
            pass
        b.scan_monitor.update_pose(PoseSample(stamp_ns, (xy_yaw[0], xy_yaw[1]), xy_yaw[2], odom_pose))
        if self.m is not None:
            self.m.on_tf_pose(b.id, xy_yaw[0], xy_yaw[1], xy_yaw[2], stamp_ns)
        return xy_yaw, stamp_ns

    def _on_scan(self, b: Bot, scan: LaserScan):
        b.scan_seen = True
        stamp = Time.from_msg(scan.header.stamp)
        stamp_ns = stamp.nanoseconds
        try:
            scan_frame = scan.header.frame_id.lstrip("/") or "laser"
            stf = b.tf_buffer.lookup_transform("base_footprint", scan_frame, stamp).transform
            mtf = b.tf_buffer.lookup_transform("map", "base_footprint", stamp).transform
            sensor_off = (stf.translation.x, stf.translation.y, yaw_of(stf.rotation))
            cap_pose = (mtf.translation.x, mtf.translation.y, yaw_of(mtf.rotation))
        except TransformException:
            cap_pose = b.tf_pose or b.pose
            if cap_pose is None:
                return
            sensor_off = (-0.017, 0.0, math.pi)
        b.scan_monitor.receive_scan(
            stamp_ns=stamp_ns,
            rx_mono=time.monotonic(),
            angle_min=scan.angle_min,
            angle_increment=scan.angle_increment,
            range_min=scan.range_min,
            range_max=scan.range_max,
            ranges=scan.ranges,
            capture_map_pose=cap_pose,
            sensor_offset_xy_yaw=sensor_off,
        )

    def _on_map_msg(self, b: Bot, grid: OccupancyGrid):
        if b.map_verified or self.occ_map is None or self.m is None:
            return
        info = grid.info
        ok, detail = self.occ_map.verify_ros_grid(
            info.width, info.height, info.resolution, (info.origin.position.x, info.origin.position.y), grid.data
        )
        b.map_verified = True
        self.m.on_map_verified(b.id, ok, detail)

    def _maybe_probe_robot(self, b: Bot):
        if not b.config_probed and b.ctrl_params.service_is_ready() and b.cost_params.service_is_ready():
            b.config_probed = True
            req1 = GetParameters.Request(names=list(CONTROLLER_PARAM_MAP.values()))
            req2 = GetParameters.Request(names=["footprint", "footprint_padding"])
            f1 = b.ctrl_params.call_async(req1)
            f2 = b.cost_params.call_async(req2)
            f0 = b.ctrl_params.call_async(GetParameters.Request(names=PLUGIN_PARAMS))
            f3 = []

            def _try_finish(_):
                if not (f0.done() and f1.done() and f2.done()) or (f3 and not f3[0].done()):
                    return
                try:
                    if not f3:
                        b.plugins = {n for v in f0.result().values for n in (parameter_value_to_python(v) or [])}
                        if {"FollowPathReverse", "reverse_goal_checker"} <= b.plugins:
                            f3.append(b.ctrl_params.call_async(GetParameters.Request(names=list(REVERSE_PARAM_MAP.values()))))
                            f3[0].add_done_callback(_try_finish)
                            return
                    v1 = [parameter_value_to_python(v) for v in f1.result().values]
                    v2 = [parameter_value_to_python(v) for v in f2.result().values]
                    if len(v1) == len(CONTROLLER_PARAM_MAP) and len(v2) == 2:
                        cfg = dict(zip(CONTROLLER_PARAM_MAP.keys(), v1))
                        fp_raw, pad_raw = v2
                        if isinstance(fp_raw, str) and fp_raw:
                            cfg["footprint"] = [tuple(map(float, pt)) for pt in ast.literal_eval(fp_raw)]
                        if isinstance(pad_raw, (int, float)) and math.isfinite(pad_raw):
                            cfg["footprint_padding"] = float(pad_raw)
                        # 후진 전용 제어기가 없는 로봇은 전진과 같은 제어기로 후진하므로 검증도 그 값으로 한다
                        cfg["rev"] = {k: cfg[k] for k in REVERSE_PARAM_MAP}
                        if f3:
                            v3 = [parameter_value_to_python(v) for v in f3[0].result().values]
                            if len(v3) != len(REVERSE_PARAM_MAP):
                                raise ValueError("후진 제어기 설정을 모두 읽지 못함")
                            cfg["rev"] = dict(zip(REVERSE_PARAM_MAP, v3))
                        cfg["exact_verified"] = True
                        if self.m is not None:
                            self.m.on_robot_config(b.id, cfg)
                except Exception as exc:
                    self.get_logger().warn(f"mate{b.id} Nav2 설정 읽기 실패: {exc}")

            f0.add_done_callback(_try_finish)
            f1.add_done_callback(_try_finish)
            f2.add_done_callback(_try_finish)

        if not b.map_verified and self.occ_map is not None and b.map_srv.service_is_ready():
            b.map_verified = True
            fut = b.map_srv.call_async(GetMap.Request())
            fut.add_done_callback(lambda f: self._on_map_srv_done(b, f))

    def _on_map_srv_done(self, b: Bot, fut):
        try:
            grid = fut.result().map
            b.map_verified = False
            self._on_map_msg(b, grid)
        except Exception as exc:
            self.get_logger().warn(f"mate{b.id} 지도 서비스 확인 실패: {exc}")

    def _work(self):
        if self.m is not None:
            self._dock_tick()
            self._charger_exit_tick()
            self._nav_accept_watch()
        while not self.q.empty():
            kind, rid, no, *a = self.q.get()
            b = self.bots[rid]
            try:
                {
                    "nav": self._nav,
                    "cancel": self._cancel,
                    "dock": self._dock,
                    "cdock": self._cdock,
                    "display": self._display,
                    "follow": self._follow,
                    "estop": self._estop,
                    "initial": lambda b, *_: self._initial(b),
                }[kind](b, no, *a)
            except Exception as e:
                self.get_logger().error(f"mate{rid} {kind} 보내기 실패: {e}")

        # 라이다 지연·동적 장애물 주기 감시
        if FM_NAV == "follow" and FM_SCAN_GUARD and self.m is not None:
            now_mono = time.monotonic()
            clock_ns = self.get_clock().now().nanoseconds
            for b in self.bots.values():
                if not b.scan_seen:
                    continue
                if b.no in b.nav_goals and b.scan_monitor.cursor is not None and not b.scan_monitor.active_reverse:
                    reason = b.scan_monitor.evaluate(now_mono, clock_ns)
                    if reason:
                        self.m.on_scan_block(b.id, b.no, reason, b.scan_monitor.last_hit, cursor=b.scan_monitor.cursor)
                elif self.m.is_scan_waiting(b.id):
                    if not self.m.is_aisle_pass_driving(b.id) and b.scan_monitor.ready_to_resume(now_mono, clock_ns):
                        rem = b.scan_monitor.cursor.remaining_poses() if b.scan_monitor.cursor else []
                        self.m.on_scan_clear(b.id, rem, b.scan_monitor.wall_agreement_ratio())

    # ---------- MA 초기 위치 ----------
    def _initial(self, b: Bot, *_):
        n = self.g.nodes[b.home]
        m = PoseWithCovarianceStamped()
        m.header.frame_id, m.header.stamp = "map", self.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = n.x, n.y
        yaw = self.home_yaw.get(b.home, -math.pi / 2)
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        for i in (0, 7, 35):
            m.pose.covariance[i] = 0.01
        b.ma.publish(m)
        self.m.robot_sent(b.id, "MA", {"x": n.x, "y": n.y, "yaw": round(yaw, 3), "home": b.home})

    # ---------- MD · MF · MX ----------
    def _display(self, b: Bot, _, text: str):
        m = LcdDisplay()
        m.robot_id, m.text = b.id, text
        m.color = m.led = LcdDisplay.COLOR_YELLOW if "대기" in text else LcdDisplay.COLOR_WHITE
        b.md.publish(m)

    def _follow(self, b: Bot, _, action: str, reason: str, person_id: str | None, theta: float, dist: float):
        m = FollowCommand()
        m.robot_id, m.action, m.reason = b.id, FOLLOW[action], REASON.get(reason, 0)
        m.person_id = person_id or ""
        m.theta_deg, m.distance_m = float(theta or 0.0), float(dist or 0.0)
        m.stamp = self.get_clock().now().to_msg()
        b.mf.publish(m)

    def _estop(self, b: Bot, _, on: bool):
        if not b.mx.service_is_ready():
            return self.get_logger().error(f"mate{b.id} 비상 정지 서비스가 없음")
        b.mx.call_async(SetBool.Request(data=bool(on)))

    # ---------- MN 이동 및 취소 ----------
    def _cancel(self, b: Bot, no: int | None):
        ex = getattr(b, "charger_exit", None)
        if ex is not None and (no is None or ex["no"] == no):
            b.charger_exit = None
            for _ in range(3):
                b.cv.publish(Twist())
            self.m.nav_result(b.id, ex["no"], False, status="CANCELED", error_msg="충전 칸 나오기 중지")
            return
        if getattr(b, "dock_job", None) is not None and (no is None or b.dock_job[0] == no):
            job_no, job = b.dock_job
            b.dock_job = None
            self._dock_send(b, job.topic, job.abort())
            self.get_logger().info(f"mate{b.id} 도킹 #{job_no} 중지 ({job.topic})")
            self.m.nav_result(b.id, job_no, False, status="CANCELED", error_msg="도킹 중지")
            return
        target_no = no if no is not None else (b.active_no or b.no)
        if target_no is None:
            return
        if any(command <= target_no for command in b.nav_goals):
            b.pending_cancel_no = target_no
            for command, handle in list(b.nav_goals.items()):
                if command <= target_no and handle is not None:
                    handle.cancel_goal_async()
            return
        if b.active_handle is not None and (no is None or b.active_no == no):
            h = b.active_handle
            self.get_logger().info(f"mate{b.id} 활성 목표 #{b.active_no} 취소 요청 전송")
            h.cancel_goal_async()
        else:
            b.pending_cancel_no = target_no

    def _nav(self, b: Bot, no: int, poses, prev=None, prebuilt_poses=None, reverse: bool = False):
        b.cmd_prev_sign = 0
        b.cmd_sign_flips = 0
        if FM_NAV == "follow":
            if not reverse and self._start_charger_exit(b, no, (poses, prev, prebuilt_poses, reverse)):
                return
            return self._follow_path(b, no, poses, prev, prebuilt_poses=prebuilt_poses, reverse=reverse)
        goal = NavigateThroughPoses.Goal()
        for _, x, y, yaw in poses:
            p = PoseStamped()
            p.header.frame_id = "map"
            p.pose.position.x, p.pose.position.y = x, y
            p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            goal.poses.append(p)
        b.no = no
        if not b.nav.server_is_ready():
            self.get_logger().warn(f"mate{b.id} Nav2 가 안 보임")
            return self._queue_nav_result(b, no, "ABORTED", error_msg="Nav2 서버 미연결")
        self._send_nav_goal(b, no, b.nav, goal)

    def _follow_path(self, b: Bot, no: int, poses, prev=None, *, prebuilt_poses=None, reverse: bool = False):
        cur_pose = b.tf_pose or b.pose
        if prebuilt_poses is not None:
            pose_triples = list(prebuilt_poses)
            is_rev = bool(reverse)
        else:
            names = [n for n, *_ in poses]
            if all(isinstance(n, str) and n in self.g.nodes for n in names) and len(names) >= 1:
                pose_triples, is_rev = build_segment_poses(self.g, b.id, names, current_pose=cur_pose, prev_node=prev)
            else:
                pts = [(x, y) for _, x, y, _ in poses]
                if prev is not None and cur_pose:
                    pn, px, py = prev
                    if math.hypot(cur_pose[0] - px, cur_pose[1] - py) > 0.02 and (
                        math.hypot(cur_pose[0] - pts[0][0], cur_pose[1] - pts[0][1])
                        > math.hypot(px - pts[0][0], py - pts[0][1]) - 0.01
                    ):
                        pts, names = [(px, py)] + pts, [pn] + names
                if cur_pose and math.hypot(cur_pose[0] - pts[0][0], cur_pose[1] - pts[0][1]) > 0.03:
                    pts, names = [cur_pose[:2]] + pts, [None] + names
                dense = graph_path.dense_path(pts, radii=[_corner_radius(n) for n in names])
                pose_triples = [(x, y, yw) for (x, y), yw in zip(dense, graph_path.yaws(dense))]
                is_rev = bool(reverse)

        path = NavPath()
        path.header.frame_id = "map"
        for x, y, yaw in pose_triples:
            p = PoseStamped()
            p.header = path.header
            p.pose.position.x, p.pose.position.y = float(x), float(y)
            p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            path.poses.append(p)

        goal = FollowPath.Goal()
        goal.path = path
        controller, checker = "FollowPath", "general_goal_checker"
        if is_rev and {"FollowPathReverse", "reverse_goal_checker"} <= b.plugins:
            controller, checker = "FollowPathReverse", "reverse_goal_checker"
        elif not is_rev and "through_goal_checker" in b.plugins and poses and poses[-1][0] != self.m.robots[b.id].goal:
            checker = "through_goal_checker"        # 최종 목적지가 아닌 대기 노드 · 주차 전환점
        way = "REV" if is_rev else "FWD"
        goal.controller_id = os.environ.get(f"FM_{way}_CONTROLLER", controller)
        goal.goal_checker_id = os.environ.get(f"FM_{way}_GOAL_CHECKER", checker)

        b.no = no
        field = self.g.map_meta.get("field_validation", {})
        if self.occ_map is not None and field.get("robot") == b.id:
            cfg = self.m.robots[b.id].nav_cfg
            padding = cfg["footprint_padding"] + float(field["extra_padding_m"])
            check = pose_triples
            if not is_rev:
                home = self.g.nodes.get(self.m.robots[b.id].charger)
                check = skip_charger_exit(pose_triples, (home.x, home.y) if home else None)
            try:
                self.occ_map.check_static_poses(check, cfg["footprint"], padding=padding,
                                                sample_step=field["sample_step_m"])
            except ValueError as exc:
                if not self._start_turn_ok(b, cfg, pose_triples, is_rev, padding, field):
                    self.get_logger().warn(f"mate{b.id} 경로 전송 보류: {exc}")
                    return self._queue_nav_result(b, no, "ABORTED", error_msg=str(exc))
                self.get_logger().info(f"mate{b.id} 출발 부분 지도 검사 대신 RPP 재생으로 통과: {exc}")
        b.scan_monitor.track_path(pose_triples, reverse=is_rev)
        if not b.fp.server_is_ready():
            self.get_logger().warn(f"mate{b.id} follow_path 가 안 보임")
            return self._queue_nav_result(b, no, "ABORTED", error_msg="follow_path 서버 미연결")
        self._send_nav_goal(b, no, b.fp, goal)

    def _send_nav_goal(self, b: Bot, no: int, client, goal):
        b.nav_goals[no] = None
        b.nav_sent_at[no] = time.monotonic()
        try:
            future = client.send_goal_async(goal)
        except Exception as exc:
            return self._queue_nav_result(b, no, "ABORTED", error_msg=str(exc))
        future.add_done_callback(lambda f: self._nav_accepted(b, no, f))

    def _nav_accepted(self, b: Bot, no: int, f):
        try:
            handle = f.result()
        except Exception as exc:
            return self._queue_nav_result(b, no, "ABORTED", error_msg=str(exc))
        if handle is None or not handle.accepted:
            return self._queue_nav_result(b, no, "REJECTED", error_msg="controller_server 목표 거절")
        if no not in b.nav_goals:                 # 026: 수락이 너무 늦어 이미 실패 처리한 목표 → 바로 취소
            handle.cancel_goal_async()
            return
        b.nav_goals[no] = handle
        if b.active_no is None or no >= b.active_no:
            b.active_handle, b.active_no = handle, no
        if no == b.no:
            self.m.nav_accepted(b.id, no)
        if (b.pending_cancel_no is not None and no <= b.pending_cancel_no
                or b.active_no > no or b.nav_finish is not None):
            handle.cancel_goal_async()
        handle.get_result_async().add_done_callback(lambda r: self._nav_finished(b, no, r))

    def _nav_finished(self, b: Bot, no: int, r):
        try:
            wrapped = r.result()
        except Exception as exc:
            return self._queue_nav_result(b, no, "ABORTED", error_msg=str(exc))
        if wrapped is None:
            return self._queue_nav_result(b, no, "ABORTED", error_msg="결과 응답 없음")
        status = {
            GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
            GoalStatus.STATUS_CANCELED: "CANCELED",
        }.get(wrapped.status, "ABORTED")
        result = wrapped.result
        self._queue_nav_result(
            b, no, status, int(getattr(result, "error_code", 0) or 0),
            str(getattr(result, "error_msg", "") or ""),
        )

    def _queue_nav_result(self, b: Bot, no: int, status: str, error_code: int = 0, error_msg: str = ""):
        b.nav_goals.pop(no, None)
        if b.active_no == no:
            b.active_handle, b.active_no = None, None
        if no == b.no:
            b.nav_finish = (no, status, error_code, error_msg)
            for command, handle in list(b.nav_goals.items()):
                already_canceling = b.pending_cancel_no is not None and command <= b.pending_cancel_no
                if command < no and handle is not None and not already_canceling:
                    handle.cancel_goal_async()
        if b.nav_finish is None:
            return
        current, status, code, message = b.nav_finish
        if current != b.no:
            b.nav_finish = None
            return
        if any(command <= current for command in b.nav_goals):
            return
        b.nav_finish = None
        if b.pending_cancel_no == current:
            b.pending_cancel_no = None
        tf_pose, tf_stamp = self._refresh_tf_pose(b)
        if not self.m.is_scan_waiting(b.id):
            b.scan_monitor.clear_tracking()
        self.m.nav_result(
            b.id, current, status == "SUCCEEDED", status=status,
            error_code=code, error_msg=message, actual_pose=tf_pose or b.pose,
            tf_stamp_ns=tf_stamp, cmd_sign_flips=b.cmd_sign_flips,
        )

    # ---------- MK 도킹 ----------
    def _dock_start(self, b: Bot, no: int, topic: str, bay: str | None, timeout: float):
        if b.dock_job is not None:
            old_no, old = b.dock_job
            self._dock_send(b, old.topic, old.abort())
            self.m.dock_result(b.id, old_no, False, "새 도킹 명령으로 중단")
        b.dock_job = (no, DockJob(topic=topic, bay=bay, started=time.monotonic(), timeout=timeout))
        self.get_logger().info(f"mate{b.id} 도킹 #{no} 시작 /mate{b.id}/{topic} bay={bay}")
        self.m.dock_accepted(b.id, no)

    def _dock_send(self, b: Bot, topic: str, step) -> None:
        en, bay = b.dock_pubs[topic]
        if step.bay is not None:
            bay.publish(String(data=step.bay))
        if step.enable is not None:
            for _ in range(1 if step.enable else 3):
                en.publish(Bool(data=step.enable))

    def _dock_tick(self) -> None:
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

    def _nav_accept_watch(self) -> None:
        """026: 로봇 Nav2 가 막 켜지는 중이면 목표 수락 응답이 영영 안 올 수 있다 (12-15 재부팅 직후 첫 주행 멈춤).
        NAV_ACCEPT_S 안에 수락이 없으면 실패로 돌려 관제가 2초 뒤 다시 보내게 한다."""
        now = time.monotonic()
        for b in self.bots.values():
            for no, sent in list(b.nav_sent_at.items()):
                if b.nav_goals.get(no, 0) is not None:          # 수락됨 또는 이미 끝남
                    b.nav_sent_at.pop(no, None)
                elif now - sent > NAV_ACCEPT_S:
                    b.nav_sent_at.pop(no, None)
                    self.get_logger().warn(f"mate{b.id} 주행 목표 #{no} 수락 응답 없음 {NAV_ACCEPT_S:.0f}초 → 다시 보냄")
                    self._queue_nav_result(b, no, "ABORTED", error_msg=f"Nav2 수락 응답 없음 {NAV_ACCEPT_S:.0f}초")

    def _start_turn_ok(self, b: Bot, cfg: dict, poses, is_rev: bool, padding: float, field: dict) -> bool:
        """026: 칸에서 나온 직후처럼 로봇 방향과 경로 첫 방향이 다르면, 정지 검사는 로봇이 경로 방향으로 '순간 이동'한
        자세를 보고 뒤꽁무니가 옆 선반에 닿는다고 거부한다. 출발 15cm 뒤로는 정지 검사, 앞부분은 실제 RPP 움직임 재생으로 본다."""
        cur = b.tf_pose or b.pose
        if is_rev or cur is None or len(poses) < 2:
            return False
        tail = [p for p in poses if math.hypot(p[0] - cur[0], p[1] - cur[1]) > START_TURN_M]
        try:
            if tail:
                self.occ_map.check_static_poses(tail, cfg["footprint"], padding=padding, sample_step=field["sample_step_m"])
        except ValueError:
            return False
        rep = replay_rpp(list(poses), cur, cfg, self.occ_map)
        return bool(rep.ok)

    def _start_charger_exit(self, b: Bot, no: int, args) -> bool:
        pose = b.tf_pose or b.pose
        home = self.g.nodes.get(self.m.robots[b.id].charger) if self.m is not None else None
        if pose is None or home is None or math.hypot(pose[0] - home.x, pose[1] - home.y) > 0.15:
            return False
        depth = (pose[0] - home.x) * math.cos(pose[2]) + (pose[1] - home.y) * math.sin(pose[2])
        if depth > -0.01:
            return False                    # 024 후진 주차 자리(충전 자리 앞)는 그대로 출발
        dist = min(CHARGER_EXIT_MAX, -depth + CHARGER_EXIT_PAST)
        b.charger_exit = {"no": no, "args": args, "start": pose, "dist": dist, "t0": time.monotonic()}
        self.get_logger().info(f"mate{b.id} 충전 칸에서 곧게 {dist * 100:.1f}cm 나온 뒤 경로 #{no} 보냄")
        return True

    def _charger_exit_tick(self) -> None:
        for b in self.bots.values():
            ex = b.charger_exit
            if ex is None:
                continue
            pose = b.tf_pose or b.pose
            sx, sy, syaw = ex["start"]
            moved = (pose[0] - sx) * math.cos(syaw) + (pose[1] - sy) * math.sin(syaw) if pose else 0.0
            late = time.monotonic() - ex["t0"] > ex["dist"] / CHARGER_EXIT_V + 4.0
            if moved < ex["dist"] and not late:
                b.cv.publish(Twist(linear=Vector3(x=CHARGER_EXIT_V)))
                continue
            b.charger_exit = None
            for _ in range(3):
                b.cv.publish(Twist())
            if moved < ex["dist"]:
                self.get_logger().warn(f"mate{b.id} 충전 칸에서 못 나옴 ({moved * 100:.1f}/{ex['dist'] * 100:.1f}cm)")
                self._queue_nav_result(b, ex["no"], "ABORTED", error_msg=f"충전 칸에서 못 나옴 {moved * 100:.1f}cm")
                continue
            poses, prev, prebuilt, reverse = ex["args"]
            self._follow_path(b, ex["no"], poses, prev, prebuilt_poses=prebuilt, reverse=reverse)

    def _cdock(self, b: Bot, no: int):
        self._dock_start(b, no, "cdock", None, min(FM_DOCK_TIMEOUT, 90.0))

    def _dock(self, b: Bot, no: int, direction: str, slot: str, out_heading_deg: float | None = None):
        if FM_DOCK_LINK == "topic":
            bay = slot if direction == "IN" else (
                f"{slot}@out" if out_heading_deg is None else f"{slot}@out:{out_heading_deg:.0f}")
            return self._dock_start(b, no, "dock", bay, FM_DOCK_TIMEOUT)
        goal = Dock.Goal()
        goal.robot_id = b.id
        goal.direction = Dock.Goal.IN if direction == "IN" else Dock.Goal.OUT
        goal.slot_id = slot
        if not b.dock.server_is_ready():
            return self.m.dock_result(b.id, no, False, "로봇 도킹 기능이 안 보임")
        b.dock.send_goal_async(goal).add_done_callback(lambda f: self._dock_accepted(b, no, f))

    def _dock_accepted(self, b: Bot, no: int, f):
        h = f.result()
        if h is None or not h.accepted:
            return self.m.dock_result(b.id, no, False, "로봇이 거절")
        b.active_handle = h
        b.active_no = no
        self.m.dock_accepted(b.id, no)

        def done(r):
            if b.active_no == no:
                b.active_handle = None
                b.active_no = None
            res = r.result()
            ok = res is not None and res.status == GoalStatus.STATUS_SUCCEEDED and res.result.success
            self.m.dock_result(b.id, no, ok, "" if ok else (res.result.message if res is not None else "답 없음"))

        h.get_result_async().add_done_callback(done)
