"""Run the follow controller against one loopback-forwarded vision session."""
import argparse
from dataclasses import asdict
from http.client import HTTPConnection, HTTPException
import json
from math import isfinite
from pathlib import Path
from queue import Empty, Full, Queue
import re
import signal
import secrets
from socket import gethostname
from threading import Event, Lock, Thread
from time import monotonic, monotonic_ns, perf_counter_ns, time_ns
from types import SimpleNamespace

from ..sensor_fusion.scan import Scan, matrix
from ..settings import PACKAGE, read_yaml
from .actuation import CONTROLLER, exclusive_path, load_profile, stamp_ns
from .camera_origin import camera_key
from .controller import Decision, FollowController, PERIOD_S, Settings, fresh
from .follow_state import POLICIES, FollowAuthority
from .shadow import Shadow, vision_observation

STOP_LATCH = {"command_timeout", "communication_unavailable", "unexpected_source", "target_unlocked", "target_lock_mismatch",
              "target_lost", "session_not_running", "camera_stale_or_invalid", "local_scan_unavailable",
              "local_scan_stale", "local_scan_invalid", "local_tf_unavailable", "local_path_unobserved",
              "odometry_stale_or_invalid"}

# The peer closed a kept connection before replying; nothing of this request was answered.
STALE_CONNECTION = {"RemoteDisconnected", "ConnectionResetError", "BrokenPipeError", "ConnectionAbortedError"}


def arguments(*, dry_run_only=False):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", required=True, type=Path)
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--session", required=True)
    parser.add_argument("--track-id", type=int, required=True)
    parser.add_argument("--lock-generation", type=int, required=True)
    parser.add_argument("--log", type=Path, required=True)
    if dry_run_only:
        parser.set_defaults(enable_motion=False)
    else:
        parser.add_argument("--enable-motion", action="store_true")
    parser.add_argument("--camera-key-file", type=Path)
    parser.add_argument("--enable-rotation", action="store_true")
    parser.add_argument("--linear-mps", type=float, default=0.05)
    parser.add_argument("--angular-radps", type=float, default=0.15)
    parser.add_argument("--angular-kp", type=float, default=0.86)
    parser.add_argument("--rotation-exit-deg", type=float, default=3.0)
    parser.add_argument("--rotation-clearance-radius-m", type=float)
    # legacy: any stop reason releases motor authority (unchanged default). pause_hold: a bearing pause
    # keeps authority at speed 0. transient_pause: pause_hold + a link/camera gap keeps authority at speed 0 for at
    # most 1 s (follow_state.TRANSIENT_PAUSE). Non-default choices are for approved validation only.
    parser.add_argument("--authority-policy", choices=sorted(POLICIES), default="legacy")
    # A (default): deployed path, AI LiDAR gates the intent, 6-degree local coverage. E: the AI's LiDAR-free intent
    # (vision_following_intent) and the occlusion-aware local path rule; the robot's own LiDAR is the only path gate.
    parser.add_argument("--control-path", choices=("A", "E"), default="A")
    # Log the B, C, E candidates and simulated authorities from the same inputs (dry run only).
    parser.add_argument("--shadow", action="store_true")
    # Adds shadow variant R (rotation candidates of E, no motor output) with this clearance radius.
    parser.add_argument("--shadow-rotation-radius-m", type=float)
    args = parser.parse_args()
    if args.shadow_rotation_radius_m is not None and not args.shadow:
        parser.error("--shadow-rotation-radius-m needs --shadow")
    if not re.fullmatch(r"[A-Za-z0-9_-]{1,128}", args.session) or not 0 < args.port < 65536:
        parser.error("Invalid session ID or loopback port")
    args.profile = load_profile(args.profile)
    if args.enable_motion and gethostname().split(".")[0] != args.profile["robot_id"]:
        parser.error("Motor output requires the verified profile host")
    if args.enable_motion and args.camera_key_file is None:
        parser.error("Motor output requires the robot camera key")
    if args.enable_motion and args.shadow:
        parser.error("Shadow comparison is for dry runs without motor output")
    if args.control_path != "A" and args.shadow:
        parser.error("Shadow candidates are compared against the deployed A path")
    return args


class OperatorControl:
    """Consume each UI request once; a new process never inherits a start."""
    def __init__(self):
        self.instance = secrets.token_urlsafe(18)
        self.sequence = 0
        self.synchronized = False

    def consume(self, request, request_age_ns, track_id, generation):
        if not isinstance(request, dict):
            return "stop", "operator_control_unavailable"
        sequence = request.get("sequence")
        action = request.get("action")
        if type(sequence) is not int or sequence < 0 or action not in ("start", "stop"):
            return "stop", "operator_control_invalid"
        if not self.synchronized:
            self.sequence = sequence
            self.synchronized = True
            return "stop", "control_released" if action == "stop" else "operator_start_not_inherited"
        if sequence < self.sequence:
            return "stop", "operator_request_out_of_order"
        if sequence == self.sequence:
            return ("stop", "control_released") if action == "stop" else (None, None)
        self.sequence = sequence
        if action == "stop":
            return "stop", "control_released"
        age = request.get("age_ms")
        if (type(age) not in (int, float) or not isfinite(age) or age < 0
                or request_age_ns < 0 or age * 1e6 + request_age_ns >= 300_000_000):
            return "stop", "operator_start_expired"
        if (request.get("instance") != self.instance
                or type(request.get("target_id")) is not int
                or type(request.get("lock_generation")) is not int
                or (request["target_id"], request["lock_generation"]) != (track_id, generation)):
            return "stop", "operator_start_target_or_instance_mismatch"
        return "start", None


class InputPoller:
    def __init__(self, port, session):
        self.port = port
        self.path = f"/api/sessions/{session}/follow-input"
        self.value = None
        self.lock = Lock()
        self.stop = Event()
        self.control_status = None
        self.control_status_tick = None
        self.connections = 0
        self.thread = Thread(target=self.run, daemon=True)
        self.thread.start()

    def take(self):
        with self.lock:
            value, self.value = self.value, None
            return value

    def report(self, status):
        with self.lock:
            self.control_status = dict(status)
            self.control_status_tick = monotonic_ns()

    def run(self):
        # One loopback connection is kept while the API keeps it open (HTTP/1.1). A new
        # connection per poll costs a tunnel channel each time (PF-18). Any failure, a non-200
        # status or a response that was not read to its end discards the connection, so a late
        # answer to an earlier request can never be read as the reply to a later one. Only when a
        # kept connection turns out to be closed by the peer before any reply (idle close of a
        # keep-alive connection) is the same request sent once more on a new connection; the age
        # is still measured from the first attempt. The 0.2 s socket timeout and the STOP on a
        # failed poll are unchanged.
        self.connection = None
        try:
            while not self.stop.is_set():
                started = monotonic_ns()
                reused = self.connection is not None
                observation, status, error = self.request()
                if error in STALE_CONNECTION and reused:
                    observation, status, error = self.request()
                received = monotonic_ns()
                diagnostic = dict(request_started_monotonic_ns=started,
                                  request_finished_monotonic_ns=received,
                                  request_finished_wall_ns=time_ns(),
                                  elapsed_ms=(received-started)/1e6,
                                  status=status, error=error,
                                  connection_reused=reused, connections_opened=self.connections)
                with self.lock:
                    self.value = observation, started, received, diagnostic
                self.stop.wait(max(0., PERIOD_S - (monotonic_ns() - started) / 1e9))
        finally:
            self.discard()

    def discard(self):
        if self.connection is not None:
            self.connection.close()
            self.connection = None

    def request(self):
        if self.connection is None:
            self.connection = HTTPConnection("127.0.0.1", self.port, timeout=0.2)
            self.connections += 1
        status = None
        try:
            headers = {"Cache-Control": "no-store"}
            with self.lock:
                report = self.control_status
                report_tick = self.control_status_tick
            if report is not None and fresh(report_tick, monotonic_ns()):
                headers["X-Follow-Status"] = json.dumps(report, separators=(",", ":"))
            self.connection.request("GET", self.path, headers=headers)
            with self.connection.getresponse() as response:
                status = response.status
                if response.status != 200:
                    raise ValueError("Follow input unavailable")
                payload = response.read(4097)
                if len(payload) > 4096 or not response.isclosed():
                    raise ValueError("Invalid follow input")
                observation = json.loads(payload)
                if not isinstance(observation, dict):
                    raise ValueError("Invalid follow input")
                if response.will_close:
                    self.discard()
            return observation, status, None
        except (OSError, ValueError, HTTPException, RecursionError) as exc:
            self.discard()
            return None, status, type(exc).__name__

    def close(self, timeout=1.):
        self.stop.set()
        self.thread.join(timeout)


class CommandLog:
    def __init__(self, output):
        self.output = output
        self.queue = Queue(maxsize=100)
        self.stop = Event()
        self.failed = Event()
        self.thread = Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        try:
            while not self.stop.is_set() or not self.queue.empty():
                try:
                    record = self.queue.get(timeout=0.05)
                except Empty:
                    continue
                self.output.write(json.dumps(record, allow_nan=False) + "\n")
                self.output.flush()
        except (OSError, ValueError):
            self.failed.set()

    def add(self, record):
        try:
            self.queue.put_nowait(record)
        except Full:
            self.failed.set()


def main(*, dry_run_only=False):
    args = arguments(dry_run_only=dry_run_only)
    profile = args.profile
    namespace, motor_topic = profile["ros_namespace"], profile["motor_topic"]
    settings = Settings(args.track_id, args.lock_generation, profile["robot_id"], profile["id"],
                        enable_motion=args.enable_motion,
                        enable_rotation=args.enable_rotation, linear_mps=args.linear_mps,
                        angular_radps=args.angular_radps,
                        angular_kp=args.angular_kp, rotation_exit_deg=args.rotation_exit_deg,
                        rotation_clearance_radius_m=args.rotation_clearance_radius_m)
    origin_key = camera_key(args.camera_key_file) if args.camera_key_file else None
    safety = read_yaml(PACKAGE / "control.yaml")["spatial"]["vision_safety"]

    import rclpy
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    from rclpy.clock import Clock, ClockType
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer, TransformException

    signals = SimpleNamespace(stop=False, arm=False, release=False)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: setattr(signals, "stop", True))
    if settings.enable_motion:
        signal.signal(signal.SIGUSR1, lambda *_: setattr(signals, "arm", True))
        signal.signal(signal.SIGUSR2, lambda *_: setattr(signals, "release", True))

    class RobotNode(Node):
        def __init__(self, log):
            super().__init__(CONTROLLER, namespace=namespace, use_global_arguments=False)
            self.log = log
            self.controller = FollowController(settings, safety, origin_key,
                                               coverage_rule="path" if args.control_path == "E" else "angular",
                                               path_motion=args.control_path == "E")
            # Logged comparison only (B, C, E controllers and simulated authorities); never published.
            self.shadow = (Shadow(settings, safety, origin_key, rotation_radius_m=args.shadow_rotation_radius_m)
                           if args.shadow else None)
            self.shadow_record = None
            self.buffer = Buffer()
            self.odom = None
            self.odom_tick_ns = None
            self.authority = FollowAuthority(POLICIES[args.authority_policy])
            self.armed = False
            self.disarmed_reason = "control_released"
            self.last_scan_stamp = 0
            self.scan_cost = None
            self.next_publish = 0.
            self.last_result = Decision("control_released")
            self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
            self.create_subscription(TFMessage, profile["tf_topic"], self.dynamic_tf, 50)
            self.create_subscription(TFMessage, profile["tf_static_topic"], self.static_tf,
                                     QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.create_subscription(LaserScan, profile["scan_topic"], self.scan, qos_profile_sensor_data)
            self.create_subscription(Odometry, profile["odom_topic"], self.odometry, qos_profile_sensor_data)
            self.output = self.create_publisher(TwistStamped, motor_topic, 1) if settings.enable_motion else None
            self.http_sample = None
            self.operator = OperatorControl()
            self.poller = InputPoller(args.port, args.session)
            self.create_timer(0.005, self.update, clock=self.steady_clock)

        def dynamic_tf(self, message):
            for transform in message.transforms:
                self.buffer.set_transform(transform, "robot_tf")

        def static_tf(self, message):
            for transform in message.transforms:
                self.buffer.set_transform_static(transform, "robot_tf_static")

        def scan(self, message):
            wall, tick = time_ns(), monotonic_ns()
            stamp = stamp_ns(message.header.stamp)
            if stamp <= self.last_scan_stamp:
                return
            data, fault = None, "local_scan_invalid"
            if message.header.frame_id == profile["scan_frame"]:
                fault = "local_tf_unavailable"
                try:
                    transform = self.buffer.lookup_transform(profile["base_frame"], message.header.frame_id,
                                                             Time(nanoseconds=stamp))
                    data = Scan(stamp, message.header.frame_id, message.angle_min, message.angle_increment,
                                message.range_min, message.range_max, message.scan_time, message.time_increment,
                                tuple(message.ranges), wall, tick / 1e9, base_from_scan=matrix(transform.transform))
                except (ValueError, TransformException):
                    pass
            started = perf_counter_ns()
            self.controller.receive_scan(data, tick, fault)
            deployed = perf_counter_ns()
            if self.shadow is not None:
                self.shadow.receive_scan(data, tick, fault)
            # Measurement only: time spent in this callback, which blocks the 5 ms update timer.
            self.scan_cost = dict(stamp_ns=stamp, deployed_ms=round((deployed - started) / 1e6, 3),
                                  shadow_ms=(round((perf_counter_ns() - deployed) / 1e6, 3)
                                             if self.shadow is not None else None))
            if self.controller.scan is not None:
                self.last_scan_stamp = stamp
            self.update()

        def odometry(self, message):
            wall, tick = time_ns(), monotonic_ns()
            pose, twist = message.pose.pose, message.twist.twist
            stamp = stamp_ns(message.header.stamp)
            self.odom = dict(stamp_ns=stamp, frame_id=message.header.frame_id,
                             child_frame_id=message.child_frame_id, x=finite(pose.position.x),
                             y=finite(pose.position.y), qz=finite(pose.orientation.z),
                             qw=finite(pose.orientation.w), linear_x=finite(twist.linear.x),
                             angular_z=finite(twist.angular.z))
            self.odom_tick_ns = (tick - (wall - stamp)
                                 if fresh(stamp, wall) and self.odom["frame_id"] == profile["odom_frame"]
                                 and all(value is not None for value in self.odom.values())
                                 else None)

        def update(self, force=False):
            update_started = perf_counter_ns()
            sample = self.poller.take()
            operator_reason = None
            if sample is not None:
                self.controller.receive(vision_observation(sample[0]) if args.control_path == "E" else sample[0],
                                        *sample[1:3])
                if self.shadow is not None:
                    self.shadow.receive(*sample[:3])
                self.http_sample = sample[3]
            tick, wall = monotonic_ns(), time_ns()
            proposed = self.controller.decide(tick, wall)
            odom_valid = (self.odom is not None and fresh(self.odom["stamp_ns"], wall)
                          and fresh(self.odom_tick_ns, tick))
            if not odom_valid and proposed.reason not in STOP_LATCH:
                proposed = Decision("odometry_stale_or_invalid")
            if self.shadow is not None:
                self.shadow_record = self.shadow.step(proposed, self.controller, tick, wall, odom_valid, STOP_LATCH)
            path_ok = self.output is not None and exclusive_path(self, namespace, motor_topic)
            pausing = self.authority.armed and self.authority.policy.transient_pause
            if sample is not None and sample[0] is None and pausing:
                # A failed poll carries no operator request: neither a start nor a stop. The transient pause holds
                # speed 0 for at most its window, and the next valid poll's request (a stop included) is applied in
                # this order before the authority step, so a stop issued during the gap is never followed by motion.
                action = operator_reason = None
            elif sample is not None:
                request = (sample[0] or {}).get("operator_control")
                action, operator_reason = self.operator.consume(
                    request, tick-sample[1], settings.track_id, settings.lock_generation)
                if action == "stop":
                    signals.release = True
                elif action == "start" and settings.enable_motion:
                    signals.arm = True
            authority = self.authority
            data = self.controller.observation
            target = (data.get("track_id"), data.get("lock_generation"))
            if signals.release or signals.stop:
                signals.release = signals.arm = False
                authority.release("shutdown" if signals.stop else (operator_reason or "control_released"))
                force = True
            elif signals.arm:
                signals.arm = False
                if not authority.arm(proposed, ready=path_ok and not self.log.failed.is_set(),
                                     now_s=tick / 1e9, target=target):
                    self.get_logger().warn(f"Arm rejected: {authority.disarmed_reason}")
                force = True
            command = authority.step(proposed, now_s=tick / 1e9, target=target, front_m=self.controller.front,
                                     observation=self.controller.camera_ns,
                                     fault=("log_unavailable" if self.log.failed.is_set()
                                            else "motor_path_not_exclusive" if not path_ok else None))
            self.armed, self.disarmed_reason = authority.armed, authority.disarmed_reason
            self.poller.report(dict(instance=self.operator.instance, sequence=self.operator.sequence,
                                    operator_sequence=self.operator.sequence,
                armed=self.armed,
                                    ready=bool(path_ok and proposed.reason is None and not self.log.failed.is_set()
                                               and not signals.stop),
                                    reason=proposed.reason or (None if self.armed else self.disarmed_reason),
                                    target_id=settings.track_id, lock_generation=settings.lock_generation))
            actual = (command if self.armed else
                      Decision(self.disarmed_reason if self.output is not None else "motion_disabled"))
            now = monotonic()
            stopping = not (actual.linear_x or actual.angular_z) and (
                self.last_result.linear_x or self.last_result.angular_z)
            if not (force or stopping or now >= self.next_publish):
                return
            if now >= self.next_publish:
                self.next_publish = now + PERIOD_S
            self.last_result = actual
            state = self.controller
            published = self.output is not None and (path_ok or not (actual.linear_x or actual.angular_z))
            if published:
                message = TwistStamped()
                # Stamp nonzero commands with the oldest time bound used for
                # this decision so the motor cannot outlive its input lease.
                age = max(tick - state.scan_tick_ns, tick - state.camera_tick_ns, tick - state.command_ns,
                          wall - state.scan.stamp_ns, wall - state.camera_ns, tick - self.odom_tick_ns,
                          wall - self.odom["stamp_ns"]) if (actual.linear_x or actual.angular_z) else 0
                message.header.stamp = Time(nanoseconds=wall-age).to_msg()
                message.header.frame_id = profile["base_frame"]
                message.twist.linear.x = actual.linear_x
                message.twist.angular.z = actual.angular_z
                self.output.publish(message)
            data = state.observation
            capture_latency_ms = ((wall - state.camera_ns) / 1e6
                                  if state.camera_ns is not None and wall >= state.camera_ns else None)
            self.log.add(dict(
                timestamp_ns=wall, session_id=args.session, target_id=data.get("track_id"),
                lock_generation=data.get("lock_generation"), bearing_deg=finite(data.get("target_bearing_deg")),
                detection_confidence=finite(data.get("detection_confidence")), target_bbox=data.get("target_bbox"),
                target_state=data.get("target_state"), tracker_event=data.get("tracker_event"),
                reid_executed=data.get("reid_executed"),
                recovery_verified_by_reid=data.get("recovery_verified_by_reid"),
                capture_to_decision_ms=capture_latency_ms,
                http=self.http_sample,
                http_sample_age_ms=((tick-self.http_sample["request_finished_monotonic_ns"])/1e6
                                    if self.http_sample is not None else None),
                local_scan_stamp_ns=state.scan.stamp_ns if state.scan is not None else None,
                local_lidar_coverage_valid=state.coverage,
                local_lidar_clearance_m=dict(front=state.front, left=state.left, right=state.right,
                                             rotation=state.rotation_clearance),
                camera_valid=state.camera_valid(tick, wall), local_lidar_reason=(lidar_fault := state.lidar_fault(tick, wall)),
                local_lidar_valid=lidar_fault is None, upstream_lidar_valid=data.get("lidar_valid"),
                upstream_lidar_gates_intent=data.get("lidar_gates_intent"), intent=data.get("following_intent"),
                candidate=asdict(proposed), actual_command=asdict(actual) if published else None,
                stop_reason=proposed.reason or actual.reason, odometry=self.odom, odometry_valid=odom_valid,
                operator_sequence=self.operator.sequence,
                armed=self.armed,
                follow_state=self.authority.state, authority_policy=self.authority.policy.name,
                control_path=args.control_path,
                held_by=self.authority.held_by,
                rotating=state.rotating,
                shadow=self.shadow_record,
                scan_processing=self.scan_cost,
                update_ms=round((perf_counter_ns() - update_started) / 1e6, 3),
            ))

        def close(self):
            self.poller.close()
            if self.output is not None and self.context.ok():
                self.authority.release("shutdown")
                self.armed, self.disarmed_reason = False, "shutdown"
                self.update(force=True)

    rclpy.init(domain_id=profile["ros_domain_id"], args=[], signal_handler_options=SignalHandlerOptions.NO)
    try:
        with args.log.open("x", encoding="utf-8") as output:
            log = CommandLog(output)
            try:
                node = RobotNode(log)
                try:
                    while rclpy.ok() and not signals.stop:
                        rclpy.spin_once(node, timeout_sec=0.1)
                except (KeyboardInterrupt, ExternalShutdownException):
                    pass
                finally:
                    node.close()
                    node.destroy_node()
            finally:
                log.stop.set()
                log.thread.join()
    finally:
        rclpy.try_shutdown()


def finite(value):
    return value if type(value) in (float, int) and isfinite(value) else None


if __name__ == "__main__":
    main()
