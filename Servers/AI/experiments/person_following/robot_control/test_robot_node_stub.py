"""robot_node end to end with ROS replaced by in-process stubs and the follow input by a loopback fake.

No ROS, no robot, no motor: the "publisher" only records messages. Each policy runs in a child process
(the stubs never leak into other tests). The robot's own command log is the evidence:
  start -> FOLLOW with 0.05 m/s; bearing pause -> speed 0; pause over -> legacy stays released, pause_hold
  resumes; follow input lost -> released in both; input back -> no motion without a new start.
  E path + transient_pause (the AI LiDAR says STOP, the LiDAR-free intent FORWARD): moves; a 0.4 s link gap ->
  PAUSE at speed 0, resumes on new observations; a 1.5 s gap -> released at 1 s; input back -> no motion.
  An operator stop issued during a gap is applied on the first valid poll: released, never resumed.
The robot profile is a synthetic loopback one written by the test (no device file, no real address).

Run from a prepared runtime: python -B -m unittest discover -s experiments/person_following/robot_control \
-p test_robot_node_stub.py
"""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from threading import Thread
import time
import types
import unittest

PHASES = (("sync", 0.5), ("start", 0.7), ("hold", 0.6), ("forward", 0.7), ("link_down", 0.5), ("after", 0.6))
TRANSIENT_PHASES = (("sync", 0.5), ("start", 0.7), ("hold", 0.3), ("forward", 0.5), ("link_down", 0.4),
                    ("after", 0.8), ("long_down", 1.5), ("late", 0.6))
STOP_GAP_PHASES = (("sync", 0.5), ("start", 0.7), ("link_down", 0.4), ("after", 0.8))
PHASE_SETS = {"e_transient": TRANSIENT_PHASES, "e_stop_gap": STOP_GAP_PHASES}
DOWN = ("link_down", "long_down")
PROFILE = """sources:
  - id: stub-fusion
    robot_id: stubbot
    robot_host: 127.0.0.1
    camera_port: 9
    camera_path: /stream
    ros_domain_id: 0
    ros_namespace: /stubbot
    scan_topic: /stubbot/scan
    tf_topic: /stubbot/tf
    tf_static_topic: /stubbot/tf_static
    odom_topic: /stubbot/odom
    scan_frame: rplidar_link
    camera_frame: front_camera_link
    base_frame: base_link
    odom_frame: odom
    scan_buffer_size: 8
    max_sync_difference_ms: 100
    max_camera_age_ms: 300
    max_scan_age_ms: 300
    sync_wait_ms: 0
    calibration_yaml: unused.yaml
"""


def phase(elapsed, phases=None):
    end = 0.
    for name, length in phases or PHASES:
        end += length
        if elapsed < end:
            return name
    return None


def install_stubs(clock):
    """Minimal rclpy / message / tf2 stand-ins for the calls robot_node makes."""
    class NS(types.SimpleNamespace):
        pass

    def message(**fields):
        return lambda: NS(**{k: v() if callable(v) else v for k, v in fields.items()})

    stamp = lambda: NS(sec=0, nanosec=0)
    header = lambda: NS(stamp=stamp(), frame_id="")
    vec = lambda: NS(x=0., y=0., z=0.)

    class Time:
        def __init__(self, nanoseconds=0, **_):
            self.nanoseconds = nanoseconds

        def to_msg(self):
            return NS(sec=self.nanoseconds // 10**9, nanosec=self.nanoseconds % 10**9)

    class Node:
        def __init__(self, name, namespace="", **_):
            self.name, self.namespace, self.subscriptions_by_topic, self.timers = name, namespace, {}, []
            self.context = NS(ok=lambda: clock.running)
            clock.node = self

        def create_subscription(self, kind, topic, callback, qos):
            self.subscriptions_by_topic[topic] = callback

        def create_publisher(self, kind, topic, depth):
            clock.publishers += 1
            clock.published = []
            return NS(publish=lambda m: clock.published.append((time.monotonic(), m.twist.linear.x, m.twist.angular.z)))

        def create_timer(self, period, callback, clock=None):
            self.timers.append(callback)

        def get_logger(self):
            return NS(warn=lambda *_: None, info=lambda *_: None)

        def destroy_node(self):
            pass

    class TransformException(Exception):
        pass

    class Buffer:
        def set_transform(self, *_):
            pass

        set_transform_static = set_transform

        def lookup_transform(self, target, source, when):
            # mate1 rplidar_link: yaw 180 degrees, 17 mm behind and 97 mm above base_link
            return NS(transform=NS(translation=NS(x=-0.017, y=0., z=0.097), rotation=NS(x=0., y=0., z=1., w=0.)))

    def spin_once(node, timeout_sec=0.1):
        clock.drive(node)

    modules = {
        "rclpy": NS(init=lambda **_: None, ok=lambda: clock.running, spin_once=spin_once, try_shutdown=lambda: None),
        "rclpy.node": NS(Node=Node),
        "rclpy.clock": NS(Clock=lambda **_: None, ClockType=NS(STEADY_TIME=1)),
        "rclpy.executors": NS(ExternalShutdownException=type("ExternalShutdownException", (Exception,), {})),
        "rclpy.qos": NS(DurabilityPolicy=NS(TRANSIENT_LOCAL=1), QoSProfile=lambda **_: None, qos_profile_sensor_data=None),
        "rclpy.signals": NS(SignalHandlerOptions=NS(NO=0)),
        "rclpy.time": NS(Time=Time),
        "geometry_msgs": NS(), "nav_msgs": NS(), "sensor_msgs": NS(), "tf2_msgs": NS(),
        "geometry_msgs.msg": NS(TwistStamped=message(header=header, twist=lambda: NS(linear=vec(), angular=vec()))),
        "nav_msgs.msg": NS(Odometry=None), "sensor_msgs.msg": NS(LaserScan=None), "tf2_msgs.msg": NS(TFMessage=None),
        "tf2_ros": NS(Buffer=Buffer, TransformException=TransformException),
    }
    sys.modules.update(modules)
    return NS


def child(policy, log_path, key_path):
    profile_path = Path(log_path).with_name("profile.yaml")
    profile_path.write_text(PROFILE)
    from person_following.robot_control import robot_node
    from person_following.robot_control.camera_origin import capture_signature

    key = Path(key_path).read_bytes()
    clock = types.SimpleNamespace(running=True, node=None, published=[], started=time.monotonic(), next_scan=0.,
                                  status={}, publishers=0)
    shadow = policy in ("shadow", "e_transient", "e_stop_gap")        # AI LiDAR STOP, LiDAR-free intent FORWARD
    phases = PHASE_SETS.get(policy, PHASES)
    NS = install_stubs(clock)
    profile = robot_node.load_profile(profile_path)
    robot_node.exclusive_path = lambda *_: True
    robot_node.gethostname = lambda: profile["robot_id"]

    class Api(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *_):
            pass

        def do_GET(self):
            name = phase(time.monotonic() - clock.started, phases)
            status = json.loads(self.headers.get("X-Follow-Status") or "{}")
            clock.status = status or clock.status
            if name in DOWN:
                body = b"{}"
                self.send_response(503)
            else:
                now = time.time_ns()
                bearing, intent = (7., "HOLD") if name == "hold" else (0., "FORWARD")
                # Shadow run: the AI LiDAR gate says STOP while the LiDAR-free intent would go forward.
                vision, intent, reason = intent, ("STOP" if shadow and intent == "FORWARD" else intent), (
                    "stale_lidar" if shadow and intent == "FORWARD" else None)
                operator = dict(sequence=0, action="stop") if name == "sync" else dict(
                    sequence=2, action="stop") if policy == "e_stop_gap" and name == "after" else dict(
                    sequence=1, action="start", age_ms=1., instance=clock.status.get("instance"),
                    target_id=14, lock_generation=0)
                body = json.dumps(dict(
                    robot_id=profile["robot_id"], source_id=profile["id"], source_mode="mjpeg_lidar",
                    target_locked=True, track_id=14, lock_generation=0, playing=True, camera_valid=True,
                    camera_capture_ns=str(now - 20_000_000), camera_clock_domain="unix_realtime_ns",
                    camera_capture_signature=capture_signature(key, profile["robot_id"], now - 20_000_000),
                    camera_observation_age_ms=20., camera_receive_age_ms=20., target_state="TRACKING",
                    target_visible=True, bearing_valid=True, target_bearing_deg=bearing, following_intent=intent,
                    decision_reason=reason, vision_following_intent=vision, vision_decision_reason=None,
                    lidar_valid=not shadow, operator_control=operator)).encode()
                self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    server = ThreadingHTTPServer(("127.0.0.1", 0), Api)
    server.daemon_threads = True
    server.handle_error = lambda *_: None      # a reset at shutdown is expected
    Thread(target=server.serve_forever, daemon=True).start()

    def drive(node):
        now = time.monotonic()
        if phase(now - clock.started, phases) is None:
            clock.running = False
            return
        wall = time.time_ns()
        stamp = NS(sec=wall // 10**9, nanosec=wall % 10**9)
        node.subscriptions_by_topic[profile["odom_topic"]](NS(
            header=NS(stamp=stamp, frame_id=profile["odom_frame"]), child_frame_id="base_footprint",
            pose=NS(pose=NS(position=NS(x=0., y=0.), orientation=NS(z=0., w=1.))),
            twist=NS(twist=NS(linear=NS(x=0.), angular=NS(z=0.)))))
        if now >= clock.next_scan:
            clock.next_scan = now + 0.1
            scan_wall = wall - 50_000_000
            node.subscriptions_by_topic[profile["scan_topic"]](NS(
                header=NS(stamp=NS(sec=scan_wall // 10**9, nanosec=scan_wall % 10**9), frame_id=profile["scan_frame"]),
                angle_min=-3.14159265, angle_increment=2 * 3.14159265 / 720, range_min=0.05, range_max=40.,
                scan_time=0.1, time_increment=0., ranges=[3.] * 720))
        for timer in node.timers:
            timer()
        time.sleep(0.01)

    clock.drive = drive
    Path(log_path + ".t0").write_text(str(time.time_ns() - round((time.monotonic() - clock.started) * 1e9)))
    sys.argv = ["robot_node", "--profile", str(profile_path), "--port", str(server.server_address[1]),
                "--session", "stubsession", "--track-id", "14", "--lock-generation", "0", "--log", log_path,
                "--camera-key-file", key_path] + (
        ["--shadow"] if policy == "shadow" else
        ["--enable-motion", "--authority-policy", "transient_pause", "--control-path", "E"] if policy in PHASE_SETS
        else ["--enable-motion", "--authority-policy", policy])
    robot_node.main()
    server.shutdown()
    Path(log_path + ".publishers").write_text(str(clock.publishers))


class RobotNodeStubTests(unittest.TestCase):
    def run_policy(self, policy):
        with tempfile.TemporaryDirectory() as tmp:
            log, key = Path(tmp) / "robot.jsonl", Path(tmp) / "camera.key"
            key.write_bytes(os.urandom(32))
            subprocess.run([sys.executable, "-B", __file__, "--child", policy, str(log), str(key)], check=True,
                           timeout=30, cwd=Path(__file__).resolve().parents[3],
                           env=dict(os.environ, PYTHONPATH=os.pathsep.join(
                               [str(Path(__file__).resolve().parents[3])] + sys.path)))
            rows = [json.loads(line) for line in log.read_text().splitlines()]
            t0 = int(Path(str(log) + ".t0").read_text())
            self.publishers = int(Path(str(log) + ".publishers").read_text())
            phases = PHASE_SETS.get(policy, PHASES)
            self.rows = [dict(r, _phase=phase((r["timestamp_ns"] - t0) / 1e9, phases)) for r in rows]
        by_phase = {}
        for row in rows:
            name = phase((row["timestamp_ns"] - t0) / 1e9, phases)
            by_phase.setdefault(name, []).append(row)
        moving = lambda r: bool(r["actual_command"] and (r["actual_command"]["linear_x"]
                                                         or r["actual_command"]["angular_z"]))
        return {name: dict(moving=sum(map(moving, rs)), records=len(rs),
                           armed_end=rs[-1]["armed"], states={r["follow_state"] for r in rs[len(rs) // 2:]},
                           reasons={r["stop_reason"] for r in rs})
                for name, rs in by_phase.items()}

    def check_common(self, result):
        self.assertEqual(result["sync"]["moving"], 0)
        self.assertGreater(result["start"]["moving"], 0)
        self.assertEqual(result["hold"]["states"] & {"FOLLOW"}, set())
        self.assertFalse(result["link_down"]["armed_end"])
        self.assertEqual(result["after"]["moving"], 0)
        self.assertFalse(result["after"]["armed_end"])

    def test_legacy_releases_on_the_bearing_pause(self):
        result = self.run_policy("legacy")
        self.check_common(result)
        self.assertFalse(result["hold"]["armed_end"])
        self.assertEqual(result["forward"]["moving"], 0)

    def test_pause_hold_keeps_authority_through_the_pause_only(self):
        result = self.run_policy("pause_hold")
        self.check_common(result)
        self.assertTrue(result["hold"]["armed_end"])
        self.assertEqual(result["hold"]["states"], {"HOLD"})
        self.assertGreater(result["forward"]["moving"], 0)


    def test_e_path_with_transient_pause(self):
        result = self.run_policy("e_transient")
        rows = self.rows
        self.assertTrue(all(r["control_path"] == "E" and r["authority_policy"] == "transient_pause" for r in rows))
        self.assertEqual(result["sync"]["moving"], 0)
        self.assertGreater(result["start"]["moving"], 0)          # the AI LiDAR STOP does not gate E
        self.assertEqual(result["hold"]["states"] & {"FOLLOW"}, set())
        self.assertGreater(result["forward"]["moving"], 0)
        def gap(name):      # from the first tick decided on a failed poll (the phase edge can still use the last one)
            part = [r for r in rows if r["_phase"] == name]
            gap_reasons = ("communication_unavailable", "command_timeout")     # a failed or a late poll
            first = next((i for i, r in enumerate(part) if r["stop_reason"] in gap_reasons), None)
            self.assertIsNotNone(first, [(r["follow_state"], r["stop_reason"]) for r in part])
            return part[first:]
        down = gap("link_down")
        self.assertEqual(sum(bool(r["actual_command"] and r["actual_command"]["linear_x"]) for r in down), 0)
        self.assertTrue(result["link_down"]["armed_end"])
        self.assertEqual(result["link_down"]["states"], {"PAUSE"})
        self.assertGreater(result["after"]["moving"], 0)          # resumed without a new start
        long = gap("long_down")
        self.assertFalse(result["long_down"]["armed_end"])
        released = next(r for r in long if not r["armed"])
        self.assertLess((released["timestamp_ns"] - long[0]["timestamp_ns"]) / 1e9, 1.25)
        self.assertEqual(sum(bool(r["actual_command"] and r["actual_command"]["linear_x"]) for r in long), 0)
        self.assertEqual(result["late"]["moving"], 0)             # no resume after the release
        self.assertFalse(result["late"]["armed_end"])

    def test_operator_stop_during_a_gap_is_never_followed_by_motion(self):
        result = self.run_policy("e_stop_gap")
        self.assertGreater(result["start"]["moving"], 0)
        self.assertEqual(result["link_down"]["states"] - {"FOLLOW"}, {"PAUSE"})
        self.assertTrue(result["link_down"]["armed_end"])
        after = [r for r in self.rows if r["_phase"] == "after"]
        self.assertEqual(sum(bool(r["actual_command"] and r["actual_command"]["linear_x"]) for r in after), 0)
        self.assertFalse(result["after"]["armed_end"])
        self.assertEqual(after[-1]["stop_reason"], "control_released")

    def test_e_path_is_not_combined_with_shadow(self):
        from person_following.robot_control import robot_node
        with tempfile.TemporaryDirectory() as tmp:
            profile = Path(tmp) / "profile.yaml"
            profile.write_text(PROFILE)
            argv = sys.argv
            sys.argv = ["robot_node", "--profile", str(profile), "--session", "s", "--track-id", "1",
                        "--lock-generation", "0", "--log", str(Path(tmp) / "x.jsonl"), "--shadow", "--control-path", "E"]
            try:
                with self.assertRaises(SystemExit):
                    robot_node.arguments(dry_run_only=True)
            finally:
                sys.argv = argv

    def test_dry_run_shadow_logs_every_variant_and_never_creates_a_publisher(self):
        result = self.run_policy("shadow")
        self.assertEqual(self.publishers, 0)
        rows = self.rows
        self.assertTrue(all(r["actual_command"] is None and not r["armed"] for r in rows))
        late = [r for r in rows if r["_phase"] == "forward" and r["shadow"]][len(rows) // 40:]
        self.assertTrue(late)
        for r in late:
            c = {k: v[0] for k, v in r["shadow"]["candidates"].items()}
            self.assertEqual((c["A"], c["B"], c["C"], c["E"]), ("stale_lidar", None, "stale_lidar", None))
        hold = [r for r in rows if r["_phase"] == "hold" and r["shadow"]][-1]["shadow"]["authority"]
        self.assertEqual({k: a["state"] for k, a in hold.items()},
                         {"A": "DISARMED", "D": "DISARMED", "E": "HOLD", "F": "HOLD"})
        down = [r for r in rows if r["_phase"] == "link_down" and r["shadow"]][-1]["shadow"]
        self.assertTrue(all(v[0] == "communication_unavailable" for v in down["candidates"].values()))
        # A 0.5 s link gap releases A, D and E; F keeps authority at speed 0 (PAUSE, within its 1 s window).
        self.assertEqual({k: (a["armed"], a["state"]) for k, a in down["authority"].items()},
                         {"A": (False, "FAULT"), "D": (False, "FAULT"), "E": (False, "FAULT"), "F": (True, "PAUSE")})
        self.assertTrue(all(not a["moving"] for a in down["authority"].values()))


if __name__ == "__main__":
    if len(sys.argv) == 5 and sys.argv[1] == "--child":
        child(*sys.argv[2:])
    else:
        unittest.main()
