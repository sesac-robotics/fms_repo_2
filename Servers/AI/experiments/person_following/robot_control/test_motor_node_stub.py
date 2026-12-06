"""motor_node end to end with ROS, the vendor package and the serial bus replaced by in-process stand-ins.

The vendor stand-in keeps the structure the adapter wraps (pinky_bringup.bringup: module-level DynamixelDriver and
Pinky, a 30 Hz feedback timer, a settle wait after initialize_motors, terminate()). The bus is the fake XL330 of
test_dxl_safety on the real clock: Bus Watchdog trips after 100 ms without an instruction packet while torque is on,
and a powered-up Goal Velocity of 445 is left by a reboot. Each scenario runs in a child process (the stubs never
leak) and writes a JSON timeline of the fake motors. No ROS, no serial port, no motor.

  normal       a command before arming is refused; torque only after Goal 0 and the watchdog are read back; motion;
               commands stop -> zero at the 300 ms lease without a fault; shutdown releases torque and the watchdog
  sigterm      SIGTERM during motion -> zero, torque off, watchdog 0
  hang         the adapter freezes during motion (SIGSTOP/SIGKILL stand-in): the motors stop by themselves within
               100 ms; when it resumes it sees the trip, latches a fault, torque off, later commands refused
  serial       the bus fails during motion: the motors stop by themselves; the adapter latches a fault; after the
               bus comes back torque is turned off and commands stay refused
  torque_off   --no-motion --torque-off: prepared, never armed; torque stays off, commands refused, feedback runs
  stale_goal   a nonzero goal stays on the motors without a command lease while status reads continue (the Bus
               Watchdog cannot see this): motion_without_command fault, torque off
"""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import types
import unittest

ROOT = Path(__file__).resolve().parents[3]


def install(scenario, out):
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from test_dxl_safety import FakeMotor, FakePacket
    from test_robot_node_stub import PROFILE
    from person_following.robot_control import actuation, motor_node, motor_session

    class RealClockPacket(FakePacket):
        def tick(self):
            self.now = time.monotonic()
            super().tick()

    packet = RealClockPacket({i: FakeMotor({128: 0}) for i in (1, 2)})     # 128: present velocity (feedback)
    state = types.SimpleNamespace(running=True, node=None, start=None, samples=[], events=[], frozen=False,
                                  sent=0, refused_before_arm=None)

    class NS(types.SimpleNamespace):
        pass

    vec = lambda: NS(x=0., y=0., z=0.)

    def twist_stamped():
        return NS(header=NS(stamp=NS(sec=0, nanosec=0), frame_id=""), twist=NS(linear=vec(), angular=vec()))

    class Node:
        def __init__(self, name, namespace="", **_):
            self.timers, self.subs, self.errors = [], {}, []

        def create_subscription(self, kind, topic, callback, qos):
            self.subs[topic] = callback
            return topic

        def destroy_subscription(self, sub):
            self.subs.pop(sub, None)

        def create_timer(self, period, callback, clock=None):
            self.timers.append([period, callback, time.monotonic() + period])

        def get_logger(self):
            return NS(error=lambda m, **_: self.errors.append(m), warn=lambda *a, **k: None, info=lambda *a, **k: None)

        def get_name(self):
            return actuation.MOTOR

        def get_namespace(self):
            return "/stubbot"

        def destroy_node(self):
            pass

    class Probe:
        def get_node_names_and_namespaces(self):
            return []

        def destroy_node(self):
            pass

    vendor_source = '''
import math, time
SERIAL_PORT_NAME = "/dev/fake"

class DynamixelDriver:
    def __init__(self, port, baudrate, dxl_ids):
        self.DXL_IDS = dxl_ids
        self.portHandler = PORT
        self.packetHandler = PACKET
    def begin(self):
        return True
    def initialize_motors(self, profile_accel=200):      # the stock order: torque on, Goal 0 a second later
        for i in self.DXL_IDS:
            self.packetHandler.reboot(self.portHandler, i)
            self.packetHandler.write1ByteTxRx(self.portHandler, i, 64, 1)
        return True
    def set_double_rpm(self, rpm_l, rpm_r):               # sync write: no status packet
        for i, rpm in zip(self.DXL_IDS, (rpm_l, rpm_r)):
            self.packetHandler.write4ByteTxRx(self.portHandler, i, 104, int(rpm / 0.229) % 2 ** 32)
        return not FAIL[0]
    def get_feedback(self):
        values = []
        for i in self.DXL_IDS:
            v, result, _ = self.packetHandler.read4ByteTxRx(self.portHandler, i, 128)
            if result != 0:
                return None, None, None, None
            values.append(self.packetHandler.motors[i].velocity * 0.229)
        return values[0], values[1], 0, 0
    def terminate(self):
        self.set_double_rpm(0, 0)
        for i in self.DXL_IDS:
            self.packetHandler.write1ByteTxRx(self.portHandler, i, 64, 0)
        self.portHandler.closePort()

class Pinky(NODE):
    def __init__(self):
        super().__init__("pinky_bringup")
        self.is_initialized = False
        self.wheel_radius = 0.028
        self.driver = DynamixelDriver(SERIAL_PORT_NAME, 1000000, [1, 2])
        if not self.driver.begin():
            return
        if not self.driver.initialize_motors():
            self.driver.terminate()
            return
        time.sleep(0.3)                                    # the stock settle wait (1 s), shortened
        if not self.driver.set_double_rpm(0, 0):
            self.driver.terminate()
            return
        self.driver.get_feedback()
        self.twist_sub = self.create_subscription(None, "cmd_vel", self.twist_callback, 10)
        self.create_timer(1.0 / 30.0, self.update_and_publish)
        self.is_initialized = True
    def twist_callback(self, msg):
        rpm = msg.linear.x / self.wheel_radius * 60.0 / (2 * math.pi)
        self.driver.set_double_rpm(rpm, -rpm)
    def update_and_publish(self):
        self.driver.get_feedback()
'''
    port = NS(is_open=True, closePort=lambda: setattr(port, "is_open", False))
    fail = [False]
    vendor = types.ModuleType("pinky_bringup.bringup")
    vendor.__dict__.update(PORT=port, PACKET=packet, NODE=Node, FAIL=fail)
    exec(vendor_source, vendor.__dict__)

    def command(x):
        node = state.node
        msg = twist_stamped()
        now = time.time_ns()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(now, 10 ** 9)
        msg.header.frame_id = "base_link"
        msg.twist.linear.x = x
        node.subs["/stubbot/person_following/motor_cmd"](msg)
        state.sent += 1

    def sample(t):
        motors = packet.motors.values()
        state.samples.append(dict(t=round(t, 3), velocity=[m.velocity for m in motors],
                                  torque=[m.table[64] for m in motors], watchdog=[m.table[98] for m in motors],
                                  goal=[m.table[104] for m in motors], armed=state.node.motor_armed,
                                  fault=state.node.fault_reason))

    def drive(node):
        if node is not state.node:
            time.sleep(0.01)
            return
        now = time.monotonic()
        if state.start is None:
            state.start = now
            command(0.05)                                # before the first tick: must be refused
            state.refused_before_arm = all(m.velocity == 0 for m in packet.motors.values())
        t = now - state.start
        scenario_step(t)
        if state.frozen:
            time.sleep(0.005)
            packet.tick()                                  # time passes on the motors, no packet is sent
            sample(t)
            return
        for timer in node.timers:
            if now >= timer[2]:
                timer[2] = now + timer[0]
                timer[1]()
        packet.tick()
        sample(t)
        time.sleep(0.002)

    def moving(t, a, b):
        return a <= t < b

    def scenario_step(t):
        if scenario == "normal":
            if moving(t, 0.2, 0.8) and int(t * 20) != int((t - 0.006) * 20):
                command(0.05)
            if t > 1.4:
                state.running = False
        elif scenario == "sigterm":
            if moving(t, 0.2, 0.8):
                command(0.05)
            if t >= 0.6 and "term" not in state.events:
                state.events.append("term")
                os.kill(os.getpid(), signal.SIGTERM)
            if t > 1.5:
                state.running = False
        elif scenario == "hang":
            if moving(t, 0.2, 0.6) or moving(t, 1.0, 1.4):
                command(0.05)
            state.frozen = moving(t, 0.6, 0.8)          # shorter than the 300 ms feedback expiry
            if t > 1.6:
                state.running = False
        elif scenario == "serial":
            if moving(t, 0.2, 1.4):
                try:
                    command(0.05)
                except Exception:
                    pass
            down = moving(t, 0.6, 0.9)
            fail[0] = down
            for i in (1, 2):
                (packet.fail.add if down else packet.fail.discard)((i, "any"))
            if t > 1.6:
                state.running = False
        elif scenario == "torque_off":
            if moving(t, 0.2, 0.8):
                command(0.05)
            if t > 1.2:
                state.running = False
        elif scenario == "stale_goal":
            if moving(t, 0.2, 0.5):
                command(0.05)
            if t >= 0.9 and "stale" not in state.events:
                state.events.append("stale")
                for i, v in ((1, 218), (2, -218)):         # a goal nobody leased (e.g. a lost zero write)
                    packet.motors[i].table[104] = v
            if t > 1.8:
                state.running = False

    def spin_once(node, timeout_sec=0.1):
        drive(node)

    def create_node(name, namespace="", **_):
        return Probe()

    modules = {
        "rclpy": NS(init=lambda **_: None, ok=lambda: state.running, spin_once=spin_once, create_node=create_node,
                    try_shutdown=lambda: None),
        "rclpy.clock": NS(Clock=lambda **_: None, ClockType=NS(STEADY_TIME=1)),
        "rclpy.executors": NS(ExternalShutdownException=type("ExternalShutdownException", (Exception,), {})),
        "rclpy.qos": NS(QoSProfile=lambda **_: None),
        "rclpy.signals": NS(SignalHandlerOptions=NS(NO=0)),
        "geometry_msgs": NS(), "geometry_msgs.msg": NS(TwistStamped=twist_stamped),
        "pinky_bringup": NS(bringup=vendor), "pinky_bringup.bringup": vendor,
    }
    sys.modules.update(modules)

    class Guard:
        def __init__(self, *_):
            pass

        def __enter__(self):
            return self

        def __exit__(self, *_):
            return False

        def claim(self):
            pass

    motor_session.SerialGuard = Guard
    motor_node.exclusive_path = lambda *_: True
    motor_node.stock_motor_present = lambda *_: False
    motor_node.gethostname = lambda: "stubbot"
    profile = Path(out).with_name("profile.yaml")
    profile.write_text(PROFILE)
    sys.argv = ["motor_node", "--profile", str(profile), "--hardware-approved"] + (
        ["--no-motion", "--torque-off"] if scenario == "torque_off" else [])

    # Record the node as soon as the adapter constructs it (WatchdogPinky.__new__ then __init__).
    real_new = object.__new__

    def remember(cls, *a, **k):
        obj = real_new(cls)
        if getattr(cls, "__name__", "") == "WatchdogPinky":
            state.node = obj
        return obj
    Node.__new__ = staticmethod(remember)
    error = None
    try:
        motor_node.main()
    except Exception as exc:                               # recorded; the timeline is still written
        error = f"{type(exc).__name__}: {exc}"
    final = {i: dict(m.table) for i, m in packet.motors.items()}
    Path(out).write_text(json.dumps(dict(samples=state.samples, error=error, errors=state.node.errors,
                                         refused_before_arm=state.refused_before_arm, final=final,
                                         feedback_count=state.node.feedback_count,
                                         log=packet.log[:60])))


class MotorNodeStubTests(unittest.TestCase):
    def run_scenario(self, scenario):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "result.json"
            subprocess.run([sys.executable, "-B", __file__, "--child", scenario, str(out)], check=True, timeout=30,
                           cwd=ROOT, env=dict(os.environ, PYTHONPATH=os.pathsep.join([str(ROOT)] + sys.path)))
            return json.loads(out.read_text())

    @staticmethod
    def window(result, a, b):
        return [s for s in result["samples"] if a <= s["t"] < b]

    def assert_released(self, result):
        for table in result["final"].values():
            self.assertEqual((table["64"], table["98"]), (0, 0))

    def test_normal(self):
        r = self.run_scenario("normal")
        self.assertIsNone(r["error"])
        self.assertTrue(r["refused_before_arm"])
        log = [tuple(w) for w in r["log"]]
        torque_on = [i for i, w in enumerate(log) if w[1:] == (64, 1)]
        self.assertEqual(len(torque_on), 2)                 # the stock "torque on before Goal 0" never ran
        for dxl_id in (1, 2):
            self.assertLess(max(i for i, w in enumerate(log) if w == (dxl_id, 104, 0)), torque_on[0])
            self.assertLess(max(i for i, w in enumerate(log) if w == (dxl_id, 98, 5)), torque_on[0])
        self.assertTrue(all(s["velocity"] == [0, 0] for s in self.window(r, 0, 0.19)))
        self.assertTrue(any(s["velocity"][0] > 0 for s in self.window(r, 0.3, 0.8)))
        self.assertTrue(all(s["velocity"] == [0, 0] for s in self.window(r, 1.15, 2)))   # 300 ms lease
        self.assertTrue(all(s["fault"] is None for s in r["samples"]))
        self.assertTrue(all(s["watchdog"] == [5, 5] for s in self.window(r, 0.2, 1.3)))
        self.assertEqual(r["errors"], [])
        self.assert_released(r)

    def test_sigterm(self):
        r = self.run_scenario("sigterm")
        self.assertIsNone(r["error"])
        self.assertTrue(any(s["velocity"][0] > 0 for s in self.window(r, 0.3, 0.6)))
        self.assertLess(r["samples"][-1]["t"], 0.8)        # the loop ended at the signal
        self.assert_released(r)

    def test_hang(self):
        r = self.run_scenario("hang")
        frozen = self.window(r, 0.6, 0.8)
        self.assertTrue(any(s["velocity"][0] > 0 for s in self.window(r, 0.4, 0.6)))
        stopped = [s for s in frozen if s["velocity"] == [0, 0]]
        self.assertTrue(stopped)
        self.assertLess(stopped[0]["t"] - frozen[0]["t"], 0.15)    # 100 ms watchdog + sampling
        self.assertTrue(all(s["watchdog"] == [255, 255] for s in frozen if s["t"] > stopped[0]["t"]))
        after = self.window(r, 1.0, 2)
        self.assertTrue(all(s["velocity"] == [0, 0] for s in after))   # commands sent again: refused
        self.assertEqual(after[-1]["fault"], "bus_watchdog_tripped")
        self.assertEqual(after[-1]["torque"], [0, 0])

    def test_serial_failure(self):
        r = self.run_scenario("serial")
        down = self.window(r, 0.6, 0.9)
        self.assertTrue(any(s["velocity"][0] > 0 for s in self.window(r, 0.4, 0.6)))
        stopped = [s for s in down if s["velocity"] == [0, 0]]
        self.assertTrue(stopped)
        self.assertLess(stopped[0]["t"] - down[0]["t"], 0.15)
        after = self.window(r, 1.0, 2)
        self.assertTrue(all(s["velocity"] == [0, 0] for s in after))
        self.assertIsNotNone(after[-1]["fault"])
        self.assertEqual(after[-1]["torque"], [0, 0])               # torque off once the bus answers again

    def test_torque_off_feedback_only(self):
        r = self.run_scenario("torque_off")
        self.assertIsNone(r["error"])
        self.assertTrue(all(s["torque"] == [0, 0] and s["velocity"] == [0, 0] and s["goal"] == [0, 0]
                            for s in r["samples"]))
        self.assertTrue(all(not s["armed"] and s["fault"] is None for s in r["samples"]))
        self.assertNotIn([1, 64, 1], r["log"])
        self.assertNotIn([2, 64, 1], r["log"])
        self.assertEqual(r["feedback_count"] >= 20, True)

    def test_stale_goal_with_status_reads_only(self):
        r = self.run_scenario("stale_goal")
        stale = self.window(r, 0.9, 2)
        self.assertTrue(any(s["velocity"][0] > 0 for s in stale))   # the watchdog alone keeps it turning
        stopped = next(s for s in stale if s["velocity"] == [0, 0])
        self.assertLess(stopped["t"] - 0.9, 0.45)                     # 0.3 s coast limit + status period
        self.assertEqual(stale[-1]["fault"], "motion_without_command")
        self.assertEqual(stale[-1]["torque"], [0, 0])
        self.assertTrue(all(s["velocity"] == [0, 0] for s in stale if s["t"] > stopped["t"]))


if __name__ == "__main__":
    if len(sys.argv) == 4 and sys.argv[1] == "--child":
        install(sys.argv[2], sys.argv[3])
    else:
        unittest.main()
