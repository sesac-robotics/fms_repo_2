"""Run the follow-only Pinky motor adapter after physical approval and stock-driver shutdown.

Motor start (dxl_safety): both motors verified with torque off (model, firmware, no automatic torque, velocity mode,
Goal Velocity 0) during the vendor construction; the Bus Watchdog (100 ms) and then torque are set on the first
executor tick, once the 30 Hz feedback timer exists, so the vendor's 1 s settle wait cannot trip it. Until then, and
after any fault, every nonzero command is refused. Faults latch until a new adapter start: feedback failure, a Bus
Watchdog trip or change (read at 10 Hz), motion without a command lease, a failed status read. On a fault: zero,
torque off. The 300 ms command lease is unchanged.
--torque-off (with --no-motion): the motors are prepared but never armed; torque stays off and only feedback and
odometry are published (sensors for a dry run without any motor output)."""
import argparse
import signal
import json
import os
from pathlib import Path
from socket import gethostname
from time import monotonic_ns, time_ns

from . import dxl_safety
from .actuation import MOTOR, exclusive_path, load_profile, motor_lease, stamp_ns, stock_motor_present


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", required=True, type=Path)
    parser.add_argument("--hardware-approved", action="store_true")
    parser.add_argument("--enable-rotation", action="store_true",
                        help="Allow nonzero angular commands after separate rotation approval")
    parser.add_argument("--no-motion", action="store_true", help="Reject every nonzero command during lifecycle validation")
    parser.add_argument("--torque-off", action="store_true",
                        help="Never enable torque: feedback and odometry only (requires --no-motion)")
    parser.add_argument("--health-file", type=Path)
    args = parser.parse_args()
    if args.torque_off and not args.no_motion:
        parser.error("--torque-off requires --no-motion")
    profile = load_profile(args.profile)
    namespace, motor_topic = profile["ros_namespace"], profile["motor_topic"]
    if not args.hardware_approved or gethostname().split(".")[0] != profile["robot_id"]:
        parser.error("Requires the verified profile host and explicit hardware approval")

    import rclpy
    from geometry_msgs.msg import TwistStamped
    from pinky_bringup import bringup as vendor
    from .motor_session import SerialGuard
    Pinky = vendor.Pinky
    from rclpy.clock import Clock, ClockType
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import QoSProfile
    from rclpy.signals import SignalHandlerOptions

    class WatchdogPinky(Pinky):
        def __init__(self):
            self.deadline = None
            self.feedback_tick = None
            self.feedback_wall = None
            self.feedback_count = 0
            self.feedback_valid = False
            self.feedback_fault = False
            self.next_health = 0
            self.motor_armed = self.arm_attempted = False
            self.fault_reason = None
            self.rpm = None
            self.watchdog = None
            self.next_status = 0
            self.guard = dxl_safety.MotionGuard()
            # Keep the allocated node reachable even if the vendor constructor raises.
            original_driver = vendor.DynamixelDriver
            owner = self
            class ObservedDriver(original_driver):
                def initialize_motors(driver, profile_accel=200):
                    # Replaces the vendor sequence (torque on, then Goal 0 a second later); torque stays off here.
                    try:
                        dxl_safety.prepare(dxl_safety.Bus(driver.portHandler, driver.packetHandler),
                                           driver.DXL_IDS, profile_accel)
                        return True
                    except dxl_safety.SafetyError as error:
                        owner.fault_reason = f"prepare: {error}"
                        return False

                def terminate(driver):
                    try:
                        dxl_safety.release(dxl_safety.Bus(driver.portHandler, driver.packetHandler), driver.DXL_IDS)
                    finally:
                        super().terminate()

                def begin(driver):
                    result = super().begin()
                    if result:
                        guard.claim()
                    return result

                def get_feedback(driver):
                    values = super().get_feedback()
                    owner.feedback_valid = len(values) == 4 and all(v is not None for v in values)
                    if owner.feedback_valid:
                        owner.rpm = values[:2]
                        owner.feedback_tick = monotonic_ns()
                        owner.feedback_wall = time_ns()
                        owner.feedback_count += 1
                    else:
                        owner.feedback_fault = True
                    return values
            vendor.DynamixelDriver = ObservedDriver
            try:
                super().__init__()
            finally:
                vendor.DynamixelDriver = original_driver
            if not self.is_initialized:
                return
            self.bus = dxl_safety.Bus(self.driver.portHandler, self.driver.packetHandler)
            self.destroy_subscription(self.twist_sub)
            self.create_subscription(TwistStamped, motor_topic, self.receive, QoSProfile(depth=1))
            self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
            self.create_timer(0.005, self.expire, clock=self.steady_clock)

        def stop(self):
            if self.driver.set_double_rpm(0, 0):
                self.deadline = None
            else:
                # Keep retrying the zero write when the serial bus fails.
                self.deadline = 0
                self.get_logger().error("Zero RPM write failed", throttle_duration_sec=1.)

        def receive(self, message):
            command = message.twist
            x, z = command.linear.x, command.angular.z
            if x == 0 and z == 0:
                self.stop()
                return
            if (args.no_motion or not self.motor_armed or self.fault_reason or self.feedback_fault
                    or not self.feedback_fresh()
                    or message.header.frame_id != profile["base_frame"] or not exclusive_path(self, namespace, motor_topic)
                    or (z != 0 and not args.enable_rotation)):
                self.stop()
                return
            self.deadline = motor_lease(stamp_ns(message.header.stamp), time_ns(), monotonic_ns(), x, z,
                                        (command.linear.y, command.linear.z, command.angular.x, command.angular.y))
            if self.deadline is None:
                self.stop()
            else:
                super().twist_callback(command)

        def feedback_fresh(self):
            return self.feedback_tick is not None and monotonic_ns() - self.feedback_tick < 300_000_000

        def report_health(self):
            if args.health_file is None or monotonic_ns() < self.next_health:
                return
            self.next_health = monotonic_ns() + 100_000_000
            record = dict(pid=os.getpid(), initialized=self.is_initialized, motor_armed=self.motor_armed,
                          fault_reason=self.fault_reason, bus_watchdog=self.watchdog,
                          feedback_count=self.feedback_count, feedback_wall_ns=self.feedback_wall,
                          feedback_valid=self.feedback_valid and self.feedback_fresh() and not self.feedback_fault,
                          no_motion=args.no_motion, torque_off=args.torque_off)
            temporary = args.health_file.with_suffix(".tmp")
            with temporary.open("w") as output:
                json.dump(record, output)
            temporary.replace(args.health_file)

        def fault(self, reason):
            """Latch a fault: zero, torque off, nonzero commands refused until a new adapter start."""
            if self.fault_reason is None:
                self.fault_reason = reason
                self.get_logger().error(f"Motor fault: {reason}; torque off, restart required")
            self.feedback_fault = True
            self.stop()
            # Retried on every later fault call (each 5 ms tick while feedback is failing) until both writes succeed.
            if self.motor_armed and dxl_safety.disarm(self.bus, self.driver.DXL_IDS):
                self.motor_armed = False

        def arm_motors(self):
            self.arm_attempted = True
            try:
                dxl_safety.arm(self.bus, self.driver.DXL_IDS)
            except dxl_safety.SafetyError as error:
                self.fault_reason = f"arm: {error}"
                raise RuntimeError(f"Motor arming failed: {error}") from None
            self.motor_armed = True
            self.next_status = 0

        def check_status(self):
            now = monotonic_ns()
            watchdog = None
            if now >= self.next_status:
                self.next_status = now + 100_000_000
                try:
                    watchdog = [self.bus.read(i, "bus_watchdog") for i in self.driver.DXL_IDS]
                except dxl_safety.SafetyError:
                    self.fault("status_read_failed")
                    return
                self.watchdog = watchdog
            commanded = self.deadline not in (None, 0)
            reason = self.guard.step(now / 1e9, commanded=commanded, rpm=self.rpm, watchdog=watchdog)
            if reason:
                self.fault(reason)

        def expire(self):
            if not self.feedback_fresh() or self.feedback_fault:
                self.fault("feedback_stale_or_failed")
            if not self.arm_attempted and not self.feedback_fault and not args.torque_off:
                self.arm_motors()
            if self.motor_armed:
                self.check_status()
            self.report_health()
            if self.deadline is not None and (monotonic_ns() >= self.deadline or not exclusive_path(self, namespace, motor_topic)):
                self.stop()

    # The legacy subscription is remapped during construction, then destroyed
    # before any executor spins. Nav2 remains on its existing public topics.
    remaps = ["--ros-args", "-r", f"__ns:={namespace}", "-r", f"pinky_bringup:__node:={MOTOR}",
              "-r", "cmd_vel:=person_following/unused_stock_input", "-r", f"odom:={profile['odom_topic']}",
              "-r", f"/tf:={profile['tf_topic']}", "-r", f"/tf_static:={profile['tf_static_topic']}"]
    stopping = False

    def request_stop(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    rclpy.init(domain_id=profile["ros_domain_id"], args=remaps, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    guard = SerialGuard(vendor.SERIAL_PORT_NAME)
    try:
        probe = rclpy.create_node("person_follow_motor_preflight", namespace=namespace, use_global_arguments=False)
        try:
            discovery_deadline = monotonic_ns() + 2_000_000_000
            while not stopping and monotonic_ns() < discovery_deadline:
                rclpy.spin_once(probe, timeout_sec=0.05)
                if stock_motor_present(probe, namespace) or (MOTOR, namespace) in probe.get_node_names_and_namespaces():
                    raise RuntimeError("Another motor node is active")
        finally:
            probe.destroy_node()
        if stopping:
            return
        guard.__enter__()
        node = WatchdogPinky.__new__(WatchdogPinky)
        node.__init__()
        if not node.is_initialized or node.get_name() != MOTOR or node.get_namespace() != namespace:
            raise RuntimeError(f"Motor initialization or ROS remapping failed ({node.fault_reason})")
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            if node is not None:
                try:
                    driver = getattr(node, "driver", None)
                    if driver is not None and getattr(driver.portHandler, "is_open", False):
                        try:
                            driver.terminate()
                        finally:
                            driver.portHandler.closePort()
                finally:
                    if hasattr(node, "_handle"):
                        node.destroy_node()
        finally:
            try:
                guard.__exit__(None, None, None)
            finally:
                rclpy.try_shutdown()


if __name__ == "__main__":
    main()
