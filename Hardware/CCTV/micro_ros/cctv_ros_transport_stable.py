"""Synchronous acknowledged steps; no worker sends heartbeats during stalled inference."""
import time
import secrets
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import UInt32, Int32MultiArray

class RosPanTilt:
    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node('yoloe_cctv')
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        self.pub = self.node.create_publisher(UInt32, '/cctv/pan_tilt/command', qos)
        self.sub = self.node.create_subscription(Int32MultiArray,
            '/cctv/pan_tilt/status', self._status, qos)
        self.state = None
        self.received = 0.0
        self.seq = secrets.randbelow(0x7fffff) + 1
        self.last_tx = 0.0
        deadline = time.monotonic() + 10
        while self.state is None or self.pub.get_subscription_count() == 0:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if time.monotonic() > deadline:
                self.close()
                raise RuntimeError('ESP32 discovery timeout; check micro-ROS agent')

    def _status(self, msg):
        if len(msg.data) == 5:
            self.state = tuple(msg.data)
            self.received = time.monotonic()

    def send(self, cmd):
        if cmd not in 'adwschxADWS' or len(cmd) != 1:
            raise ValueError(cmd)

        self.seq = (self.seq + 1) & 0xffffff
        packet = UInt32(data=(self.seq << 8) | ord(cmd))

        started = time.monotonic()
        deadline = started + (1.2 if cmd == 'h' else 1.0)

        self.pub.publish(packet)
        self.last_tx = time.monotonic()

        retries = 0

        while time.monotonic() < deadline:

            rclpy.spin_once(self.node, timeout_sec=0.02)

            if (
                self.state is not None
                and self.state[0] == self.seq
                and self.received >= started
            ):
                _, pan, tilt, enabled, reason = self.state

                if cmd != 'x' and (
                    not enabled or reason not in (0, 4)
                ):
                    raise RuntimeError(
                        f'ESP32 stopped: {self.state}'
                    )

                return pan, tilt

            # Retry only non-motion heartbeat
            if (
                cmd == 'h'
                and retries < 2
                and time.monotonic() - self.last_tx >= 0.35
            ):
                self.pub.publish(packet)
                self.last_tx = time.monotonic()
                retries += 1
                print(f"[HEARTBEAT RETRY] {retries}", flush=True)

        raise RuntimeError(
            f"ESP32 ACK timeout: cmd={cmd}, "
            f"seq={self.seq}, status={self.state}"
        )

    def check_health(self):
        rclpy.spin_once(self.node, timeout_sec=0)
        if time.monotonic() - self.received > 0.6:
            raise RuntimeError('ESP32 status stale')
        if not self.state[3]:
            raise RuntimeError(f'ESP32 PWM disabled: {self.state}')
        if time.monotonic() - self.last_tx > 0.3:
            self.send('h')

    def close(self):
        try:
            self.send('x')
        except Exception:
            pass  # MCU watchdog independently disables PWM after 2 seconds.
        finally:
            self.node.destroy_node()
            rclpy.shutdown()
