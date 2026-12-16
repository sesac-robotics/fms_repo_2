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
        if cmd not in 'adwschx' or len(cmd) != 1:
            raise ValueError(cmd)
        self.seq = (self.seq + 1) & 0xffffff
        self.pub.publish(UInt32(data=(self.seq << 8) | ord(cmd)))
        self.last_tx = time.monotonic()
        deadline = self.last_tx + 1.0
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.02)
            if self.state is not None and self.state[0] == self.seq:
                _, pan, tilt, enabled, reason = self.state
                if cmd != 'x' and (not enabled or reason not in (0, 4)):
                    raise RuntimeError(f'ESP32 stopped: {self.state}; restart explicitly')
                return pan, tilt
        raise RuntimeError('ESP32 command acknowledgment timeout')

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
