"""배터리만 관제(FM)로 보내는 노드 (MB).  가장 단순한 견본.

  Pinky 원본  battery/percent · battery/voltage (Float32, 5초마다)
      ↓  마지막 값을 보관
  관제로      battery_status (farmmate_msgs/BatteryStatus, 1초마다, Best Effort)

이름은 '/' 없이 쓴다 → 네임스페이스 /mate2 에서 켜면 /mate2/battery_status
  ros2 run farmmate_robot battery_node --ros-args -r __ns:=/mate2
"""
import re

import rclpy
from farmmate_msgs.msg import BatteryStatus
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Float32

STALE_S = 15.0          # 원본 잔량이 15초 넘게 안 오면 보내지 않는다 (원본은 5초마다 → 세 번 놓치면)


class BatteryNode(Node):
    def __init__(self):
        super().__init__("farmmate_battery")
        m = re.fullmatch(r"/mate(\d+)", self.get_namespace())         # /mate2 → 2
        if not m:
            raise SystemExit("네임스페이스가 /mate{N} 이 아님. --ros-args -r __ns:=/mate2 처럼 켜세요")
        self.robot_id = int(m.group(1))
        self.percent, self.voltage, self.got_at = None, 0.0, 0.0

        # 받기: Pinky 원본 (Best Effort 로 받으면 보내는 쪽이 어떤 QoS 든 받을 수 있다)
        self.create_subscription(Float32, "battery/percent", self.on_percent, qos_profile_sensor_data)
        self.create_subscription(Float32, "battery/voltage", self.on_voltage, qos_profile_sensor_data)
        # 보내기: 관제용 (정의서 MB)
        self.pub = self.create_publisher(BatteryStatus, "battery_status",
                                         QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_timer(1.0, self.send)
        self.get_logger().info(f"mate{self.robot_id}: 배터리 → {self.pub.topic_name}")

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_percent(self, msg):
        self.percent, self.got_at = float(msg.data), self.now()

    def on_voltage(self, msg):
        self.voltage = float(msg.data)

    def send(self):
        if self.percent is None or self.now() - self.got_at > STALE_S:
            return                                    # 원본이 없으면 안 보냄 → 관제가 3초 뒤 "끊김" 으로 봄
        out = BatteryStatus(robot_id=self.robot_id, percent=self.percent, voltage=self.voltage)
        out.stamp = self.get_clock().now().to_msg()
        self.pub.publish(out)


def main():
    rclpy.init()
    try:
        rclpy.spin(BatteryNode())
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
