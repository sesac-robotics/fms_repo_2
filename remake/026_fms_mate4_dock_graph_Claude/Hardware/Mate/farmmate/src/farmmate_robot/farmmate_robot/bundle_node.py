"""③ 보고 노드: 로봇 → FM. 핑키 토픽을 정의서 v5 메시지로 바꿔 보낸다. 핑키 원본은 고치지 않는다.

  battery/percent + battery/voltage  → battery_status (BatteryStatus, 1초, Best Effort)     [MB]
  tf(map → base_footprint) + odom    → robot_pose     (RobotPose,     0.2초, Best Effort)   [MP]
  배터리 30% 이하 · 80% 이상, Nav2 준비 → robot_event (RobotEvent, Reliable)             [ME]
     READY 는 Nav2 가 켜졌는데 위치를 모를 때 3초마다 (FM 이 MA 로 초기 위치를 줄 때까지)
     ESTOP_ON · ESTOP_OFF 는 ④ 명령 노드(비상 정지)를 만들 때 넣는다

이름은 모두 '/' 없이 쓴다. 네임스페이스 /mate2 안에서 켜면 /mate2/battery_status 가 된다.
  ros2 launch farmmate_robot report.launch.py ns:=mate2
"""
from __future__ import annotations

import rclpy
from farmmate_msgs.msg import BatteryStatus, RobotEvent, RobotPose
from nav2_msgs.action import NavigateThroughPoses
from rclpy.action import ActionClient
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import Float32
from tf2_ros import Buffer, TransformException, TransformListener

from farmmate_robot.bundle import BatteryBundle, EventRule, PoseBundle, robot_id_from_ns, yaw_of

BEST_EFFORT = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
RELIABLE = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
EVENT = {"READY": RobotEvent.READY, "BATTERY_LOW": RobotEvent.BATTERY_LOW, "BATTERY_OK": RobotEvent.BATTERY_OK}


class BundleNode(Node):
    def __init__(self):
        super().__init__("farmmate_report")
        rid = int(self.declare_parameter("robot_id", 0).value) or robot_id_from_ns(self.get_namespace())
        if not 1 <= rid <= 255:
            raise ValueError(f"robot_id 를 알 수 없음 (네임스페이스 {self.get_namespace()}). ns:=mate2 처럼 켜거나 robot_id:=2 를 주세요")
        self.rid = rid
        self.base = str(self.declare_parameter("base_frame", "base_footprint").value)
        self.battery, self.pose, self.events = BatteryBundle(), PoseBundle(), EventRule()
        self._warned = False
        self._was = None

        # 받는 쪽은 Best Effort: 보내는 쪽이 Reliable 이든 Best Effort 든 받을 수 있다
        self.create_subscription(Float32, "battery/percent", lambda m: self.battery.on_percent(m.data, self.now()), qos_profile_sensor_data)
        self.create_subscription(Float32, "battery/voltage", lambda m: self.battery.on_voltage(m.data), qos_profile_sensor_data)
        self.create_subscription(Odometry, "odom", lambda m: self.pose.on_speed(m.twist.twist.linear.x, self.now()), qos_profile_sensor_data)
        self.tf = Buffer()
        self._tl = TransformListener(self.tf, self)         # /tf 는 launch 에서 tf 로 돌린다

        self.mb = self.create_publisher(BatteryStatus, "battery_status", BEST_EFFORT)
        self.mp = self.create_publisher(RobotPose, "robot_pose", BEST_EFFORT)
        self.me = self.create_publisher(RobotEvent, "robot_event", RELIABLE)
        self.nav2 = ActionClient(self, NavigateThroughPoses, "navigate_through_poses")     # Nav2 가 켜졌는지만 본다 (보내지 않음)
        self.create_timer(1.0, self.send_battery)
        self.create_timer(1.0, self.check_ready)
        self.create_timer(0.2, self.send_pose)
        self.get_logger().info(f"mate{rid}: 배터리 → {self.mb.topic_name}, 위치 → {self.mp.topic_name}, 이벤트 → {self.me.topic_name}")

    def now(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def send_battery(self):
        v = self.battery.get(self.now())
        if v is None:
            if not self._warned:
                self.get_logger().warn("battery/percent 가 안 온다 → 배터리를 보내지 않음")
                self._warned = True
            return
        self._warned = False
        for e in self.events.battery(v[0]):
            self.send_event(e, v[0])
        m = BatteryStatus(robot_id=self.rid, percent=v[0], voltage=v[1])
        m.stamp = self.get_clock().now().to_msg()
        self.mb.publish(m)

    def send_pose(self):
        try:
            t = self.tf.lookup_transform("map", self.base, Time())
            p, q = t.transform.translation, t.transform.rotation
            self.pose.on_tf(p.x, p.y, yaw_of(q.x, q.y, q.z, q.w), Time.from_msg(t.header.stamp).nanoseconds / 1e9)
        except TransformException:
            pass                                            # 아직 위치를 못 잡음 → localized = false
        ok, x, y, yaw, speed = self.pose.get(self.now())
        if ok != self._was:
            self.get_logger().info("위치를 잡음" if ok else "위치를 모름 (초기 위치를 기다림)")
            self._was = ok
        m = RobotPose(robot_id=self.rid, localized=ok, x=x, y=y, yaw=yaw, speed=speed)
        m.stamp = self.get_clock().now().to_msg()
        self.mp.publish(m)


    def check_ready(self):
        ok = self.pose.get(self.now())[0]
        if self.battery.get(self.now()) is None:       # 배터리를 아직 모르면 기다림 (READY 에 0% 가 실리지 않게)
            return
        if self.events.ready(self.nav2.server_is_ready(), ok, self.now()):
            self.send_event("READY")

    def send_event(self, name, battery=None):
        if battery is None:
            v = self.battery.get(self.now())
            battery = v[0] if v else 0.0
        m = RobotEvent(robot_id=self.rid, event=EVENT[name], battery=float(battery))
        m.stamp = self.get_clock().now().to_msg()
        self.me.publish(m)
        self.get_logger().info(f"ME {name} 보냄 (배터리 {battery:.0f}%)")


def main():
    rclpy.init()
    node = None
    try:
        node = BundleNode()
        rclpy.spin(node)
    except ValueError as e:
        rclpy.logging.get_logger("farmmate_report").error(str(e))
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
