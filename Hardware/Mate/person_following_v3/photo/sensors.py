"""LiDAR points (robot-frame angle rad left +, range m) and odom pose; safety checks (SPEC_common.md B)."""
import math
import time

from vision import wrap


class Sensors:
    def __init__(self, node, a):
        from sensor_msgs.msg import LaserScan
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        self.a, self.pts, self.front, self.scan_t, self.pose, self.odom_t = a, None, None, 0., None, 0.
        node.create_subscription(LaserScan, a.scan_topic, self.on_scan, qos_profile_sensor_data)
        node.create_subscription(Odometry, a.odom_topic, self.on_odom, 10)

    def on_scan(self, m):
        self.pts = [(wrap(m.angle_min + i * m.angle_increment + self.a.lidar_yaw), r)
                    for i, r in enumerate(m.ranges) if m.range_min < r < m.range_max]
        self.front, self.scan_t = self.sector_min(-self.a.front_deg, self.a.front_deg), time.monotonic()

    def on_odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose, self.odom_t = (m.pose.pose.position.x, m.pose.pose.position.y, yaw), time.monotonic()

    def sector_min(self, lo_deg, hi_deg):
        """Closest return between two angles (deg, left +); 0 if no scan yet."""
        lo, hi = math.radians(lo_deg), math.radians(hi_deg)
        return 0. if self.pts is None else min((r for th, r in self.pts if lo <= th <= hi), default=float('inf'))

    def range_at(self, bearing, half_deg=3.):
        """Closest return within +-half_deg of bearing; None if none or the scan is old."""
        if self.pts is None or time.monotonic() - self.scan_t > 0.5:
            return None
        return min((r for th, r in self.pts if abs(wrap(th - bearing)) <= math.radians(half_deg)), default=None)

    def points(self, max_r=3.0):
        return [(th, r) for th, r in (self.pts or []) if r < max_r]

    def turn_blocked(self, direction):
        """An in-place turn toward direction (+ left) would bring a point within turn_margin of the body in the
        next 5 or 10 deg. Body = rectangle around the wheel axle; points already inside it are ignored."""
        a = self.a
        F, B, W, m = a.body_front, a.body_rear, a.body_half, a.turn_margin
        pts = [(a.lidar_x + r * math.cos(th), r * math.sin(th)) for th, r in self.points(0.3)]
        pts = [(x, y) for x, y in pts if not (-B <= x <= F and abs(y) <= W)]
        for deg in (5., 10.):
            c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg)) * (1 if direction > 0 else -1)
            if any(-B - m <= c * x + s * y <= F + m and abs(c * y - s * x) <= W + m for x, y in pts):
                return True
        return False

    def block(self):
        """Safety reason or None: no scan / no odom for 0.5 s, or something in front within stop_dist."""
        now = time.monotonic()
        if now - self.scan_t > 0.5 or now - self.odom_t > 0.5:
            return 'lidar_stale' if now - self.scan_t > 0.5 else 'odom_stale'
        return f'obstacle {self.front:.2f}m' if self.front is not None and self.front < self.a.stop_dist else None
