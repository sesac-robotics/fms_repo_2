#!/usr/bin/env python3
"""driving_backup의 ROS 2 비전 주행 노드. 개발 PC에서 로봇 입력으로 시험한다. 토픽은 --scan-topic, --odom-topic, --cmd-topic으로 정한다."""
import argparse
import json
import math
import signal
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.time import Time
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CompressedImage, Image, LaserScan
from std_msgs.msg import Bool, String

import path_follow_core as core
from onnx_seg_opencv import OnnxSeg
from camera_ros_bridge import stream_frames
from lidar_pass_tracker import LidarPassTracker, ScanSample
from aisle_fusion import AisleFusion, LIDAR_X_M, fusion_command
from lidar_guard import LidarGuard, GUARD_MARGIN_M
from camera_stability import CameraStabilizer
from aisle_center import AisleCenter
from shadow_fill import fill_shadow_holes
from wall_shadow import drop_wall_shadow
from drive_view import render, stop_reason
from aisle_drive import START_CLEAR_M, AisleDrive, CAM_X_M, camera_contacts, ground_to_pixel
from floor_view import FLOOR_CONF, HIDE_TOP, infer_floor
from map_corridor import DEFAULT_GRAPH, DEFAULT_MAP, MapCorridor

# --conf를 넘는 바닥이 없어도 LiDAR가 앞이 열린 통로라고 확인하면 이 점수까지 인정한다.
# 바닥이 보이는 저장 화면은 0.76 이상이었다.
OPEN_AISLE_CONF = 0.70
# AUTO: LiDAR로 갈 틈이 비어 있음을 확인했을 때의 바닥 점수 기준. 겹치고 말린 종이가 0.31~0.36이었다 (22:05 mate3).
LIDAR_LANE_CONF = 0.30
AUTO_STOP_M = 0.10    # AUTO: 로봇 정면 띠의 LiDAR 점이 이 안이면 정지 (LiDAR에서 앞범퍼까지 7.2 cm)
AUTO_WAIT_S = 4.0     # AUTO: 막힌 채 이 시간이 지나면 주행을 끝낸다

# Aisle test cap. Closed-loop sim (sim_fusion_pass.py) had no contact up to 12 cm/s x 0.7 beside the robot.
MAX_TEST_SPEED_CM_S = 12.0


def raw_to_bgr(msg):
    buf = np.frombuffer(msg.data, np.uint8)
    enc = msg.encoding.lower()
    if enc == 'mono8':
        return cv2.cvtColor(buf.reshape(msg.height, msg.step)[:, :msg.width], cv2.COLOR_GRAY2BGR)
    if enc in ('bgr8', 'rgb8'):
        img = buf.reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if enc == 'rgb8' else img.copy()
    if enc in ('yuyv', 'yuv422_yuy2'):
        return cv2.cvtColor(buf.reshape(msg.height, msg.width, 2), cv2.COLOR_YUV2BGR_YUYV)
    return None


class Onboard(Node):
    def __init__(self, args):
        super().__init__('path_follow_onboard')
        self.args = args
        self.lock = threading.Lock()
        self.frame, self.frame_t = None, 0.0
        self.front_dist, self.front_lat, self.scan_t = None, None, 0.0
        self.odom_pose = None
        self.odom_t = 0.0
        self.odom_stamp = 0.0
        self.last_scan = None
        self.lidar_sample = None
        self.local_go = False   # --local-start: 로봇 창의 Enter로 켜고 끔
        self.enable_t = 0.0  # 마지막으로 enable=True 받은 시각

        if not args.camera_url:
            self.create_subscription(Image, args.topic, self.on_image, qos_profile_sensor_data)
        if not args.no_scan:
            self.create_subscription(LaserScan, args.scan_topic, self.on_scan, qos_profile_sensor_data)
        if args.short_test_state:
            self.create_subscription(Odometry, args.odom_topic, self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Bool, args.enable_topic, self.on_enable, 10)
        # 015: 그래프 주행(PC)이 부르는 동안만 판단하고, 허가가 이어지는 동안만 달린다
        self.watch_t, self.token, self.max_m, self.midway = 0.0, '', 0.0, False
        self.state_pub = None
        if args.graph_pass:
            self.create_subscription(String, args.graph_pass + '/request', self.on_request, 1)
            self.state_pub = self.create_publisher(String, args.graph_pass + '/state', 1)
        self.cmd_pub = self.create_publisher(Twist, args.cmd_topic, 10)
        self.dbg_pub = self.create_publisher(CompressedImage, '/path_follow/debug/compressed',
                                             qos_profile_sensor_data)
        self.status_pub = self.create_publisher(String, '/path_follow/status', 10)
        self.tf_buffer = None
        self.map_tf_t = 0.0
        if args.map_width:
            # Namespaced robots publish TF on /<robot>/tf (same as the 005 graph tools).
            import tf2_ros
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
            from tf2_msgs.msg import TFMessage
            self.tf_buffer = tf2_ros.Buffer()
            self.create_subscription(TFMessage, args.tf_topic, lambda msg: self.on_tf(msg, False),
                                     QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT))
            self.create_subscription(TFMessage, args.tf_topic + '_static', lambda msg: self.on_tf(msg, True),
                                     QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                                                durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def on_tf(self, msg, static):
        for transform in msg.transforms:
            if static:
                self.tf_buffer.set_transform_static(transform, 'robot')
            else:
                self.tf_buffer.set_transform(transform, 'robot')
                if transform.header.frame_id.lstrip('/') == 'map':
                    with self.lock:
                        self.map_tf_t = time.monotonic()

    def map_pose(self, max_age_s=2.0):
        """(x, y, yaw) of the base frame in the map frame, or None without a recent map transform."""
        with self.lock:
            age = time.monotonic() - self.map_tf_t
        if self.tf_buffer is None or age > max_age_s:
            return None
        try:
            t = self.tf_buffer.lookup_transform('map', self.args.base_frame, Time()).transform
        except Exception:  # noqa: BLE001  tf2 raises several lookup error types
            return None
        q = t.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return t.translation.x, t.translation.y, yaw

    def on_image(self, msg):
        img = raw_to_bgr(msg)
        if img is not None:
            self.set_frame(img)

    def set_frame(self, img):
        img = core.rotate(img, self.args.rotate)
        with self.lock:
            self.frame, self.frame_t = img, time.monotonic()

    def read_camera(self, stopping):
        try:
            for frame in stream_frames(self.args.camera_url, stopping, self.get_logger()):
                self.set_frame(frame)
        except RuntimeError as error:
            self.get_logger().error(str(error))
            stopping.set()

    def on_scan(self, msg):
        """로봇 정면 띠(|옆| < robot_half_width) 안의 가장 가까운 앞 거리 (옆벽 무시)."""
        c = math.radians(self.args.scan_front_deg)
        half = math.radians(self.args.scan_half_deg)
        r = np.asarray(msg.ranges, dtype=np.float32)
        ang = msg.angle_min + np.arange(r.size) * msg.angle_increment
        rel = (ang - c + np.pi) % (2 * np.pi) - np.pi
        usable = np.isfinite(r) & (r > max(msg.range_min, 0.02)) & (r < msg.range_max)
        valid = (np.abs(rel) <= half) & usable
        finite_ranges = np.where(usable, r, 0.0)
        x, y = finite_ranges * np.cos(rel), finite_ranges * np.sin(rel)
        in_path = valid & (x > 0) & (np.abs(y) < self.args.robot_half_width)
        d, lat = None, None
        if in_path.any():
            i = int(np.argmin(np.where(in_path, x, np.inf)))
            d, lat = float(x[i]), float(y[i])   # lat + = 로봇 왼쪽
        with self.lock:
            now = time.monotonic()
            self.front_dist, self.front_lat = d, lat
            self.last_scan = ScanSample(now, tuple(r), msg.angle_min, msg.angle_increment,
                                        msg.range_min, msg.range_max, self.odom_pose or (0.0, 0.0, 0.0))
            self.scan_t = now if not self.args.lidar_pass or usable.any() else 0.0
            if self.args.lidar_pass or self.args.lidar_guard:
                self.lidar_sample = None
                stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                timestamps_match = not (stamp and self.odom_stamp) or abs(stamp - self.odom_stamp) <= 0.25
                if usable.any() and self.odom_pose is not None and now - self.odom_t <= 0.25 and timestamps_match:
                    self.lidar_sample = ScanSample(now, tuple(r), msg.angle_min, msg.angle_increment,
                                                  msg.range_min, msg.range_max, self.odom_pose)

    def on_request(self, msg):
        """{"token": 요청 이름, "go": 달려도 되는지, "max_m": 이번에 갈 수 있는 거리}. 1초 안에 다시 오지 않으면 멈춘다."""
        try:
            request = json.loads(msg.data)
            token, go, max_m = str(request['token']), request['go'] is True, float(request['max_m'])
        except (ValueError, KeyError, TypeError):
            return
        go = go and bool(token) and math.isfinite(max_m) and 0.0 < max_m <= 2.0
        with self.lock:
            now = time.monotonic()
            self.watch_t = now
            if go and token != self.token and now - self.enable_t < self.args.enable_timeout:
                go = False       # 달리는 중에 다른 요청이 끼어들면 멈춘다
            self.token = token
            self.enable_t = now if go else 0.0
            if go:
                self.max_m = max_m
                self.midway = request.get('midway') is True      # 비켜 가다 섰던 자리에서 이어 가기

    def watched(self):
        with self.lock:
            return time.monotonic() - self.watch_t < 1.5

    def publish_state(self, mode, **values):
        if self.state_pub is not None:
            self.state_pub.publish(String(data=json.dumps({'mode': mode, 'token': self.token, **values}, ensure_ascii=False)))

    def on_enable(self, msg):
        if self.args.graph_pass and msg.data:
            return                # 015: 출발은 그래프 주행만 시킨다. 화면 보기 창의 Space는 듣지 않는다
        with self.lock:
            self.enable_t = time.monotonic() if msg.data else 0.0
            if not msg.data:
                self.local_go = False   # PC는 정지만 시킬 수 있다

    def on_odom(self, msg):
        point = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self.lock:
            self.odom_pose = (point.x, point.y, yaw)
            self.odom_t = time.monotonic()
            self.odom_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def snapshot(self):
        with self.lock:
            now = time.monotonic()
            f = self.frame
            fresh = now - self.scan_t < 1.0
            fd = self.front_dist if fresh else None
            fl = self.front_lat if fresh else None
            enabled = self.local_go if self.args.local_start else now - self.enable_t < self.args.enable_timeout
            odom_xy = self.odom_pose[:2] if self.odom_pose is not None and now - self.odom_t < 1.0 else None
            return f, self.frame_t, fd, fl, enabled, fresh, odom_xy, self.lidar_sample if fresh else None

    def smoother_ready(self):
        return any(item.node_name == 'velocity_smoother' for item in self.get_subscriptions_info_by_topic(self.args.cmd_topic))

    def drive_test_blocker(self, state, scan_fresh):
        if not scan_fresh:
            return 'fresh LiDAR scan unavailable'
        allowed = {'AVOID': ('AVOID', 'PASS', 'FUSE'), 'PASS': ('AVOID', 'PASS', 'FUSE'),
                   'AUTO': ('GO', 'AVOID', 'PASS')}.get(self.args.short_test_state, ('GO',))
        if state not in allowed:
            return state if self.args.short_test_state == 'AUTO' else f'expected {self.args.short_test_state}, camera judged {state}'
        if not self.smoother_ready():
            return 'Nav2 velocity_smoother input unavailable'
        return None

    def read_enter(self, lines):
        """Enter 한 번이면 출발, 다시 누르면 정지. 터미널이 닫히면 정지."""
        for _ in lines:
            with self.lock:
                self.local_go = not self.local_go
                print('출발' if self.local_go else '정지', flush=True)
        with self.lock:
            self.local_go = False

    def local_hold(self):
        """시간 종료·정지 뒤에는 Enter를 다시 눌러야 출발한다."""
        with self.lock:
            self.local_go = False

    def send(self, lin, ang):
        t = Twist()
        t.linear.x, t.angular.z = float(lin), float(ang)
        self.cmd_pub.publish(t)

    def stop(self, repeat=1):
        for _ in range(repeat):
            self.send(0.0, 0.0)
            if repeat > 1:
                time.sleep(0.02)

    def status(self, text):
        self.status_pub.publish(String(data=text))

    def want_debug(self):
        return self.dbg_pub.get_subscription_count() > 0

    def debug(self, vis):
        small = vis if vis.shape[:2] == (360, 480) else cv2.resize(vis, (320, 240))     # 480x360 = drive_view 화면
        ok, buf = cv2.imencode('.jpg', small, [cv2.IMWRITE_JPEG_QUALITY, 60])
        if ok:
            m = CompressedImage()
            m.format = 'jpeg'
            m.data = buf.tobytes()
            self.dbg_pub.publish(m)

    def save_stop_frame(self, image, mask, measurement, state, reason, view=None):
        directory = Path(__file__).resolve().parent / 'results' / 'drive_stops' / str(time.time_ns())
        try:
            directory.mkdir(parents=True)
            overlay = view if view is not None else core.draw_overlay(image, mask, measurement, state, 0.0, 0.0, info=reason)[0]
            if not (cv2.imwrite(str(directory / 'frame.png'), image)
                    and cv2.imwrite(str(directory / 'overlay.jpg'), overlay)):
                raise OSError('OpenCV could not write the frame')
        except (cv2.error, OSError) as error:
            self.get_logger().warn(f'정지 프레임 저장 실패 — {error}')
            return
        self.get_logger().info(f'정지 프레임 저장 — {directory}')


MAP_HEADING_TOL_RAD = math.radians(30)
MAP_WALL_TOL_M = 0.03


def map_guard(found, pose, lidar_walls):
    """('accept'|'reject'|'none', reason) for a map width at the current map pose.

    2026-12-11 18:17/18:23: the robot was carried, AMCL kept the old pose and the map gave the width
    of another place (56.5, 42.5 cm), also from an edge across the robot heading. Accept only when the
    edge runs along the heading and a LiDAR wall agrees with the map wall on the same side.
    A LiDAR line much closer than the map wall is not counted against the map (a parked robot side).
    """
    if pose is None:
        return 'none', 'no_pose'
    if found is None:
        return 'none', 'off_graph'
    edge_dir = math.atan2(found.direction[1], found.direction[0])
    off = abs((pose[2] - edge_dir + math.pi) % (2 * math.pi) - math.pi)
    if off > MAP_HEADING_TOL_RAD:
        return 'reject', f'edge {math.degrees(off):.0f}deg off heading'
    diffs = {side: lidar_walls[side] - map_m for side, map_m in (('R', found.right_m), ('L', found.left_m))
             if lidar_walls.get(side) is not None}
    text = ' '.join(f'{side}{100 * diff:+.1f}cm' for side, diff in diffs.items())
    if not diffs:
        return 'none', 'no LiDAR wall to check'
    # One side must match. A line much closer than the map wall on the other side may be a parked
    # robot, but both sides closer (or no side matching) means the map pose is somewhere else.
    if any(abs(diff) <= MAP_WALL_TOL_M for diff in diffs.values()):
        return 'accept', text
    return 'reject', 'LiDAR ' + text


def operator_view(img, planner, guard, pose, mode, state, info, lin):
    """020: 조작자 화면. 갈 길 하나. 023: 가는 중 초록, 출발할 수 있으면 파랑, 못 가면 회색과 이유."""
    moving = mode == 'DRIVING' and lin > 0.0
    path = planner.path(guard.points, pose) if pose is not None else []
    ready = state in ('GO', 'AVOID', 'PASS') and lin > 0.0
    if moving:
        title, reason = '주행 중', f'잰 통로 폭 {100 * planner.width:.0f}cm'
    elif ready:
        title, reason = '출발 가능', ('시간이 다 됨 — ' if mode == 'TIMEOUT' else '') + f'출발할 수 있음. Enter를 누르세요 (폭 {100 * planner.width:.0f}cm)'
    else:
        title, reason = ('멈춤 — 기다리는 중' if mode == 'WAITING' else '정지'), stop_reason(f'{state} {info}', planner.lidar_gap)
    return render(img, path, planner.cam, moving, title, reason, ready, planner.wall_lines())


def draw_aim(vis, measurement, controller, camera_lin, camera_ang, guard=None):
    """Where the camera aims: big cross at the target column (or the floor centre), its command, the guard."""
    h, w = vis.shape[:2]
    err = controller.target_err if controller.target_err is not None else measurement.err
    x = int(np.clip((err + 1.0) * w / 2.0, 0, w - 1))
    y = int(h * 0.65)
    cv2.line(vis, (w // 2, y), (x, y), (0, 255, 255), 2)
    cv2.drawMarker(vis, (x, y), (0, 0, 0), cv2.MARKER_CROSS, 34, 6)
    cv2.drawMarker(vis, (x, y), (0, 255, 255), cv2.MARKER_CROSS, 34, 3)
    label = f'AIM err={err:+.2f} cam lin={camera_lin:.3f} ang={camera_ang:+.2f}'
    if guard is not None and guard.last is not None:
        label += f' guard={100 * guard.last[1]:.1f}cm'
    cv2.putText(vis, label, (8, h - 40), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3)
    cv2.putText(vis, label, (8, h - 40), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 1)


def pass_command(state, linear, angular, measurement, controller, test_state, odom_move_cm, lidar_tracker=None):
    unmeasured_side_gap = state == 'BLOCKED' and controller.info == core.UNMEASURED_GAP
    if test_state not in ('AVOID', 'PASS') or (state not in ('GO', 'PASS') and not unmeasured_side_gap):
        return state, linear, angular
    waiting_to_pass = (test_state == 'AVOID' and (odom_move_cm is None or odom_move_cm < controller.p.robot_width_cm)
                       and not (lidar_tracker is not None and lidar_tracker.alongside_hits >= 2))
    if waiting_to_pass:
        # 장애물 마스크가 잠깐 사라진 것을 통과 중으로 해석하지 않는다.
        controller.target_err = None
        return ('BLOCKED' if unmeasured_side_gap else 'GO'), 0.0, 0.0
    recovering = lidar_tracker is not None and lidar_tracker.cleared and not measurement.obstacle
    desired_err = controller.aisle_center_error(measurement) if recovering else 0.0
    clearance, steering = controller.passing_clearance(measurement, desired_err)
    if steering and lidar_tracker is not None and not lidar_tracker.cleared:
        steering = None
    if steering is None:
        controller.target_err = None
        width = '--' if clearance is None else f'{clearance:.1f}cm'
        controller.info = f'forward clearance={width} need={controller.need_cm:.1f}'
        return 'BLOCKED', 0.0, 0.0
    controller.target_err = steering
    controller.info = f'forward clearance={clearance:.1f}cm'
    speed = controller.p.v_max * controller.p.avoid_v_scale
    if steering != 0.0:
        controller.info += ' / recenter after LiDAR clear' if recovering else ' / adjusting toward open floor'
        turn = float(np.clip(-controller.p.kp * steering, -controller.p.max_ang, controller.p.max_ang))
        return 'PASS', speed / 2.0, turn
    return 'PASS', speed, 0.0


def write_lidar_scan(stream, sample, tracker, preferred_side, allow_acquire, camera_state, fusion=None):
    record = {
        'time_ns': time.time_ns(),
        'received_at': sample.received_at,
        'angle_min': sample.angle_min,
        'angle_step': sample.angle_step,
        'range_min': sample.range_min,
        'range_max': sample.range_max,
        'ranges': [float(value) if math.isfinite(value) else None for value in sample.ranges],
        'pose': sample.pose,
        'preferred_side': preferred_side,
        'allow_acquire': allow_acquire,
        'camera_state': camera_state,
        'phase': tracker.phase,
        'object_x_m': tracker.rear_x,
        'object_y_m': tracker.side_y,
        'corridor_cm': core.CORRIDOR_CM,
        'fusion': None if fusion is None or not fusion.ready else {
            'e_m': float(fusion.x[0]), 'th_rad': float(fusion.x[1]),
            'obstacle': None if fusion.obstacle is None else [float(v) for v in fusion.obstacle],
            'sources': fusion.sources},
    }
    stream.write(json.dumps(record, separators=(',', ':')) + '\n')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--model', default='best.onnx')
    ap.add_argument('--topic', default='/mate3/camera/image_raw')
    ap.add_argument('--camera-url', help='Read the MJPEG stream directly instead of a ROS image topic')
    ap.add_argument('--scan-topic', default='/mate3/scan')
    ap.add_argument('--odom-topic', default='/mate3/odom')
    ap.add_argument('--rotate', type=int, default=0, choices=[0, 90, 180, 270])
    ap.add_argument('--cmd-topic', default='/path_follow_test/cmd_vel')
    ap.add_argument('--local-start', action='store_true',
                    help='PC 허가 신호 없이 이 터미널의 Enter로 출발/정지 (--max-time 필요)')
    ap.add_argument('--enable-topic', default='/path_follow/enable')
    ap.add_argument('--short-test-state', choices=('AVOID', 'GO', 'PASS', 'AUTO'),
                    help='AUTO = 빈 길·회피·가운데 복귀를 한 번에 (014)')
    ap.add_argument('--lidar-pass', action='store_true', help='Require side/rear tracking before recentering')
    ap.add_argument('--rear-overhang-cm', type=float, default=16.0, help='Distance from LiDAR to rearmost part')
    ap.add_argument('--fusion', action='store_true',
                    help='Fuse odometry, LiDAR walls and camera floor edges; steer beside the parked robot from the fused pose')
    ap.add_argument('--map-width', action='store_true',
                    help='Take the wall-to-wall width from the farm map at the robot map pose (falls back to --corridor-cm)')
    ap.add_argument('--map-yaml', default=str(DEFAULT_MAP))
    ap.add_argument('--graph-json', default=str(DEFAULT_GRAPH))
    ap.add_argument('--tf-topic', default='/mate3/tf')
    ap.add_argument('--base-frame', default='base_footprint')
    ap.add_argument('--obstacle-width-cm', type=float, default=11.0, help='Width of the parked robot')
    ap.add_argument('--no-camera-stability', action='store_true',
                    help='009 off: decide on every single frame as before')
    ap.add_argument('--lidar-guard', action='store_true',
                    help='008: camera decides the command, LiDAR vetoes it when the outline (with basket) would come '
                         'within 1 cm of a return or of a parked-robot box around an isolated LiDAR head')
    ap.add_argument('--allow-reverse', action='store_true',
                    help='Let fusion reverse out of a dead end (005/007). Off by default: stop and wait instead')
    ap.add_argument('--recenter-deg', type=float, default=25.0,
                    help='Heading limit when returning to the aisle centre after the LiDAR pass is clear')
    ap.add_argument('--conf', type=float, default=FLOOR_CONF,
                    help='길로 인정할 모델 확신도 (--hide-top 0으로 끄면 예전 값 0.7을 쓸 것)')
    ap.add_argument('--threads', type=int, default=3, help='OpenCV 추론용 스레드 수')
    ap.add_argument('--v-max', type=float, default=0.06)
    ap.add_argument('--speed-cm-s', type=float, help='Set the test speed limit in cm/s')
    ap.add_argument('--kp', type=float, default=0.8)
    ap.add_argument('--kd', type=float, default=0.15)
    ap.add_argument('--max-ang', type=float, default=0.6)
    ap.add_argument('--min-width', type=float, default=0.15)
    ap.add_argument('--stop-dist', type=float, default=0.15)
    ap.add_argument('--no-scan', action='store_true')
    ap.add_argument('--no-avoid', action='store_true', help='장애물 회피 끔 (v2 동작: 통로 가운데만 따라감)')
    ap.add_argument('--robot-width-cm', type=float, default=11.0, help='틈 판정용 로봇 폭(바퀴 포함)')
    ap.add_argument('--margin-cm', type=float, default=1.5, help='틈 판정 여유(양쪽 합). 틈 < 폭+여유 → BLOCKED')
    ap.add_argument('--corridor-cm', type=float, default=22.5, help='실제 통로 폭(벽~벽). 좌우 틈 환산에 사용')
    ap.add_argument('--pass-extra-cm', type=float, default=25.0,
                    help='장애물이 화면에서 사라진 뒤 비켜선 채로 더 갈 거리 = 카메라→장애물 거리 + 이 값')
    ap.add_argument('--no-wall-ref', action='store_true', help='한쪽 벽 기준 중심 추정 끔 (r1 동작)')
    ap.add_argument('--no-nudge', action='store_true',
                    help='라이다 정면 띠 안 물체가 한쪽 모서리에 있어도 그냥 정지 (r2 동작)')
    ap.add_argument('--scan-front-deg', type=float, default=0.0)
    ap.add_argument('--scan-half-deg', type=float, default=60.0)
    ap.add_argument('--robot-half-width', type=float, default=0.03)
    ap.add_argument('--no-lidar-center', action='store_true', help='빈 길에서도 카메라만으로 조향')
    ap.add_argument('--cv-threads', type=int, default=0, help='모델 계산 스레드 수 (0이면 OpenCV 기본값)')
    ap.add_argument('--no-shadow-fill', action='store_true', help='그림자 구멍 메우기 끔')
    ap.add_argument('--hide-top', type=float, default=HIDE_TOP,
                    help='길 인식 전에 가릴 화면 윗부분 비율 (0이면 끔, 판단 줄 0.45보다 작게)')
    ap.add_argument('--stale', type=float, default=0.5, help='영상이 이 시간(초) 이상 끊기면 정지')
    ap.add_argument('--enable-timeout', type=float, default=1.0, help='PC 하트비트가 이 시간 끊기면 정지')
    ap.add_argument('--graph-pass', default='', metavar='TOPIC',
                    help='그래프 주행이 부를 때만 판단하고 비켜 간다. <TOPIC>/request를 듣고 <TOPIC>/state를 낸다')
    ap.add_argument('--max-time', type=float, default=0.0, help='주행 시작 후 N초에 자동 정지 (0=끔)')
    ap.add_argument('--debug-hz', type=float, default=5.0, help='디버그 영상 송출 주기')
    args = ap.parse_args()
    if not math.isfinite(args.corridor_cm) or args.corridor_cm <= 0:
        ap.error('--corridor-cm must be a positive finite width')
    if args.short_test_state and (args.no_scan or not math.isfinite(args.max_time) or args.max_time <= 0):
        ap.error('--short-test-state needs a LiDAR and a positive finite --max-time')
    if args.graph_pass and (args.local_start or args.short_test_state != 'AUTO' or not args.lidar_guard):
        ap.error('--graph-pass needs --short-test-state AUTO and --lidar-guard, without --local-start')
    if args.local_start and not args.max_time > 0:
        ap.error('--local-start needs a positive --max-time')
    if args.lidar_pass and args.short_test_state not in ('AVOID', 'PASS'):
        ap.error('--lidar-pass requires a pass or avoidance trial')
    if args.short_test_state == 'AUTO' and (not args.lidar_guard or args.lidar_pass or args.no_lidar_center):
        ap.error('AUTO needs --lidar-guard and no --lidar-pass/--no-lidar-center')
    if args.fusion and not args.lidar_pass:
        ap.error('--fusion requires --lidar-pass')
    if not math.isfinite(args.rear_overhang_cm) or args.rear_overhang_cm <= 0:
        ap.error('--rear-overhang-cm must be a positive finite distance')
    v_max = args.v_max
    if args.speed_cm_s is not None:
        if not 0 < args.speed_cm_s <= MAX_TEST_SPEED_CM_S:
            ap.error(f'--speed-cm-s must be greater than 0 and at most {MAX_TEST_SPEED_CM_S:g} for the aisle test')
        v_max = args.speed_cm_s / 100.0

    params = core.Params(v_max=v_max, v_min=min(core.Params().v_min, v_max), kp=args.kp, kd=args.kd, max_ang=args.max_ang,
                         min_width=args.min_width, stop_dist=args.stop_dist,
                         avoid=not args.no_avoid, robot_width_cm=args.robot_width_cm,
                         margin_cm=args.margin_cm, pass_extra_cm=args.pass_extra_cm,
                         follow_narrow_gap=args.short_test_state in ('AVOID', 'PASS'),
                         nudge=not args.no_nudge)
    core.CORRIDOR_CM = args.corridor_cm
    core.WALL_REF = not args.no_wall_ref
    ctrl = core.Controller(params)
    lidar_tracker = None
    if args.lidar_pass:
        lidar_tracker = LidarPassTracker(args.scan_front_deg, args.rear_overhang_cm / 100.0, 0.03,
                                         args.robot_width_cm / 200.0)
    fusion = None
    if args.fusion:
        fusion = AisleFusion(args.corridor_cm / 100.0, args.scan_front_deg, args.rear_overhang_cm / 100.0,
                             args.robot_width_cm / 200.0, args.obstacle_width_cm / 200.0)
    stabilizer = None if args.no_camera_stability else CameraStabilizer()
    new_frame = False
    guard = None
    if args.lidar_guard:
        guard = LidarGuard(args.scan_front_deg, args.rear_overhang_cm / 100.0, args.robot_width_cm / 200.0)
    last_guard_scan = None
    planner = None
    if args.short_test_state == 'AUTO':
        planner = AisleDrive(args.corridor_cm / 100.0, guard.rear, v_max, args.max_ang)
    contacts, planned = None, ('BLOCKED', 0.0, 0.0)
    halted_since = None
    last_fused_scan = None
    camera_walls = []
    corridor_map = MapCorridor(args.map_yaml, args.graph_json) if args.map_width else None
    configured_corridor_cm = args.corridor_cm
    map_note = ' map=off' if corridor_map is None else ' map=wait'
    last_map_check = 0.0
    last_logged_width = None

    map_good_width = None
    map_reject_since = None

    def set_corridor_cm(width_cm):
        args.corridor_cm = width_cm
        core.CORRIDOR_CM = width_cm
        if fusion is not None:
            fusion.width = width_cm / 100.0

    print('모델 로딩...', args.model)
    cv2.setNumThreads(args.threads)
    if args.cv_threads > 0:
        cv2.setNumThreads(args.cv_threads)
    seg = OnnxSeg(args.model, conf=args.conf)
    seg.ignore_top = args.hide_top
    seg.infer(np.zeros((480, 640, 3), np.uint8))  # 워밍업
    print(f'입력 {seg.iw}x{seg.ih}, 워밍업 {seg.last_ms:.0f} ms')

    stop_flag = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop_flag.set())
    signal.signal(signal.SIGHUP, lambda *_: stop_flag.set())   # SSH 창이 끊기면 정지하고 끝낸다
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Onboard(args)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin)
    spin_thread.start()
    camera_thread = None
    if args.camera_url:
        camera_thread = threading.Thread(target=node.read_camera, args=(stop_flag,))
        camera_thread.start()

    was_driving = False
    drive_start = 0.0
    last_state, pass_seen, moved_m, last_standby = '', False, 0.0, 0.0      # 015
    hold_mode = None           # 정지 후에는 Space를 다시 눌러 새로 허가해야 주행한다.
    last_dbg = 0.0
    last_log = 0.0
    first_command_sent = False
    drive_origin = None
    gap_waiting = False
    aisle_center = None if args.no_lidar_center or args.no_scan else AisleCenter(args.scan_front_deg, args.corridor_cm / 100.0)
    shadow_holes, wall_shadow = 0, False
    fps, last_img_t = 0.0, 0.0
    node.get_logger().info(f'준비 완료 — 통로 폭 {args.corridor_cm:g}cm, 정지 상태.' + ('' if args.local_start else ' 모니터에서 Space로 주행'))
    lidar_log = None
    last_lidar_record = None

    try:
        if lidar_tracker is not None:
            directory = Path(__file__).resolve().parent / 'results' / 'lidar_runs'
            directory.mkdir(parents=True, exist_ok=True)
            path = directory / f'{time.time_ns()}.jsonl'
            lidar_log = path.open('x', encoding='utf-8', buffering=1)
            lidar_log.write(json.dumps({'scan_front_deg': args.scan_front_deg,
                                        'rear_overhang_cm': args.rear_overhang_cm,
                                        'robot_width_cm': args.robot_width_cm,
                                        'rear_margin_cm': 3.0}) + '\n')
            node.get_logger().info(f'LiDAR 스캔 기록 — {path}')
        if args.local_start:
            threading.Thread(target=node.read_enter, args=(sys.stdin,), daemon=True).start()
            node.get_logger().info(f'이 창에서 Enter = 출발/정지 (최대 {args.max_time:g}초). PC 신호는 필요 없음')
        while rclpy.ok() and not stop_flag.is_set():
            img, img_t, front, front_lat, enabled, scan_fresh, odom_xy, lidar_sample = node.snapshot()
            now = time.monotonic()

            if hold_mode is not None and args.local_start:
                node.local_hold()
            if not enabled:
                hold_mode = None
            driving = enabled and hold_mode is None
            if driving and not was_driving:
                drive_start = now
                ctrl.reset()
                first_command_sent = False
                drive_origin = None
                pass_seen, moved_m, last_state = False, 0.0, ''
                gap_waiting = False
            if not driving and was_driving:
                node.stop(repeat=3)
                node.get_logger().info('정지')
            if driving and args.max_time > 0 and now - drive_start > args.max_time:
                hold_mode, driving = 'TIMEOUT', False
                node.stop(repeat=3)
                node.get_logger().info(f'{args.max_time:g}초 경과 → 자동 정지')
            if driving and args.graph_pass and first_command_sent:
                pass_seen |= planner.passing or (node.midway and moved_m > 0.02)
                centred = (last_state == 'GO' and planner.aisle is not None and not planner.passing
                           and abs(planner.offset) < 0.015 and abs(planner.heading) < math.radians(6))
                finish = 'DONE' if pass_seen and centred else 'LIMIT' if moved_m >= node.max_m else ''
                if finish:        # 로봇이 스스로 선다. PC와의 통신 지연만큼 더 가지 않는다
                    hold_mode, driving = finish, False
                    node.stop(repeat=3)
                    node.get_logger().info(f'비켜 가기 {finish} — {100 * moved_m:.0f}cm, {planner.info}')
            was_driving = driving
            if args.graph_pass and not driving and not enabled and not node.watched():
                if now - last_standby > 0.5:     # 부르지 않는 동안에는 추론을 쉬어 그래프 주행(Nav2)에 CPU를 남긴다
                    last_standby = now
                    planner.reset()
                    planner.matches = []
                    guard.heads = []
                    node.status('STANDBY')
                    node.publish_state('STANDBY')
                time.sleep(0.05)
                continue

            waiting_for_frame = driving and args.short_test_state and not first_command_sent
            stale_image = img is None or now - img_t > args.stale
            if waiting_for_frame and (stale_image or img_t <= drive_start) and now - drive_start < 1.0:
                node.status('WAITING (새 영상 프레임 대기)')
                time.sleep(0.02)
                continue
            if stale_image or (waiting_for_frame and img_t <= drive_start):
                ctrl.reset()
                if driving:
                    node.stop()
                    if args.short_test_state:
                        hold_mode, was_driving = 'STOPPED', False
                        node.get_logger().warn('주행 시험 정지 — camera frame expired')
                node.status('STALE (영상 없음)')
                node.publish_state('STOPPED' if hold_mode else 'PAUSED', ready=False, why='카메라 화면이 안 들어옴')
                if planner is not None and img is not None and node.want_debug() and now - last_dbg > 1.0 / args.debug_hz:
                    last_dbg = now
                    node.debug(operator_view(img, planner, guard, None, 'STOPPED', 'STALE', '', 0.0))
                time.sleep(0.05)
                continue

            if corridor_map is not None and now - last_map_check > 0.5:
                last_map_check = now
                pose = node.map_pose()
                found = None if pose is None else corridor_map.width_at(*pose)
                lidar_walls = getattr(fusion, 'lidar_walls_m', {}) if fusion is not None else {}
                verdict, why = map_guard(found, pose, lidar_walls)
                if verdict == 'accept':
                    map_good_width = round(100 * found.width_m, 1)
                    map_reject_since = None
                    set_corridor_cm(map_good_width)
                    map_note = f' map={args.corridor_cm:g}cm@{found.edge}({why})'
                elif verdict == 'reject':
                    map_reject_since = map_reject_since or now
                    if now - map_reject_since >= 1.0 or map_good_width is None:
                        map_good_width = None   # localisation does not match the LiDAR: stop trusting the map
                        set_corridor_cm(configured_corridor_cm)
                        map_note = f' map=reject({why})->{configured_corridor_cm:g}cm'
                    else:
                        map_note = f' map=hold {args.corridor_cm:g}cm (reject {why})'
                else:   # no answer here (no pose, off the graph, junction): keep the last trusted width
                    if map_good_width is not None:
                        set_corridor_cm(map_good_width)
                        map_note = f' map=hold {map_good_width:g}cm ({why})'
                    else:
                        set_corridor_cm(configured_corridor_cm)
                        map_note = f' map={why}->{configured_corridor_cm:g}cm'
                if last_logged_width is None or abs(args.corridor_cm - last_logged_width) >= 0.5:
                    last_logged_width = args.corridor_cm
                    where = '--' if pose is None else f'({pose[0]:+.3f},{pose[1]:+.3f},{math.degrees(pose[2]):+.0f}deg)'
                    node.get_logger().info(f'통로 폭 {args.corridor_cm:g}cm —{map_note} pose={where}')
            if img_t > last_img_t:
                if aisle_center is not None:
                    aisle_center.update(node.last_scan)
                    seg.relaxed_conf = OPEN_AISLE_CONF if aisle_center.open_ahead(time.monotonic()) else None
                    if planner is not None and not driving and len(aisle_center.sides(time.monotonic())) == 1:
                        seg.relaxed_conf = OPEN_AISLE_CONF   # 015: 낮은 벽. 벽 밑선이 LiDAR 벽과 맞아야만 출발하므로 여기서는 낮춰도 된다
                    if planner is not None and scan_fresh and planner.lidar_gap:
                        seg.relaxed_conf = LIDAR_LANE_CONF   # 장애물 옆에서는 벽이 가려 open_ahead가 풀린다
                mask = core.clean_floor_mask(infer_floor(seg, img, args.hide_top))
                if not args.no_shadow_fill:
                    mask, shadow_holes = fill_shadow_holes(img, mask, args.hide_top)
                m = core.measure(mask, known_width_cm=args.corridor_cm)
                wall_shadow = False
                if aisle_center is not None and not args.no_shadow_fill:
                    aisle_center.update(node.last_scan)
                    m, wall_shadow = drop_wall_shadow(img, mask, m, aisle_center, time.monotonic())
                if stabilizer is not None:
                    m = stabilizer.measurement(m)
                new_frame = True
                if planner is not None:
                    moment = time.monotonic()
                    if mask.any() and not driving:
                        before = planner.cam, planner.low_side
                        planner.look(mask, aisle_center.walls(moment), aisle_center.sides(moment))
                        if before != (planner.cam, planner.low_side):
                            node.get_logger().info(
                                f'카메라 맞춤 — 높이 {100 * planner.cam.height:.1f}cm 지평선 {planner.cam.horizon_y:.0f} '
                                f'낮은 벽={ {1: "왼쪽", -1: "오른쪽"}.get(planner.low_side, "없음") } 폭 {100 * planner.low_width:.1f}cm')
                    contacts = camera_contacts(img, mask, planner.cam) if mask.any() else None
                if fusion is not None:
                    camera_walls = fusion.update_camera(m.rows, m.width, m.height, core.px_per_cm, core.FX_PX, core.EDGE_PX)
                if last_img_t > 0:
                    fps = 0.9 * fps + 0.1 / (img_t - last_img_t)
                last_img_t = img_t
            state, lin, ang = ctrl.update(m, front_dist=front, now=now, front_lat=front_lat)
            if stabilizer is not None:
                state, lin, ang, held = stabilizer.state(state, lin, ang, new_frame)
                if held:
                    ctrl.info = f'confirming start ({stabilizer.moving_frames}/2) / {ctrl.info}'
            new_frame = False
            lidar_status = ''
            if lidar_tracker is not None:
                last_phase = lidar_tracker.phase
                if lidar_sample is None:
                    lidar_tracker.missing_scan()
                else:
                    preferred_side = {'R': 1, 'L': -1}.get(ctrl.side, 0)
                    allow_acquire = state == 'AVOID' or args.short_test_state == 'PASS' or fusion is not None
                    lidar_tracker.update(lidar_sample, preferred_side, allow_acquire=allow_acquire)
                    if fusion is not None and lidar_sample.received_at != last_fused_scan:
                        last_fused_scan = lidar_sample.received_at
                        fusion.predict(lidar_sample.pose)
                        lidar_walls = fusion.update_lidar(lidar_sample)
                        fusion.update_obstacle(lidar_tracker)
                        fusion.sources = 'lidar=' + (''.join(lidar_walls) or '-') + ' cam=' + (''.join(camera_walls) or '-')
                    if lidar_sample.received_at != last_lidar_record:
                        write_lidar_scan(lidar_log, lidar_sample, lidar_tracker, preferred_side, allow_acquire, state, fusion)
                        last_lidar_record = lidar_sample.received_at
                lidar_status = f' {lidar_tracker.status()}'
                if fusion is not None:
                    lidar_status += f' {fusion.status()} {fusion.sources}'
                if lidar_tracker.phase != last_phase:
                    node.get_logger().info(lidar_tracker.status())
            odom_move_cm = None
            if drive_origin is not None and odom_xy is not None:
                odom_move_cm = 100 * math.dist(drive_origin, odom_xy)
                moved_m = odom_move_cm / 100.0
            if guard is not None and lidar_sample is not None and lidar_sample.received_at != last_guard_scan:
                last_guard_scan = lidar_sample.received_at
                guard.update(lidar_sample)
                if planner is not None:
                    aisle_center.update(node.last_scan)
                    moment = time.monotonic()
                    if planner.locate(guard.points, lidar_sample.pose, aisle_center.walls(moment), aisle_center.sides(moment),
                                      aisle_center.shelf):
                        if contacts is not None:
                            planner.see(contacts, guard.points, lidar_sample.pose)
                            contacts = None
                        planned = planner.command(guard.points, lidar_sample.pose, time.monotonic())
                        guard.points = np.vstack([guard.points, planner.unseen_walls()])
                        guard.aisle, guard.aisle_width = planner.aisle, planner.width
                        if planner.moved_by_hand:
                            guard.heads = []
                        if driving and first_command_sent:
                            planner.start_rooms = []
                        elif planned[1] > 0.0:
                            # 017: 너무 가까이서 출발하면 다 비키기 전에 장애물 옆에 닿는다 (00:44 mate3, 19cm 앞에서 출발)
                            room = planner.start_room(guard.points, lidar_sample.pose)
                            if room is None:
                                planner.info += ' / checking the start'
                                planned = ('BLOCKED', 0.0, 0.0)
                            elif room < START_CLEAR_M:
                                planner.info += f' / too close to start (side gap {100 * room:.1f}cm), move the robot back'
                                planned = ('BLOCKED', 0.0, 0.0)
                    else:
                        why = planner.info or 'aisle walls not found'
                        planner.reset()
                        guard.aisle = None
                        planner.info = why
                        planned = ('BLOCKED', 0.0, 0.0)
            if (guard is not None and scan_fresh and state == 'BLOCKED' and ctrl.info == core.UNMEASURED_GAP
                    and m.obstacle):
                # 20:18 mate2: the floor ran out of the image on the open side, so the camera could not
                # measure the gap and refused to start. The camera still aims at the open floor
                # (narrow_err); the LiDAR measures the width of that free band.
                channel = guard.free_channel()
                aim = float(m.narrow_err)
                if (channel is not None and channel[0] >= ctrl.need_cm / 100.0
                        and (abs(channel[1]) < 0.03 or (channel[1] < 0.0) == (aim > 0.0))):
                    state = 'AVOID'
                    ang = float(np.clip(-ctrl.p.kp * aim, -ctrl.p.max_ang, ctrl.p.max_ang))
                    lin = ctrl.p.v_max * ctrl.p.avoid_v_scale * max(0.3, 1.0 - min(abs(aim), 1.0))
                    ctrl.target_err = aim
                    ctrl.info = (f'camera aim err={aim:+.2f}, free band from LiDAR {100 * channel[0]:.1f}cm '
                                 f'need={ctrl.need_cm:.1f}')
            if planner is not None and state != 'NO_PATH':
                # 014: 카메라 바닥 + LiDAR 위치로 만든 길만 쓴다. 정면 10cm 안은 항상 정지.
                if front is not None and front < AUTO_STOP_M:
                    state, lin, ang, ctrl.info = 'OBSTACLE', 0.0, 0.0, f'lidar {100 * front:.0f}cm ahead'
                else:
                    state, lin, ang = planned
                    ctrl.info = planner.info
                    aim_u, _ = ground_to_pixel(CAM_X_M + 0.35, planner.target - planner.offset - 0.35 * math.tan(planner.heading),
                                               m.width, m.height, planner.cam)
                    ctrl.target_err = float(np.clip(2.0 * aim_u / m.width - 1.0, -1.0, 1.0))
            state, lin, ang = pass_command(state, lin, ang, m, ctrl, args.short_test_state, odom_move_cm, lidar_tracker)
            if aisle_center is not None and planner is None:
                # 011: 카메라가 빈 길이라고 본 동안만 LiDAR로 가운데를 맞춘다.
                aisle_center.update(node.last_scan)
                passed = (state == 'PASS' and lidar_tracker is not None and lidar_tracker.cleared and not m.obstacle)
                turn = aisle_center.turn(time.monotonic(), ctrl.p.max_ang) if lin > 0.0 and (state == 'GO' or passed) else None
                if turn is not None:
                    ang = turn
                    ctrl.target_err = float(np.clip(-turn / ctrl.p.kp, -1.0, 1.0))
            camera_lin, camera_ang = lin, ang
            if guard is not None and lin > 0.0 and state not in ('OBSTACLE', 'NO_PATH', 'STALE'):
                # 008: the camera chose this command; the LiDAR only checks it (no reversing).
                checked = guard.check(lin, ang) if scan_fresh and lidar_sample is not None else None
                if checked is None:
                    now_c, worst_c = guard.last if guard.last else (float('nan'), float('nan'))
                    ctrl.info = (f'lidar guard clearance={100 * now_c:.1f}->{100 * worst_c:.1f}cm '
                                 f'need={100 * GUARD_MARGIN_M:.1f} / camera {state} lin={lin:.3f} ang={ang:+.2f}')
                    state, lin, ang = 'BLOCKED', 0.0, 0.0
                elif checked != (lin, ang):
                    lin, ang = checked
                    ctrl.info += f' / lidar guard eased lin={lin:.3f} ang={ang:+.2f}'
            if fusion is not None and state not in ('OBSTACLE', 'NO_PATH', 'STALE'):
                fused = fusion_command(fusion, lidar_tracker, ctrl.p.v_max * ctrl.p.avoid_v_scale, ctrl.p.max_ang,
                                       rear_m=args.rear_overhang_cm / 100.0 - LIDAR_X_M,
                                       robot_width_m=args.robot_width_cm / 100.0,
                                       recenter_max_rad=math.radians(args.recenter_deg),
                                       recover=args.allow_reverse)
                if fused is not None:
                    state, lin, ang, ctrl.info = fused
                    ctrl.target_err = None
                    if ctrl.info.startswith('fusion recover reverse plan') or 'no reverse plan' in ctrl.info:
                        if ctrl.info != getattr(node, 'last_recover_info', None):
                            node.last_recover_info = ctrl.info
                            node.get_logger().info(f'갇힘 탈출 — {ctrl.info}')
            waiting_for_gap = False
            if driving and args.short_test_state:
                blocker = node.drive_test_blocker(state, scan_fresh)
                if blocker:
                    reason = f'{blocker} / {ctrl.info}' if ctrl.info else blocker
                    waiting_for_gap = (first_command_sent and args.short_test_state in ('AVOID', 'PASS')
                                       and scan_fresh and state in ('BLOCKED', 'GO', 'PASS'))
                    if planner is not None:   # 잠깐 막힌 것은 서서 기다리고, 계속 막히면 끝낸다
                        halted_since = halted_since or now
                        waiting_for_gap = scan_fresh and now - halted_since < AUTO_WAIT_S
                    if waiting_for_gap:
                        node.stop()
                        if not gap_waiting:
                            node.get_logger().warn(f'주행 일시 정지 — {reason}')
                            node.save_stop_frame(img, mask, m, state, reason, None if planner is None else operator_view(
                                img, planner, guard, None if lidar_sample is None else lidar_sample.pose, 'WAITING', state, reason, 0.0))
                    else:
                        node.stop(repeat=3)
                        hold_mode, driving, was_driving = 'STOPPED', False, False
                        node.get_logger().warn(f'주행 시험 정지 — {reason}')
                        if first_command_sent or state != args.short_test_state:
                            node.save_stop_frame(img, mask, m, state, reason, None if planner is None else operator_view(
                                img, planner, guard, None if lidar_sample is None else lidar_sample.pose, 'STOPPED', state, reason, 0.0))
            if not waiting_for_gap:
                halted_since = None
            if driving and not waiting_for_gap:
                if gap_waiting:
                    node.get_logger().info('통과 폭 확인 — 저속 주행 재개')
                node.send(lin, ang)
                ctrl.last_lin = lin
                if not first_command_sent and (lin or ang):
                    first_command_sent = True
                    drive_origin = odom_xy
                    if args.short_test_state:
                        drive_start = now
                    node.get_logger().info(f'첫 속도 명령 전송 — {args.cmd_topic} lin={lin:.3f} ang={ang:+.2f}')
            else:
                ctrl.last_lin = 0.0   # 정지 중에는 '간 거리'가 늘지 않게
            if planner is not None:
                moving = driving and not waiting_for_gap
                planner.note_sent(time.monotonic(), lin if moving else 0.0, ang if moving else 0.0)
            gap_waiting = waiting_for_gap

            mode = 'WAITING' if waiting_for_gap else ('DRIVING' if driving else (hold_mode or 'PAUSED'))
            front_txt = 'off' if args.no_scan else ('--' if front is None else f'{front:.2f}m')
            gaps = 'gaps=--'
            if m.obstacle and m.gap_widths_valid:
                gaps = f'left={m.gap_left_cm:.1f}cm right={m.gap_right_cm:.1f}cm'
            displacement = '--'
            if odom_move_cm is not None:
                displacement = f'{odom_move_cm:.1f}cm'
            center_status = '' if aisle_center is None else f' {aisle_center.status(now)}'
            status = (f'{mode} {state}{center_status} floor={seg.best_score:.2f}{"" if seg.relaxed_conf is None else "+open"} shadow={shadow_holes}{"+wall" if wall_shadow else ""}{lidar_status}{map_note}{"" if stabilizer is None else " " + stabilizer.status()} err={m.err:+.2f} lin={lin:.3f} ang={ang:+.2f} '
                      f'{gaps} front={front_txt} odom_move={displacement} '
                      f'infer={seg.last_ms:.0f}ms fps={fps:.1f} {ctrl.info}')
            node.status(status)
            last_state = state
            if args.graph_pass:
                ready = (scan_fresh and not driving and lin > 0.0 and state in ('GO', 'AVOID', 'PASS') and node.smoother_ready())
                node.publish_state(mode, ready=ready, state=state, obstacle=planner.passing, lin=round(lin, 3), moved=round(moved_m, 3),
                                   width=None if planner.width is None else round(planner.width, 3),
                                   offset=round(planner.offset, 3), heading=round(math.degrees(planner.heading), 1),
                                   why='' if lin > 0.0 else stop_reason(f'{state} {ctrl.info}', planner.lidar_gap), info=ctrl.info)

            if now - last_log > (1.0 if planner is not None and driving else 5.0):
                last_log = now
                node.get_logger().info(status)
            if node.want_debug() and now - last_dbg > 1.0 / args.debug_hz:
                last_dbg = now
                if planner is not None:
                    why = ctrl.info if scan_fresh else 'fresh LiDAR scan unavailable'
                    shown = state if scan_fresh else 'BLOCKED'
                    if scan_fresh and not driving and lin > 0.0 and not node.smoother_ready():
                        shown, why = 'BLOCKED', 'Nav2 velocity_smoother input unavailable'      # 023: Enter를 눌러도 못 가면 파랑이 아니다
                    node.debug(operator_view(img, planner, guard, None if lidar_sample is None else lidar_sample.pose,
                                             mode, shown, why, lin if shown == state else 0.0))
                else:
                    vis, _ = core.draw_overlay(img, mask, m, state if driving and not waiting_for_gap else 'PAUSED', lin, ang,
                                               [f'mode={mode} judge={state}{lidar_status}',
                                                f'front={front_txt} infer={seg.last_ms:.0f}ms fps={fps:.1f}'],
                                               info=ctrl.info, show_samples=True, target_err=ctrl.target_err)
                    draw_aim(vis, m, ctrl, camera_lin, camera_ang, guard)
                    node.debug(vis)
            time.sleep(0.02)
    except KeyboardInterrupt:
        pass
    finally:
        print('정지 명령 전송 후 종료')
        if not args.short_test_state or was_driving:
            node.stop(repeat=10)
        stop_flag.set()
        if lidar_log is not None:
            lidar_log.close()
        if camera_thread is not None:
            camera_thread.join()
        executor.shutdown()
        spin_thread.join()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
