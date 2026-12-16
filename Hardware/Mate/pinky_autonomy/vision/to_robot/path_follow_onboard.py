#!/usr/bin/env python3
"""
[로봇(Pinky Pro)에서 실행] 좁은 길 주행 — 온보드 추론 버전 (화면 없음)
  카메라 → 180도 회전 → YOLO seg(ONNX) → 통로 중심 오차 → PD 제어 → /cmd_vel

PC 버전(path_follow_node.py)과 판단 로직은 같음 (path_follow_core.py 공유).
다른 점:
  - PyTorch 대신 onnxruntime (메모리 절약)
  - 화면 대신 디버그 영상을 토픽으로 송출 → PC에서 pc_monitor.py 로 보기
  - 주행 허가는 PC의 '하트비트'로: /path_follow/enable (Bool) 을 계속 받아야 주행.
    1초 이상 안 오면 정지 → PC가 꺼지거나 와이파이가 끊기면 로봇이 멈춤

토픽:
  구독  /camera/image_raw, /scan, /path_follow/enable (std_msgs/Bool)
  발행  /cmd_vel, /path_follow/debug/compressed (볼 사람이 있을 때만), /path_follow/status (String)

12-16 (won5 onboard_025 에서 장점만 가져옴, 모두 옵션으로 끌 수 있음):
  - 코어: won5 path_follow_core (옵션 끄면 v3-r3 과 같은 판단 — offline_compare.py 로 확인)
  - 화면 윗부분 가리고 추론 (floor_view, --hide-top 0.40) · 마스크 정리 (clean_floor_mask) · 그림자 구멍 메우기 (shadow_fill)
  - 판단 안정화 (camera_stability: 갈라진 줄 2개 이상 · 2프레임 연속이어야 장애물, 출발은 2프레임 확인)
  - --lidar-guard: 카메라가 정한 (lin, ang)을 0.6초 굴려 차체(바구니 포함) 외곽이 라이다 점과 1cm 안이면 거부·완화.
    서 있는 로봇은 라이다 머리만 보여도 11x36cm 상자로 봄. 오도메트리(--odom-topic) 필요
  - --avoid-planner: won5 aisle_drive 로 비켜 가기 (빈 길 가운데 → 장애물 옆 빈 틈 가운데 → 다 지나면 가운데 복귀).
    라이다가 벽·장애물·통과를 재고 카메라는 바닥만 봄. --lidar-guard 필요. 통로 폭 24~45cm 용 (22.5cm 좁은 길 아님)
    끝나면 스스로 섬: 장애물을 지나 가운데로 오면 상태 DONE, --avoid-max-m 를 가면 LIMIT (하트비트 껐다 켜야 다시)
    ※ 카메라 투영(aisle_drive.CAMERA)은 won5 카메라 값. 우리 picamera 에서 확인 전에는 --no-camera-contacts 로
      카메라 장애물(라이다에 안 보이는 낮은 물체)을 끄고 라이다만으로 비켜 가기를 권장

사용법 (로봇 터미널):
  python3 path_follow_onboard.py --model best.onnx
  python3 path_follow_onboard.py --model best.onnx --v-max 0.1 --max-time 6
  mate4 (12-09): --cmd-topic /mate4/cmd_vel --scan-topic /mate4/scan (--topic 은 카메라 토픽 이름에 맞춤)
  라이다 거부 (12-16): ... --scan-front-deg 180 --lidar-guard --odom-topic /mate4/odom

※ 시작 직후는 항상 정지 상태. PC에서 pc_monitor.py 를 켜고 Space로 주행.
"""
import argparse
import math
import signal
import threading
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image, LaserScan
from std_msgs.msg import Bool, String

import path_follow_core as core
from onnx_seg import OnnxSeg
from camera_stability import CameraStabilizer
from floor_view import infer_floor
from shadow_fill import fill_shadow_holes
from lidar_guard import GUARD_MARGIN_M, LidarGuard
from lidar_pass_tracker import ScanSample
from nav_msgs.msg import Odometry
from aisle_center import AisleCenter
from aisle_drive import WALL_SKIN_M, AisleDrive, camera_contacts
from wall_shadow import drop_wall_shadow

OPEN_AISLE_CONF = 0.70   # won5: 라이다가 앞이 열린 통로라고 하면 conf 를 못 넘어도 이 점수까지 바닥으로 인정
AUTO_STOP_M = 0.10       # won5: 비켜 가기 중 라이다 정면 띠 점이 이 안이면 정지 (라이다→앞범퍼 7.2cm)
DONE_CLEAR_AHEAD_M = 0.60   # DONE 은 통로 안 앞 이 거리까지 라이다 점이 없을 때만


def aisle_clear_ahead(planner, points, ahead_m=DONE_CLEAR_AHEAD_M):
    """통로(벽 안쪽) 앞 ahead_m 안에 라이다 점이 없으면 True. 통로를 못 잡았으면 False.
    won5 플래너는 장애물이 가까워 틈이 없으면 짧은 시야(26cm)로 'GO ... end ahead' 를 내고 조금 다가가는데,
    그것을 '지나서 가운데 옴'으로 보지 않게 따로 확인한다 (12-16 시험 7)."""
    if planner.aisle is None or planner.width is None or points is None or not len(points):
        return planner.aisle is not None
    a = planner._without_back_wall(planner._to_aisle(points))
    body = a[(np.abs(a[:, 1]) < planner.width / 2.0 - WALL_SKIN_M) & (a[:, 0] > 0.0) & (a[:, 0] < ahead_m)]
    return not len(body)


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
        self.enable_t = 0.0  # 마지막으로 enable=True 받은 시각
        self.odom_pose, self.odom_t, self.odom_stamp = None, 0.0, 0.0
        self.lidar_sample = None   # lidar_guard 용: 스캔 + 그때 오도메트리 자세 (둘이 맞을 때만)
        self.last_scan = None      # aisle_center 용: 오도메트리 없이도 마지막 스캔

        self.create_subscription(Image, args.topic, self.on_image, qos_profile_sensor_data)
        if not args.no_scan:
            self.create_subscription(LaserScan, args.scan_topic, self.on_scan, qos_profile_sensor_data)
        if args.lidar_guard or args.avoid_planner:
            self.create_subscription(Odometry, args.odom_topic, self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Bool, '/path_follow/enable', self.on_enable, 10)
        self.cmd_pub = self.create_publisher(Twist, args.cmd_topic, 10)
        self.dbg_pub = self.create_publisher(CompressedImage, '/path_follow/debug/compressed',
                                             qos_profile_sensor_data)
        self.status_pub = self.create_publisher(String, '/path_follow/status', 10)

    def on_image(self, msg):
        img = raw_to_bgr(msg)
        if img is None:
            return
        img = core.rotate(img, self.args.rotate)
        with self.lock:
            self.frame, self.frame_t = img, time.monotonic()

    def on_scan(self, msg):
        """로봇 정면 띠(|옆| < robot_half_width) 안의 가장 가까운 앞 거리 (옆벽 무시)."""
        c = math.radians(self.args.scan_front_deg)
        half = math.radians(self.args.scan_half_deg)
        r = np.asarray(msg.ranges, dtype=np.float32)
        ang = msg.angle_min + np.arange(r.size) * msg.angle_increment
        rel = (ang - c + np.pi) % (2 * np.pi) - np.pi
        valid = (np.abs(rel) <= half) & np.isfinite(r) & (r > max(msg.range_min, 0.02)) & (r < msg.range_max)
        x, y = r * np.cos(rel), r * np.sin(rel)
        in_path = valid & (x > 0) & (np.abs(y) < self.args.robot_half_width)
        d, lat = None, None
        if in_path.any():
            i = int(np.argmin(np.where(in_path, x, np.inf)))
            d, lat = float(x[i]), float(y[i])   # lat + = 로봇 왼쪽
        sample = None
        if self.args.lidar_guard or self.args.avoid_planner:
            usable = np.isfinite(r) & (r > max(msg.range_min, 0.02)) & (r < msg.range_max)
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        with self.lock:
            now = time.monotonic()
            self.front_dist, self.front_lat, self.scan_t = d, lat, now
            if self.args.lidar_guard or self.args.avoid_planner:
                self.last_scan = ScanSample(now, tuple(r), msg.angle_min, msg.angle_increment,
                                            msg.range_min, msg.range_max, self.odom_pose or (0.0, 0.0, 0.0))
                # won5 와 같은 조건: 오도메트리가 0.25초 안이고 스캔 시각과 맞을 때만 (아니면 guard 가 BLOCKED)
                match = not (stamp and self.odom_stamp) or abs(stamp - self.odom_stamp) <= 0.25
                if usable.any() and self.odom_pose is not None and now - self.odom_t <= 0.25 and match:
                    sample = ScanSample(now, tuple(r), msg.angle_min, msg.angle_increment,
                                        msg.range_min, msg.range_max, self.odom_pose)
                self.lidar_sample = sample

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self.lock:
            self.odom_pose, self.odom_t = (p.x, p.y, yaw), time.monotonic()
            self.odom_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def odom(self):
        """(x, y, yaw) 또는 None (0.5초 넘으면)."""
        with self.lock:
            return self.odom_pose if self.odom_pose is not None and time.monotonic() - self.odom_t < 0.5 else None

    def scan_sample(self):
        """lidar_guard 용 (스캔, 신선한지). 1초 넘은 스캔은 None."""
        with self.lock:
            s = self.lidar_sample
            return (s, True) if s is not None and time.monotonic() - s.received_at < 1.0 else (None, False)

    def on_enable(self, msg):
        with self.lock:
            self.enable_t = time.monotonic() if msg.data else 0.0

    def snapshot(self):
        with self.lock:
            now = time.monotonic()
            f = self.frame
            fresh = now - self.scan_t < 1.0
            fd = self.front_dist if fresh else None
            fl = self.front_lat if fresh else None
            enabled = now - self.enable_t < self.args.enable_timeout
            return f, self.frame_t, fd, fl, enabled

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
        ok, buf = cv2.imencode('.jpg', cv2.resize(vis, (320, 240)), [cv2.IMWRITE_JPEG_QUALITY, 60])
        if ok:
            m = CompressedImage()
            m.format = 'jpeg'
            m.data = buf.tobytes()
            self.dbg_pub.publish(m)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--model', default='best.onnx')
    ap.add_argument('--topic', default='/camera/image_raw')
    ap.add_argument('--rotate', type=int, default=180, choices=[0, 90, 180, 270])
    ap.add_argument('--cmd-topic', default='/cmd_vel')
    ap.add_argument('--scan-topic', default='/scan', help='라이다 토픽 (mate4: /mate4/scan, 12-09)')
    ap.add_argument('--conf', type=float, default=0.7,
                    help='ONNX(320)는 벽만 보이는 장면에서 0.51~0.56이 나와 0.5면 오인 → 0.7')
    ap.add_argument('--threads', type=int, default=3, help='onnxruntime 스레드 (코어 1개는 ROS용으로 남김)')
    ap.add_argument('--v-max', type=float, default=0.06)
    ap.add_argument('--kp', type=float, default=0.8)
    ap.add_argument('--kd', type=float, default=0.15)
    ap.add_argument('--max-ang', type=float, default=0.6)
    ap.add_argument('--min-width', type=float, default=0.15)
    ap.add_argument('--stop-dist', type=float, default=0.15)
    ap.add_argument('--no-scan', action='store_true')
    ap.add_argument('--no-avoid', action='store_true', help='장애물 회피 끔 (v2 동작: 통로 가운데만 따라감)')
    ap.add_argument('--robot-width-cm', type=float, default=11.0, help='틈 판정용 로봇 폭(바퀴 포함)')
    ap.add_argument('--margin-cm', type=float, default=1.5, help='틈 판정 여유(양쪽 합). 틈 < 폭+여유 → BLOCKED')
    ap.add_argument('--corridor-cm', type=float, default=22.5, help='통로 폭(벽~벽). 벽 기준 중심 추정·틈 추정에 사용')
    ap.add_argument('--pass-extra-cm', type=float, default=25.0,
                    help='장애물이 화면에서 사라진 뒤 비켜선 채로 더 갈 거리 = 카메라→장애물 거리 + 이 값')
    ap.add_argument('--no-wall-ref', action='store_true', help='한쪽 벽 기준 중심 추정 끔 (r1 동작)')
    ap.add_argument('--no-nudge', action='store_true',
                    help='라이다 정면 띠 안 물체가 한쪽 모서리에 있어도 그냥 정지 (r2 동작)')
    ap.add_argument('--scan-front-deg', type=float, default=0.0)
    ap.add_argument('--scan-half-deg', type=float, default=60.0)
    ap.add_argument('--robot-half-width', type=float, default=0.03)
    ap.add_argument('--stale', type=float, default=0.5, help='영상이 이 시간(초) 이상 끊기면 정지')
    ap.add_argument('--enable-timeout', type=float, default=1.0, help='PC 하트비트가 이 시간 끊기면 정지')
    ap.add_argument('--max-time', type=float, default=0.0, help='주행 시작 후 N초에 자동 정지 (0=끔)')
    ap.add_argument('--debug-hz', type=float, default=5.0, help='디버그 영상 송출 주기')
    ap.add_argument('--idle-hz', type=float, default=2.0,
                    help='정지(PAUSED) 중 추론 주기 (12-09: 도킹·Nav2 중 CPU 양보 → /scan 끊김 방지). 0 = 제한 없음')
    # --- 12-16: won5 onboard_025 에서 가져온 것 ---
    ap.add_argument('--hide-top', type=float, default=0.40,
                    help='추론 전에 가릴 화면 윗부분 비율 (floor_view). 판단 줄은 0.42 아래라 영향 없음. 0 = 끔')
    ap.add_argument('--no-clean', action='store_true', help='마스크 정리(세로 틈 메우기·앞쪽 바닥 덩어리만) 끔')
    ap.add_argument('--no-shadow-fill', action='store_true', help='그림자 구멍 메우기 끔')
    ap.add_argument('--no-camera-stability', action='store_true', help='판단 안정화 끔 (프레임마다 바로 판단, 예전 동작)')
    ap.add_argument('--known-width', action='store_true',
                    help='통로 폭(--corridor-cm)으로 틈 cm 다시 맞춤. 양쪽 벽이 안 보이면 BLOCKED (22.5cm 통로 사진에서 '
                         'AVOID 25장이 BLOCKED 로 바뀜 → 기본 끔. 넓은 통로 + --lidar-guard 와 같이 쓸 것)')
    ap.add_argument('--lidar-guard', action='store_true',
                    help='카메라 명령을 라이다로 거부·완화 (차체 외곽 1cm). --odom-topic 필요')
    ap.add_argument('--odom-topic', default='/odom', help='lidar_guard 용 오도메트리 (mate4: /mate4/odom)')
    ap.add_argument('--rear-overhang-cm', type=float, default=16.0, help='라이다에서 차체 맨 뒤(바구니)까지')
    ap.add_argument('--avoid-planner', action='store_true',
                    help='won5 aisle_drive 비켜 가기 (라이다 벽·장애물 + 카메라 바닥). --lidar-guard 필요')
    ap.add_argument('--no-camera-contacts', action='store_true',
                    help='비켜 가기에서 카메라 장애물 끔 (라이다만). 카메라 투영 확인 전 권장')
    ap.add_argument('--avoid-max-m', type=float, default=1.5, help='비켜 가기 한 번에 갈 최대 거리 → 넘으면 LIMIT')
    ap.add_argument('--avoid-clear-m', type=float, default=0.30,
                    help='장애물을 못 보고 이만큼 가서 가운데면 DONE (그 사이 장애물이 치워진 경우)')
    ap.add_argument('--avoid-max-ang', type=float, default=0.2, help='비켜 가기 최대 회전 (won5 현장값 0.2)')
    ap.add_argument('--lidar-lane-conf', type=float, default=0.30,
                    help='비켜 가는 중 라이다가 빈 틈을 볼 때 바닥 점수 기준 (won5 0.30, 벽 오인이 보이면 올릴 것)')
    args = ap.parse_args()
    if args.lidar_guard and args.no_scan:
        ap.error('--lidar-guard 는 라이다가 필요 (--no-scan 과 같이 못 씀)')
    if args.avoid_planner and not args.lidar_guard:
        ap.error('--avoid-planner 는 --lidar-guard 가 필요')

    params = core.Params(v_max=args.v_max, kp=args.kp, kd=args.kd, max_ang=args.max_ang,
                         min_width=args.min_width, stop_dist=args.stop_dist,
                         avoid=not args.no_avoid, robot_width_cm=args.robot_width_cm,
                         margin_cm=args.margin_cm, pass_extra_cm=args.pass_extra_cm,
                         nudge=not args.no_nudge)
    core.CORRIDOR_CM = args.corridor_cm
    core.WALL_REF = not args.no_wall_ref
    ctrl = core.Controller(params)
    stab = None if args.no_camera_stability else CameraStabilizer()
    guard = LidarGuard(args.scan_front_deg, args.rear_overhang_cm / 100.0, args.robot_width_cm / 200.0) \
        if args.lidar_guard else None
    last_guard_scan = None
    last_frame_t = None
    aisle_center = planner = None
    if args.avoid_planner:
        aisle_center = AisleCenter(args.scan_front_deg, args.corridor_cm / 100.0)
        planner = AisleDrive(args.corridor_cm / 100.0, guard.rear, args.v_max, min(args.max_ang, args.avoid_max_ang))
    planned, contacts = ('BLOCKED', 0.0, 0.0), None
    first_cmd, drive_origin, pass_seen, last_state, finished = False, None, False, '', None
    clear_ahead = False

    print('모델 로딩...', args.model)
    seg = OnnxSeg(args.model, conf=args.conf, threads=args.threads)
    seg.ignore_top = args.hide_top
    seg.infer(np.zeros((480, 640, 3), np.uint8))  # 워밍업
    print(f'입력 {seg.iw}x{seg.ih}, 워밍업 {seg.last_ms:.0f} ms')

    rclpy.init()
    node = Onboard(args)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    stop_flag = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop_flag.set())

    was_driving = False
    drive_start = 0.0
    timed_out = False          # max-time으로 멈춘 뒤엔 PC에서 한 번 껐다 켜야 다시 주행
    last_dbg = 0.0
    last_log = 0.0
    fps, last = 0.0, time.monotonic()
    node.get_logger().info('준비 완료 — 정지 상태. PC에서 pc_monitor.py 실행 후 Space로 주행')

    try:
        while rclpy.ok() and not stop_flag.is_set():
            img, img_t, front, front_lat, enabled = node.snapshot()
            now = time.monotonic()

            if not enabled:
                timed_out = False
                finished = None
            driving = enabled and not timed_out and finished is None
            if driving and not was_driving:
                drive_start = now
                ctrl.reset()
                first_cmd, drive_origin, pass_seen, last_state = False, None, False, ''
                if planner is not None:
                    planner.reset()
                node.get_logger().info('주행 시작')
            if driving and planner is not None and first_cmd:
                pose = node.odom()
                moved = math.dist(drive_origin, pose[:2]) if (drive_origin and pose) else 0.0
                centred = (last_state == 'GO' and planner.aisle is not None and not planner.passing
                           and abs(planner.offset) < 0.015 and abs(planner.heading) < math.radians(6))
                # 지남 = 장애물이 몸 옆으로 온 PASS 를 거침. 못 봤으면 avoid-clear-m 이상 가야 함. 둘 다 앞이 비어야
                if centred and clear_ahead and (pass_seen or moved >= args.avoid_clear_m):
                    finished = 'DONE'
                elif moved >= args.avoid_max_m:
                    finished = 'LIMIT'
                if finished:     # 로봇이 스스로 섬 (PC 지연만큼 더 가지 않게)
                    driving = False
                    node.stop(repeat=3)
                    node.get_logger().info(f'비켜 가기 {finished} — {100 * moved:.0f}cm, 장애물 {"지남" if pass_seen else "못 봄"}')
            if not driving and was_driving:
                node.stop(repeat=3)
                node.get_logger().info('정지')
            if driving and args.max_time > 0 and now - drive_start > args.max_time:
                timed_out, driving = True, False
                node.stop(repeat=3)
                node.get_logger().info(f'{args.max_time:.0f}초 경과 → 자동 정지 (PC에서 Space 두 번으로 재시작)')
            was_driving = driving

            if img is None or now - img_t > args.stale:
                ctrl.reset()
                if driving:
                    node.stop()
                node.status('STALE (영상 없음)')
                time.sleep(0.05)
                continue

            new_frame = img_t != last_frame_t
            last_frame_t = img_t
            if aisle_center is not None:
                aisle_center.update(node.last_scan)
                moment = time.monotonic()
                seg.relaxed_conf = OPEN_AISLE_CONF if aisle_center.open_ahead(moment) else None
                if not driving and len(aisle_center.sides(moment)) == 1:
                    seg.relaxed_conf = OPEN_AISLE_CONF   # won5 015: 낮은 벽 (벽 밑선이 라이다 벽과 맞아야 출발)
                if planner.lidar_gap and node.scan_sample()[1]:
                    seg.relaxed_conf = args.lidar_lane_conf   # 장애물 옆에서는 벽이 가려 open_ahead 가 풀림
            mask = infer_floor(seg, img, args.hide_top) if args.hide_top > 0 else seg.infer(img)
            if not args.no_clean:
                mask = core.clean_floor_mask(mask)
            holes = 0
            if not args.no_shadow_fill:
                mask, holes = fill_shadow_holes(img, mask, args.hide_top)
            m = core.measure(mask, known_width_cm=args.corridor_cm if args.known_width else None)
            if aisle_center is not None and not args.no_shadow_fill:
                m, _ = drop_wall_shadow(img, mask, m, aisle_center, time.monotonic())
            if planner is not None and new_frame:
                moment = time.monotonic()
                if mask.any() and not driving:
                    planner.look(mask, aisle_center.walls(moment), aisle_center.sides(moment))
                if args.no_camera_contacts:
                    contacts = np.zeros((0, 2))
                else:
                    contacts = camera_contacts(img, mask, planner.cam) if mask.any() else None
            if stab is not None and new_frame:
                m = stab.measurement(m)
            state, lin, ang = ctrl.update(m, front_dist=front, now=now, front_lat=front_lat)
            if stab is not None:
                state, lin, ang, held = stab.state(state, lin, ang, new_frame)
                if held:
                    ctrl.info = f'출발 확인 중 ({stab.moving_frames}/2) / {ctrl.info}'
            guard_txt = ''
            if guard is not None:
                sample, scan_fresh = node.scan_sample()
                if sample is not None and sample.received_at != last_guard_scan:
                    last_guard_scan = sample.received_at
                    guard.update(sample)
                    if planner is not None:
                        aisle_center.update(node.last_scan)
                        moment = time.monotonic()
                        if planner.locate(guard.points, sample.pose, aisle_center.walls(moment),
                                          aisle_center.sides(moment), aisle_center.shelf):
                            if contacts is not None:
                                planner.see(contacts, guard.points, sample.pose)
                                contacts = None
                            planned = planner.command(guard.points, sample.pose, time.monotonic())
                            clear_ahead = aisle_clear_ahead(planner, guard.points)
                            guard.points = np.vstack([guard.points, planner.unseen_walls()])
                            guard.aisle, guard.aisle_width = planner.aisle, planner.width
                            if planner.moved_by_hand:
                                guard.heads = []
                            if driving and first_cmd:
                                planner.start_rooms = []
                            elif planned[1] > 0.0:
                                # won5 017: 장애물에 너무 가까이서 출발하면 다 비키기 전에 옆에 닿음
                                room = planner.start_room(guard.points, sample.pose)
                                if room is None:
                                    planner.info += ' / checking the start'
                                    planned = ('BLOCKED', 0.0, 0.0)
                                elif room < 0.005:
                                    planner.info += f' / 출발 자리가 너무 가까움 (옆 {100 * room:.1f}cm) — 뒤로 물러서야 함'
                                    planned = ('BLOCKED', 0.0, 0.0)
                        else:
                            why = planner.info or 'aisle walls not found'
                            planner.reset()
                            guard.aisle = None
                            planner.info = why
                            planned = ('BLOCKED', 0.0, 0.0)
                            clear_ahead = False
                if planner is not None and state != 'NO_PATH':
                    # 비켜 가기: 카메라 바닥 + 라이다 위치로 만든 길만 씀. 정면 10cm 안은 항상 정지
                    if front is not None and front < AUTO_STOP_M:
                        state, lin, ang, ctrl.info = 'OBSTACLE', 0.0, 0.0, f'lidar {100 * front:.0f}cm ahead'
                    elif not scan_fresh:
                        state, lin, ang, ctrl.info = 'BLOCKED', 0.0, 0.0, '비켜 가기: 스캔/오도메트리 없음'
                    else:
                        state, lin, ang = planned
                        ctrl.info = planner.info
                if lin > 0.0 and state not in ('OBSTACLE', 'NO_PATH', 'STALE'):
                    # 카메라가 고른 명령을 라이다는 검사만 (후진 없음). 스캔·오도메트리가 없으면 멈춤 (안전 쪽)
                    checked = guard.check(lin, ang) if scan_fresh else None
                    if checked is None:
                        c_now, c_worst = guard.last if (guard.last and scan_fresh) else (float('nan'), float('nan'))
                        why = (f'clearance={100 * c_now:.1f}->{100 * c_worst:.1f}cm need={100 * GUARD_MARGIN_M:.0f}'
                               if scan_fresh else '스캔/오도메트리 없음')
                        ctrl.info = f'lidar guard {why} / camera {state} lin={lin:.3f} ang={ang:+.2f}'
                        state, lin, ang = 'BLOCKED', 0.0, 0.0
                    elif checked != (lin, ang):
                        lin, ang = checked
                        ctrl.info += f' / lidar guard eased lin={lin:.3f} ang={ang:+.2f}'
                if guard.last is not None:
                    guard_txt = f' guard={100 * guard.last[1]:.1f}cm'
            if driving:
                node.send(lin, ang)
                if not first_cmd and (lin or ang):
                    first_cmd = True
                    pose = node.odom()
                    drive_origin = pose[:2] if pose else None
            else:
                ctrl.last_lin = 0.0   # 정지 중에는 '간 거리'가 늘지 않게
            if planner is not None:
                planner.note_sent(time.monotonic(), lin if driving else 0.0, ang if driving else 0.0)
            last_state = state
            if planner is not None and driving and state == 'PASS':
                pass_seen = True

            dt = now - last
            last = now
            fps = 0.9 * fps + 0.1 * (1.0 / dt) if dt > 0 else fps
            mode = 'DRIVING' if driving else (finished or ('TIMEOUT' if timed_out else 'PAUSED'))
            front_txt = 'off' if args.no_scan else ('--' if front is None else f'{front:.2f}m')
            node.status(f'{mode} {state} err={m.err:+.2f} lin={lin:.3f} ang={ang:+.2f} '
                        f'front={front_txt} infer={seg.last_ms:.0f}ms fps={fps:.1f} floor={seg.best_score:.2f} '
                        f'shadow={holes}{guard_txt}{"" if stab is None else " " + stab.status()}'
                        f'{"" if planner is None else f" avoid={int(pass_seen)}{int(planner.passing)} off={100 * planner.offset:+.1f}cm"}'
                        f' {ctrl.info}')

            if node.want_debug() and now - last_dbg > 1.0 / args.debug_hz:
                last_dbg = now
                vis, _ = core.draw_overlay(img, mask, m, state if driving else 'PAUSED', lin, ang,
                                           [f'mode={mode} judge={state}',
                                            f'front={front_txt} infer={seg.last_ms:.0f}ms fps={fps:.1f}'],
                                           info=ctrl.info)
                node.debug(vis)
            if now - last_log > 5.0:
                last_log = now
                node.get_logger().info(f'{mode} {state} infer={seg.last_ms:.0f}ms fps={fps:.1f} {ctrl.info}')
            if not driving and args.idle_hz > 0:
                # 정지 중엔 천천히 (상태는 계속 보냄 → 오케스트레이터 연결 확인 OK). enable 이 오면 다음 바퀴부터 전속
                t_end = now + 1.0 / args.idle_hz
                while time.monotonic() < t_end and not stop_flag.is_set() and not node.snapshot()[4]:
                    time.sleep(0.02)
    except KeyboardInterrupt:
        pass
    finally:
        print('정지 명령 전송 후 종료')
        node.stop(repeat=10)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
