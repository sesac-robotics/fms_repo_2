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

사용법 (로봇 터미널):
  python3 path_follow_onboard.py --model best.onnx
  python3 path_follow_onboard.py --model best.onnx --v-max 0.1 --max-time 6
  mate4 (12-09): --cmd-topic /mate4/cmd_vel --scan-topic /mate4/scan (--topic 은 카메라 토픽 이름에 맞춤)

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

        self.create_subscription(Image, args.topic, self.on_image, qos_profile_sensor_data)
        if not args.no_scan:
            self.create_subscription(LaserScan, args.scan_topic, self.on_scan, qos_profile_sensor_data)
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
        with self.lock:
            self.front_dist, self.front_lat, self.scan_t = d, lat, time.monotonic()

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
    args = ap.parse_args()

    params = core.Params(v_max=args.v_max, kp=args.kp, kd=args.kd, max_ang=args.max_ang,
                         min_width=args.min_width, stop_dist=args.stop_dist,
                         avoid=not args.no_avoid, robot_width_cm=args.robot_width_cm,
                         margin_cm=args.margin_cm, pass_extra_cm=args.pass_extra_cm,
                         nudge=not args.no_nudge)
    core.CORRIDOR_CM = args.corridor_cm
    core.WALL_REF = not args.no_wall_ref
    ctrl = core.Controller(params)

    print('모델 로딩...', args.model)
    seg = OnnxSeg(args.model, conf=args.conf, threads=args.threads)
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
            driving = enabled and not timed_out
            if driving and not was_driving:
                drive_start = now
                ctrl.reset()
                node.get_logger().info('주행 시작')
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

            mask = seg.infer(img)
            m = core.measure(mask)
            state, lin, ang = ctrl.update(m, front_dist=front, now=now, front_lat=front_lat)
            if driving:
                node.send(lin, ang)
            else:
                ctrl.last_lin = 0.0   # 정지 중에는 '간 거리'가 늘지 않게

            dt = now - last
            last = now
            fps = 0.9 * fps + 0.1 * (1.0 / dt) if dt > 0 else fps
            mode = 'DRIVING' if driving else ('TIMEOUT' if timed_out else 'PAUSED')
            front_txt = 'off' if args.no_scan else ('--' if front is None else f'{front:.2f}m')
            node.status(f'{mode} {state} err={m.err:+.2f} lin={lin:.3f} ang={ang:+.2f} '
                        f'front={front_txt} infer={seg.last_ms:.0f}ms fps={fps:.1f} {ctrl.info}')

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
