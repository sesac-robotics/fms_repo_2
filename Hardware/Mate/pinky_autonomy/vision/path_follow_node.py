#!/usr/bin/env python3
"""
Pinky Pro 좁은 길 주행 노드 (PC에서 실행)
  카메라 → 180도 회전 → YOLO seg → 통로 중심 오차 → PD 제어 → /cmd_vel

★ 시작하면 '관찰 모드(PAUSED)' — 로봇은 움직이지 않고 화면에 판단만 표시
  미리보기 창에서:
    [Space] 주행 시작 / 일시정지
    [q] 또는 [Esc] 종료 (정지 명령 보낸 뒤 종료)

사용법 (~/pinky_pro/vision 에서):
  python3 path_follow_node.py
  python3 path_follow_node.py --v-max 0.04 --kp 0.6        # 더 느리고 부드럽게
  python3 path_follow_node.py --no-scan                     # 라이다 정지 기능 끄기
  python3 path_follow_node.py --v-max 0.04 --max-time 8 --record   # 첫 주행 추천

  --max-time N : 주행 시작 후 N초 지나면 자동 일시정지 (길목 끝을 지나쳐 계속 가는 것 방지)
  --record     : 화면(오버레이)을 runs/drive/날짜시간.mp4 로 저장 → 튜닝할 때 다시 보기

안전:
  - 통로 없음 / 너무 좁음 / 전방 장애물 / 영상 끊김(0.5초) → 즉시 정지
  - 종료(q, Ctrl+C) 시 정지 명령을 여러 번 보냄
  - 만일을 위해 다른 터미널에 비상정지 명령을 준비해 두세요:
      ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{}"
  - teleop과 동시에 실행하지 마세요 (cmd_vel 충돌)
"""
import argparse
import math
import os
import threading
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image, LaserScan
from ultralytics import YOLO

import path_follow_core as core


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


class PathFollower(Node):
    def __init__(self, args):
        super().__init__('path_follower')
        self.args = args
        self.lock = threading.Lock()
        self.frame, self.frame_t = None, 0.0
        self.front_dist, self.scan_t = None, 0.0

        msg_type = CompressedImage if args.compressed else Image
        self.create_subscription(msg_type, args.topic, self.on_image, qos_profile_sensor_data)
        if not args.no_scan:
            self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.pub = self.create_publisher(Twist, args.cmd_topic, 10)
        self.get_logger().info(f'영상: {args.topic} ({"compressed" if args.compressed else "raw"}), '
                               f'회전 {args.rotate}°, cmd: {args.cmd_topic}, 라이다: {not args.no_scan}')

    def on_image(self, msg):
        if self.args.compressed:
            img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        else:
            img = raw_to_bgr(msg)
        if img is None:
            return
        img = core.rotate(img, self.args.rotate)
        with self.lock:
            self.frame, self.frame_t = img, time.monotonic()

    def on_scan(self, msg):
        """로봇 '진행 경로 상자' 안의 가장 가까운 앞쪽 거리.
        v1은 부채꼴(±15°) 최소 거리를 써서, 좁은 길에서 한쪽 벽에 붙으면
        옆벽이 부채꼴에 걸려 장애물로 오인 → 그 자리에서 영원히 정지했음.
        v2: 점을 (앞 x, 옆 y)로 바꿔, 로봇 폭(|y| < 반폭) 안에 있는 점만 장애물로 봄.
            옆벽은 |y| >= 반폭 이라 무시됨."""
        c = math.radians(self.args.scan_front_deg)
        half = math.radians(self.args.scan_half_deg)
        r = np.asarray(msg.ranges, dtype=np.float32)
        ang = msg.angle_min + np.arange(r.size) * msg.angle_increment
        rel = (ang - c + np.pi) % (2 * np.pi) - np.pi
        valid = (np.abs(rel) <= half) & np.isfinite(r) & (r > max(msg.range_min, 0.02)) & (r < msg.range_max)
        x = r * np.cos(rel)            # 앞쪽 거리
        y = r * np.sin(rel)            # 옆 거리
        in_path = valid & (x > 0) & (np.abs(y) < self.args.robot_half_width)
        d = float(x[in_path].min()) if in_path.any() else None
        with self.lock:
            self.front_dist, self.scan_t = d, time.monotonic()

    def latest(self):
        with self.lock:
            f = None if self.frame is None else self.frame.copy()
            fd = self.front_dist if time.monotonic() - self.scan_t < 1.0 else None
            return f, self.frame_t, fd

    def send(self, lin, ang):
        t = Twist()
        t.linear.x, t.angular.z = float(lin), float(ang)
        self.pub.publish(t)

    def stop(self, repeat=1):
        for _ in range(repeat):
            self.send(0.0, 0.0)
            if repeat > 1:
                time.sleep(0.02)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--model', default='runs/segment/path_v4/weights/best.pt')
    ap.add_argument('--topic', default='/camera/image_raw')
    ap.add_argument('--compressed', action='store_true', help='CompressedImage 토픽일 때')
    ap.add_argument('--rotate', type=int, default=180, choices=[0, 90, 180, 270])
    ap.add_argument('--cmd-topic', default='/cmd_vel')
    ap.add_argument('--conf', type=float, default=0.5)
    ap.add_argument('--imgsz', type=int, default=640)
    ap.add_argument('--v-max', type=float, default=0.06)
    ap.add_argument('--kp', type=float, default=0.8)
    ap.add_argument('--kd', type=float, default=0.15)
    ap.add_argument('--max-ang', type=float, default=0.6)
    ap.add_argument('--stop-dist', type=float, default=0.15)
    ap.add_argument('--no-scan', action='store_true')
    ap.add_argument('--scan-front-deg', type=float, default=0.0, help='라이다에서 로봇 정면 각도')
    ap.add_argument('--scan-half-deg', type=float, default=60.0, help='라이다에서 볼 앞쪽 범위(±도)')
    ap.add_argument('--robot-half-width', type=float, default=0.03,
                    help='정면 감시 띠의 반폭(m). 로봇 정면 ±이 폭 안의 점만 장애물로 봄 (옆벽은 카메라가 담당)')
    ap.add_argument('--stale', type=float, default=0.5, help='영상이 이 시간(초) 이상 끊기면 정지')
    ap.add_argument('--min-width', type=float, default=0.15, help='맨 아래 통로 폭 비율이 이보다 작으면 정지')
    ap.add_argument('--max-time', type=float, default=0.0, help='주행 시작 후 N초에 자동 일시정지 (0=끔)')
    ap.add_argument('--record', action='store_true', help='오버레이 화면을 mp4로 저장')
    args = ap.parse_args()

    params = core.Params(v_max=args.v_max, kp=args.kp, kd=args.kd,
                         max_ang=args.max_ang, stop_dist=args.stop_dist, min_width=args.min_width)
    ctrl = core.Controller(params)

    print('모델 로딩...', args.model)
    model = YOLO(args.model)
    model(np.zeros((480, 640, 3), np.uint8), imgsz=args.imgsz, verbose=False)  # 워밍업

    rclpy.init()
    node = PathFollower(args)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    driving = False
    drive_start = 0.0
    writer = None
    if args.record:
        os.makedirs('runs/drive', exist_ok=True)
        rec_path = os.path.join('runs/drive', time.strftime('%Y%m%d_%H%M%S') + '.mp4')
        writer = cv2.VideoWriter(rec_path, cv2.VideoWriter_fourcc(*'mp4v'), 10, (640, 480))
        print('녹화:', rec_path)
    pause_stop_until = 0.0
    fps, last = 0.0, time.monotonic()
    win = 'pinky path follow'
    cv2.namedWindow(win)
    print('[Space] 주행 시작/정지   [q/Esc] 종료   — 지금은 관찰 모드(PAUSED)')

    try:
        while rclpy.ok():
            img, img_t, front = node.latest()
            now = time.monotonic()

            if img is None or now - img_t > args.stale:
                ctrl.reset()
                if driving or now < pause_stop_until:
                    node.stop()
                view = np.zeros((480, 640, 3), np.uint8) if img is None else img
                cv2.putText(view, 'STALE / waiting for image...', (20, 240),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
                cv2.imshow(win, view)
                key = cv2.waitKey(30) & 0xFF
            else:
                res = model(img, imgsz=args.imgsz, conf=args.conf, retina_masks=True, verbose=False)[0]
                mask = core.masks_from_result(res, img.shape[:2], conf=args.conf)
                m = core.measure(mask)
                state, lin, ang = ctrl.update(m, front_dist=front, now=now)

                if driving and args.max_time > 0 and now - drive_start > args.max_time:
                    driving = False
                    pause_stop_until = now + 0.5
                    node.stop()
                    node.get_logger().info(f'{args.max_time:.0f}초 경과 → 자동 일시정지')
                if driving:
                    node.send(lin, ang)          # GO가 아니면 lin=ang=0 → 정지
                elif now < pause_stop_until:
                    node.stop()                  # 일시정지 직후 0.5초간 정지 명령 반복
                # 관찰 모드에서도 '주행했다면 보냈을' 값을 화면에 표시
                shown_state = state if driving else 'PAUSED'

                dt = now - last
                last = now
                fps = 0.9 * fps + 0.1 * (1.0 / dt) if dt > 0 else fps
                front_txt = 'off' if args.no_scan else ('--' if front is None else f'{front:.2f}m')
                t_txt = f' t={now - drive_start:.1f}s' if driving else ''
                extra = [f'mode={"DRIVING" if driving else "PAUSED (Space=start)"}{t_txt}  judge={state}',
                         f'front={front_txt}  fps={fps:.1f}']
                vis, _ = core.draw_overlay(img, mask, m, shown_state, lin, ang, extra)
                cv2.imshow(win, vis)
                if writer is not None:
                    writer.write(cv2.resize(vis, (640, 480)))
                key = cv2.waitKey(1) & 0xFF

            if key in (ord('q'), 27):
                break
            if key == ord(' '):
                driving = not driving
                ctrl.reset()
                drive_start = time.monotonic()
                if not driving:
                    pause_stop_until = time.monotonic() + 0.5
                    node.stop()
                node.get_logger().info('주행 시작' if driving else '일시정지')
    except KeyboardInterrupt:
        pass
    finally:
        print('정지 명령 전송 후 종료')
        node.stop(repeat=10)
        if writer is not None:
            writer.release()
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
