#!/usr/bin/env python3
"""
Pinky Pro 한 장씩 찍기 (미리보기 창 + 키 입력)

  [Space] 또는 [s] : 현재 화면 저장
  [q] 또는 [Esc]   : 종료

사용법:
  # 지금 카메라 노드(picamera2, 흑백 raw) 기준
  python3 snap_images.py --out ~/pinky_pro/vision/dataset/raw --topic /camera/image_raw --raw --rotate 180

  # 압축 토픽을 쓸 때
  python3 snap_images.py --out ~/pinky_pro/vision/dataset/raw --topic /camera/image_comp/compressed --rotate 180

  # 화면(GUI)이 없는 환경: 터미널에서 Enter로 저장, q+Enter로 종료
  python3 snap_images.py ... --no-gui
"""
import argparse
import os
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image

ROTATIONS = {90: cv2.ROTATE_90_CLOCKWISE, 180: cv2.ROTATE_180, 270: cv2.ROTATE_90_COUNTERCLOCKWISE}


def raw_to_bgr(msg):
    buf = np.frombuffer(msg.data, np.uint8)
    enc = msg.encoding.lower()
    if enc in ('bgr8', 'rgb8'):
        img = buf.reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if enc == 'rgb8' else img.copy()
    if enc in ('yuyv', 'yuv422_yuy2'):
        return cv2.cvtColor(buf.reshape(msg.height, msg.width, 2), cv2.COLOR_YUV2BGR_YUYV)
    if enc == 'mono8':
        img = buf.reshape(msg.height, msg.step)[:, :msg.width]
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    return None


class Snapper(Node):
    def __init__(self, topic, raw, rotate):
        super().__init__('image_snapper')
        self.raw = raw
        self.rotate = ROTATIONS.get(rotate)
        self.lock = threading.Lock()
        self.frame = None
        self.stamp = 0.0
        self.create_subscription(Image if raw else CompressedImage, topic, self.cb, qos_profile_sensor_data)
        self.get_logger().info(f'구독: {topic} (raw={raw}, rotate={rotate})')

    def cb(self, msg):
        img = raw_to_bgr(msg) if self.raw else cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return
        if self.rotate is not None:
            img = cv2.rotate(img, self.rotate)
        with self.lock:
            self.frame = img
            self.stamp = time.time()

    def latest(self):
        with self.lock:
            return (None if self.frame is None else self.frame.copy()), self.stamp


def next_index(out_dir):
    nums = [int(f[4:9]) for f in os.listdir(out_dir)
            if f.startswith('img_') and f.endswith('.jpg') and f[4:9].isdigit()]
    return max(nums) + 1 if nums else 0


def save(node, out_dir, idx):
    img, stamp = node.latest()
    if img is None:
        print('아직 이미지를 못 받았어요.')
        return idx
    if time.time() - stamp > 1.0:
        print(f'경고: 마지막 프레임이 {time.time() - stamp:.1f}초 전 것입니다 (영상 끊김?)')
    path = os.path.join(out_dir, f'img_{idx:05d}.jpg')
    cv2.imwrite(path, img)
    print(f'저장: {path}  ({img.shape[1]}x{img.shape[0]})')
    return idx + 1


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--out', default='~/pinky_pro/vision/dataset/raw')
    p.add_argument('--topic', default='/camera/image_raw')
    p.add_argument('--raw', action='store_true', help='sensor_msgs/Image(비압축) 토픽')
    p.add_argument('--rotate', type=int, default=0, choices=[0, 90, 180, 270])
    p.add_argument('--no-gui', action='store_true', help='미리보기 창 없이 터미널 Enter로 저장')
    args = p.parse_args()

    out_dir = os.path.expanduser(args.out)
    os.makedirs(out_dir, exist_ok=True)
    idx = next_index(out_dir)
    print(f'저장 위치: {out_dir} (다음 번호: {idx})')

    rclpy.init()
    node = Snapper(args.topic, args.raw, args.rotate)
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    try:
        if args.no_gui:
            print('[Enter] 저장 / [q + Enter] 종료')
            while True:
                if input().strip().lower() == 'q':
                    break
                idx = save(node, out_dir, idx)
        else:
            print('[Space/s] 저장 / [q/Esc] 종료  (미리보기 창을 클릭해서 포커스를 준 뒤 누르세요)')
            win = 'pinky snap'
            cv2.namedWindow(win)
            flash_until = 0.0
            while True:
                img, stamp = node.latest()
                if img is None:
                    view = np.zeros((480, 640, 3), np.uint8)
                    cv2.putText(view, 'waiting for image...', (150, 240),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2)
                else:
                    view = img.copy()
                    h, w = view.shape[:2]
                    cv2.line(view, (w // 2, 0), (w // 2, h), (0, 255, 255), 1)  # 화면 중앙선
                    cv2.putText(view, f'saved: {idx}', (10, 25),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                    if time.time() < flash_until:
                        cv2.rectangle(view, (0, 0), (w - 1, h - 1), (0, 255, 0), 8)
                cv2.imshow(win, view)
                key = cv2.waitKey(30) & 0xFF
                if key in (ord('q'), 27):
                    break
                if key in (ord(' '), ord('s')):
                    before = idx
                    idx = save(node, out_dir, idx)
                    if idx != before:
                        flash_until = time.time() + 0.3
            cv2.destroyAllWindows()
    except KeyboardInterrupt:
        pass
    finally:
        print(f'종료: 이 폴더에 총 {idx}장')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
