#!/usr/bin/env python3
"""
Pinky Pro 학습 데이터 수집 노드
- /camera/image_raw/compressed 를 구독해서 일정 간격으로 jpg 저장
- 키보드 텔레옵으로 로봇을 몰면서 실행해 두면 됨

사용법:
  python3 capture_images.py --out ~/dataset/raw --interval 0.5
"""
import argparse
import os
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image


class ImageCapture(Node):
    def __init__(self, out_dir, interval, topic, raw=False):
        super().__init__('image_capture')
        self.out_dir = os.path.expanduser(out_dir)
        os.makedirs(self.out_dir, exist_ok=True)
        self.interval = interval
        self.last_save = 0.0
        self.count = len([f for f in os.listdir(self.out_dir) if f.endswith('.jpg')])
        self.topic = topic
        self.received = 0
        self.raw = raw
        msg_type = Image if raw else CompressedImage
        self.create_subscription(msg_type, topic, self.cb, qos_profile_sensor_data)
        self.create_timer(3.0, self.check_alive)
        self.get_logger().info(f'저장 위치: {self.out_dir} / 간격: {interval}s / 기존 {self.count}장')
        self.get_logger().info(f'ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID", "(없음=0)")}, 구독: {topic}')

    def check_alive(self):
        if self.received == 0:
            pubs = self.count_publishers(self.topic)
            self.get_logger().warn(
                f'아직 이미지 수신 없음 (퍼블리셔 {pubs}개 보임). '
                '0개면 ROS_DOMAIN_ID/네트워크 문제, 1개 이상이면 QoS/수신 문제')

    def cb(self, msg):
        self.received += 1
        if self.received == 1:
            fmt = msg.encoding if self.raw else msg.format
            self.get_logger().info(f'첫 이미지 수신! format={fmt}')
        now = time.time()
        if now - self.last_save < self.interval:
            return
        img = self.raw_to_bgr(msg) if self.raw else \
            cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            self.get_logger().warn('이미지 디코딩 실패')
            return
        path = os.path.join(self.out_dir, f'img_{self.count:05d}.jpg')
        cv2.imwrite(path, img)
        self.count += 1
        self.last_save = now
        if self.count == 1 or self.count % 20 == 0:
            self.get_logger().info(f'{self.count}장 저장됨 ({img.shape[1]}x{img.shape[0]})')


    @staticmethod
    def raw_to_bgr(msg):
        buf = np.frombuffer(msg.data, np.uint8)
        enc = msg.encoding.lower()
        if enc in ('bgr8', 'rgb8'):
            img = buf.reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
            return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if enc == 'rgb8' else img.copy()
        if enc in ('yuyv', 'yuv422_yuy2'):
            img = buf.reshape(msg.height, msg.width, 2)
            return cv2.cvtColor(img, cv2.COLOR_YUV2BGR_YUYV)
        if enc == 'mono8':
            return cv2.cvtColor(buf.reshape(msg.height, msg.width), cv2.COLOR_GRAY2BGR)
        return None


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--out', default='~/dataset/raw')
    p.add_argument('--interval', type=float, default=0.5, help='저장 간격(초)')
    p.add_argument('--topic', default='/camera/image_raw/compressed')
    p.add_argument('--raw', action='store_true', help='sensor_msgs/Image(비압축) 토픽 구독')
    args = p.parse_args()

    rclpy.init()
    node = ImageCapture(args.out, args.interval, args.topic, args.raw)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.get_logger().info(f'종료: 총 {node.count}장')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
