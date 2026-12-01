#!/usr/bin/env python3
"""
[PC에서 실행] 로봇 온보드 주행(path_follow_onboard.py) 보기 + 주행 허가

  [Space] 주행 시작/정지   [q/Esc] 종료(정지)
  주행 중에는 /path_follow/enable=True 를 초당 5번 보냄 (하트비트)
  → 이 창을 닫거나 PC/와이파이가 끊기면 1초 안에 로봇이 스스로 멈춤

사용법 (~/pinky_pro/vision 에서):
  python3 pc_monitor.py
  python3 pc_monitor.py --record      # 화면을 runs/drive/onboard_날짜시간.mp4 로 저장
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
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Bool, String


class Monitor(Node):
    def __init__(self):
        super().__init__('path_follow_monitor')
        self.lock = threading.Lock()
        self.img, self.img_t = None, 0.0
        self.status, self.status_t = '', 0.0
        self.create_subscription(CompressedImage, '/path_follow/debug/compressed', self.on_img,
                                 qos_profile_sensor_data)
        self.create_subscription(String, '/path_follow/status', self.on_status, 10)
        self.pub = self.create_publisher(Bool, '/path_follow/enable', 10)

    def on_img(self, msg):
        img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        with self.lock:
            self.img, self.img_t = img, time.monotonic()

    def on_status(self, msg):
        with self.lock:
            self.status, self.status_t = msg.data, time.monotonic()

    def get(self):
        with self.lock:
            return self.img, self.img_t, self.status, self.status_t

    def enable(self, on):
        self.pub.publish(Bool(data=on))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--record', action='store_true')
    args = ap.parse_args()

    rclpy.init()
    node = Monitor()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    writer = None
    if args.record:
        os.makedirs('runs/drive', exist_ok=True)
        path = os.path.join('runs/drive', 'onboard_' + time.strftime('%Y%m%d_%H%M%S') + '.mp4')
        writer = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*'mp4v'), 5, (640, 520))
        print('녹화:', path)

    driving = False
    last_hb = 0.0
    win = 'pinky onboard monitor'
    cv2.namedWindow(win)
    print('[Space] 주행 시작/정지   [q/Esc] 종료')
    try:
        while rclpy.ok():
            now = time.monotonic()
            if driving and now - last_hb > 0.2:
                node.enable(True)
                last_hb = now

            img, img_t, status, status_t = node.get()
            view = np.zeros((480, 640, 3), np.uint8) if img is None else cv2.resize(img, (640, 480))
            if img is None or now - img_t > 1.0:
                cv2.putText(view, 'no debug image from robot', (120, 240),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
            bar = np.zeros((40, 640, 3), np.uint8)
            st = status if now - status_t < 1.0 else '(no status - is path_follow_onboard.py running?)'
            color = (0, 200, 0) if driving else (0, 200, 255)
            cv2.putText(bar, ('[DRIVE] ' if driving else '[PAUSE] ') + st[:70], (8, 26),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)
            frame = np.vstack([view, bar])
            cv2.imshow(win, frame)
            if writer is not None:
                writer.write(frame)

            key = cv2.waitKey(30) & 0xFF
            if key in (ord('q'), 27):
                break
            if key == ord(' '):
                driving = not driving
                node.enable(driving)
                last_hb = now
                print('주행 허가' if driving else '정지')
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(5):
            node.enable(False)
            time.sleep(0.02)
        if writer is not None:
            writer.release()
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
