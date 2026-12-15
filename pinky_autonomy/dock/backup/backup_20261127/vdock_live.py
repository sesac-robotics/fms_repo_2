#!/usr/bin/env python3
"""
2단계(실시간): /scan 에서 V를 찾아 화면에 표시 (로봇은 움직이지 않음)

    python3 vdock_live.py                 # 후면 주차 (라이다 0° = 로봇 뒤)
    python3 vdock_live.py --offset 180    # 정면 쪽 V를 볼 때

화면: 아래 초록 삼각형 = 라이다, 위쪽 = 로봇 뒤.
  노란 선 = 찾은 V의 두 변, 빨간 원 = 꼭짓점, 파란 선 = V 중심축
키:
  m      : 다음 30프레임의 결과 평균/흔들림을 계산해 출력 + vdock_meas.csv 에 한 줄 추가 (3단계용)
  q, ESC : 종료
"""
import argparse
import csv
import math
import os
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from vdock_core import VParams, detect_v
from vdock_offline import draw


class VLive(Node):
    def __init__(self, args):
        super().__init__('vdock_live')
        self.args = args
        self.p = VParams(angle_offset_deg=args.offset)
        self.create_subscription(LaserScan, args.topic, self.cb, qos_profile_sensor_data)
        self.scan = None
        self.res = None
        self.segs = []
        self.ms = 0.0
        self.n_total = 0
        self.n_det = 0
        self.meas_left = 0
        self.meas = []
        self.meas_label = ''

    def cb(self, msg):
        t0 = time.perf_counter()
        res, segs = detect_v(msg.ranges, msg.angle_min, msg.angle_increment, self.p)
        self.ms = (time.perf_counter() - t0) * 1000
        self.scan = (list(msg.ranges), msg.angle_min, msg.angle_increment)
        self.res, self.segs = res, segs
        self.n_total += 1
        self.n_det += res is not None
        if self.meas_left > 0:
            self.meas.append(res)
            self.meas_left -= 1
            if self.meas_left == 0:
                self.finish_meas()

    def start_meas(self, label):
        if self.meas_left > 0:
            return
        self.meas = []
        self.meas_left = 30
        self.meas_label = label
        print(f'  [{label}] 측정 중... 로봇을 건드리지 마세요')

    def finish_meas(self):
        ok = [r for r in self.meas if r]
        n = len(self.meas)
        if not ok:
            print(f'  [{self.meas_label}] V 인식 0/{n}')
            return
        d = np.array([r.dist for r in ok]) * 100
        l = np.array([r.lateral for r in ok]) * 100
        y = np.degrees([r.yaw_err for r in ok])
        print(f'  [{self.meas_label}] 인식 {len(ok)}/{n}  dist {d.mean():.2f}±{d.std():.2f}cm  '
              f'lat {l.mean():+.2f}±{l.std():.2f}cm  yaw {y.mean():+.2f}±{y.std():.2f}°')
        new = not os.path.exists(self.args.meas_csv)
        with open(self.args.meas_csv, 'a', newline='') as f:
            w = csv.writer(f)
            if new:
                w.writerow(['time', 'label', 'det', 'n', 'dist_cm', 'dist_std', 'lat_cm', 'lat_std', 'yaw_deg', 'yaw_std'])
            w.writerow([time.strftime('%H:%M:%S'), self.meas_label, len(ok), n,
                        f'{d.mean():.2f}', f'{d.std():.2f}', f'{l.mean():.2f}', f'{l.std():.2f}',
                        f'{y.mean():.2f}', f'{y.std():.2f}'])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--topic', default='/scan')
    ap.add_argument('--offset', type=float, default=0.0)
    ap.add_argument('--view', type=float, default=1.0)
    ap.add_argument('--meas-csv', default='vdock_meas.csv')
    args = ap.parse_args()

    rclpy.init()
    node = VLive(args)
    meas_no = 0
    last_print = 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            if node.scan is not None:
                rng, amin, inc = node.scan
                img = draw(rng, amin, inc, node.res, node.segs, node.p,
                           f'det {node.n_det}/{node.n_total}  {node.ms:.1f}ms', S=700, view=args.view)
                if node.meas_left > 0:
                    cv2.putText(img, f'MEAS {node.meas_left}', (10, 110), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
            else:
                img = np.zeros((700, 700, 3), np.uint8)
                cv2.putText(img, f'waiting for {args.topic} ...', (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 1)
            cv2.imshow('vdock_live', img)
            key = cv2.waitKey(20) & 0xFF
            if key in (ord('q'), 27):
                break
            if key == ord('m'):
                meas_no += 1
                node.start_meas(f'm{meas_no:02d}')

            now = time.time()
            if node.res is not None and now - last_print > 1.0:
                last_print = now
                r = node.res
                print(f'  dist {r.dist * 100:6.1f}cm  lat {r.lateral * 100:+6.1f}cm  '
                      f'yaw {math.degrees(r.yaw_err):+6.1f}°  open {r.open_deg:5.1f}°  {node.ms:4.1f}ms')
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
