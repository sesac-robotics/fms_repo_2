#!/usr/bin/env python3
"""
선반 인식 실시간 확인 + 정확도 측정 (로봇은 움직이지 않음)

    python3 sdock_live.py                    # 후면 주차 (라이다 0° = 로봇 뒤)

화면: 아래 초록 삼각형 = 라이다, 위쪽 = 로봇 뒤.
  노란 선 = 선반 앞면, 빨간 원 = 꼭지점 2개, 파란 선 = 선반 중심축, 청록 = 선반 몸체(깊이)
키:
  m      : 다음 30프레임 평균/흔들림 → 화면 출력 + sdock_meas.csv 에 한 줄 (줄자로 잰 실제 값과 비교용)
  q, ESC : 종료
"""
import argparse
import csv
import math
import os
import time
from collections import deque

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from sdock_core import ShelfParams, detect_shelf
from sdock_offline import draw


class SLive(Node):
    def __init__(self, args):
        super().__init__('sdock_live')
        self.args = args
        self.p = ShelfParams(angle_offset_deg=args.offset, width=args.width / 100, depth=args.depth / 100,
                    open_front=args.front == 'open', side_t=args.side_t / 100)
        self.create_subscription(LaserScan, args.topic, self.cb, qos_profile_sensor_data)
        self.hist = deque(maxlen=max(1, args.stack))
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
        rng = np.asarray(msg.ranges, dtype=np.float64)
        self.hist.append(np.where(np.isfinite(rng), rng, np.inf))
        rng = np.min(np.stack(self.hist), axis=0)       # 최근 N개 스캔 겹침 (로봇 정지 상태 전제)
        res, segs = detect_shelf(rng, msg.angle_min, msg.angle_increment, self.p)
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
            print(f'  [{self.meas_label}] 선반 인식 0/{n}')
            return
        d = np.array([r.dist for r in ok]) * 100
        l = np.array([r.lateral for r in ok]) * 100
        y = np.degrees([r.yaw_err for r in ok])
        w = np.array([r.width for r in ok]) * 100
        print(f'  [{self.meas_label}] 인식 {len(ok)}/{n}  dist {d.mean():.2f}±{d.std():.2f}cm  '
              f'lat {l.mean():+.2f}±{l.std():.2f}cm  yaw {y.mean():+.2f}±{y.std():.2f}°  폭 {w.mean():.1f}cm')
        new = not os.path.exists(self.args.meas_csv)
        with open(self.args.meas_csv, 'a', newline='') as f:
            wr = csv.writer(f)
            if new:
                wr.writerow(['time', 'label', 'det', 'n', 'dist_cm', 'dist_std', 'lat_cm', 'lat_std',
                             'yaw_deg', 'yaw_std', 'width_cm', 'true_dist_cm', 'true_lat_cm', 'true_yaw_deg'])
            wr.writerow([time.strftime('%H:%M:%S'), self.meas_label, len(ok), n,
                         f'{d.mean():.2f}', f'{d.std():.2f}', f'{l.mean():.2f}', f'{l.std():.2f}',
                         f'{y.mean():.2f}', f'{y.std():.2f}', f'{w.mean():.2f}', '', '', ''])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--topic', default='/scan')
    ap.add_argument('--offset', type=float, default=0.0)
    ap.add_argument('--width', type=float, default=30.0, help='선반 폭 cm')
    ap.add_argument('--depth', type=float, default=15.0,
                    help='선반 깊이 cm. 열린 선반은 옆판 앞 모서리 → 뒤판 안쪽 면까지')
    ap.add_argument('--front', choices=['open', 'closed'], default='open',
                    help='open = 라이다 높이에 앞판 없는 열린 선반(뒤판+옆판으로 인식), closed = 앞면이 막힌 선반')
    ap.add_argument('--side-t', type=float, default=1.0, help='열린 선반 옆판 두께 cm')
    ap.add_argument('--stack', type=int, default=5, help='겹칠 스캔 수 (로봇을 옮긴 뒤 0.5초쯤 기다렸다 m)')
    ap.add_argument('--view', type=float, default=1.0)
    ap.add_argument('--meas-csv', default='sdock_meas.csv')
    args = ap.parse_args()

    rclpy.init()
    node = SLive(args)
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
            cv2.imshow('sdock_live', img)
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
                print(f'  dist {r.dist * 100:6.1f}cm  lat {r.lateral * 100:+6.1f}cm  yaw {math.degrees(r.yaw_err):+6.1f}°  '
                      f'폭 {r.width * 100:5.1f}cm  {r.corner_src}  {node.ms:4.1f}ms')
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
