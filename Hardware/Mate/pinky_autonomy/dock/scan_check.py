#!/usr/bin/env python3
"""
1단계: 라이다 원시 데이터 확인 (로봇은 움직이지 않음)

PC에서 실행:
    export ROS_DOMAIN_ID=97
    python3 scan_check.py
    python3 scan_check.py --yaw-offset 180    # 라이다 0도가 뒤쪽일 때 화면 보정

화면: 위쪽 = 라이다 +x(0도), 왼쪽 = +y(+90도). 격자 10cm, 원 30/50/80cm.
키:
    3 / 5 / 8 : 지금부터 N프레임을 d30 / d50 / d80 이름으로 CSV 저장
    s         : 같은 방식으로 'scan' 이름으로 저장
    q, ESC    : 종료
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


def wrap_deg(d):
    return (d + 180.0) % 360.0 - 180.0


class ScanCheck(Node):
    def __init__(self, args):
        super().__init__('scan_check')
        self.args = args
        self.create_subscription(LaserScan, args.topic, self.cb, qos_profile_sensor_data)
        self.msg = None
        self.meta_printed = False
        self.stamps = []
        self.save_left = 0
        self.save_label = ''
        self.save_rows = []
        self.save_frame = 0

    def cb(self, msg):
        now = time.time()
        self.stamps.append(now)
        self.stamps = [t for t in self.stamps if now - t < 2.0]
        self.msg = msg

        if not self.meta_printed:
            self.meta_printed = True
            n = len(msg.ranges)
            print('=' * 60)
            print('[라이다 정보]')
            print(f'  frame_id        : {msg.header.frame_id}')
            print(f'  angle_min/max   : {math.degrees(msg.angle_min):.1f}° / {math.degrees(msg.angle_max):.1f}°')
            print(f'  angle_increment : {math.degrees(msg.angle_increment):.3f}°  (점 {n}개)')
            print(f'  range_min/max   : {msg.range_min:.3f} m / {msg.range_max:.2f} m')
            print(f'  scan_time       : {msg.scan_time:.4f} s')
            print(f'  intensities     : {"있음" if len(msg.intensities) == n else "없음"}')
            print('=' * 60)

        if self.save_left > 0:
            n = len(msg.ranges)
            has_int = len(msg.intensities) == n
            for i, r in enumerate(msg.ranges):
                a = math.degrees(msg.angle_min + i * msg.angle_increment)
                inten = msg.intensities[i] if has_int else ''
                self.save_rows.append([self.save_frame, f'{a:.3f}', f'{r:.4f}', inten])
            self.save_frame += 1
            self.save_left -= 1
            if self.save_left == 0:
                self.write_csv()

    def start_save(self, label):
        if self.save_left > 0:
            print('  (이미 저장 중입니다)')
            return
        self.save_label = label
        self.save_rows = []
        self.save_frame = 0
        self.save_left = self.args.save_frames
        print(f'  [{label}] {self.args.save_frames}프레임 저장 시작... 로봇을 건드리지 마세요')

    def write_csv(self):
        os.makedirs(self.args.out_dir, exist_ok=True)
        name = time.strftime(f'{self.save_label}_%Y%m%d_%H%M%S.csv')
        path = os.path.join(self.args.out_dir, name)
        with open(path, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['frame', 'angle_deg', 'range_m', 'intensity'])
            w.writerows(self.save_rows)
        print(f'  저장 완료: {path}')

    def hz(self):
        if len(self.stamps) < 2:
            return 0.0
        return (len(self.stamps) - 1) / (self.stamps[-1] - self.stamps[0])


def draw(node, args):
    S = args.size
    scale = (S / 2) / args.view  # px per m
    cx, cy = S // 2, S // 2
    img = np.zeros((S, S, 3), np.uint8)

    def to_px(x, y):
        return int(cx - y * scale), int(cy - x * scale)

    # 격자 10cm
    g = 0.1
    k = int(args.view / g) + 1
    for i in range(-k, k + 1):
        c = (60, 60, 60) if i != 0 else (110, 110, 110)
        p = int(i * g * scale)
        cv2.line(img, (cx + p, 0), (cx + p, S), c, 1)
        cv2.line(img, (0, cy + p), (S, cy + p), c, 1)
    for rr in (0.3, 0.5, 0.8):
        cv2.circle(img, (cx, cy), int(rr * scale), (120, 90, 40), 1)
        cv2.putText(img, f'{int(rr * 100)}cm', (cx + 3, cy - int(rr * scale) - 3),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (160, 120, 60), 1)
    # 정면 ±45도 관심 영역
    for s in (-1, 1):
        a = math.radians(45 * s)
        cv2.line(img, (cx, cy), to_px(args.roi_max * math.cos(a), args.roi_max * math.sin(a)),
                 (0, 160, 160), 1)
    # 로봇(라이다) 위치: 위쪽을 향한 삼각형
    tri = np.array([to_px(0.04, 0), to_px(-0.02, 0.025), to_px(-0.02, -0.025)], np.int32)
    cv2.fillPoly(img, [tri], (0, 200, 0))

    msg = node.msg
    lines = []
    if msg is not None:
        r = np.asarray(msg.ranges, dtype=np.float64)
        a = msg.angle_min + np.arange(len(r)) * msg.angle_increment + math.radians(args.yaw_offset)
        valid = np.isfinite(r) & (r > msg.range_min) & (r < msg.range_max)
        x = r * np.cos(a)
        y = r * np.sin(a)
        for xi, yi in zip(x[valid], y[valid]):
            if abs(xi) < args.view and abs(yi) < args.view:
                cv2.circle(img, to_px(xi, yi), 2, (255, 255, 255), -1)

        a_deg = np.degrees(a)
        a_wrap = (a_deg + 180.0) % 360.0 - 180.0
        roi = valid & (np.abs(a_wrap) < 45.0) & (r < args.roi_max)

        lines.append(f'Hz {node.hz():.1f}  valid {int(valid.sum())}/{len(r)}')
        lines.append(f'front ROI(+-45deg, <{args.roi_max:.1f}m) pts: {int(roi.sum())}')
        if valid.any():
            idx = np.where(valid)[0]
            j = idx[np.argmin(r[idx])]
            cv2.circle(img, to_px(x[j], y[j]), 7, (0, 0, 255), 2)
            lines.append(f'nearest: {r[j] * 100:.1f}cm @ {wrap_deg(a_deg[j]):+.1f}deg')
        if node.save_left > 0:
            lines.append(f'SAVING [{node.save_label}] left {node.save_left}')
    else:
        lines.append(f'waiting for {args.topic} ...')
    if args.yaw_offset:
        lines.append(f'yaw_offset {args.yaw_offset:+.1f}deg')

    for i, t in enumerate(lines):
        cv2.putText(img, t, (10, 22 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 1)
    return img


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--topic', default='/scan')
    p.add_argument('--yaw-offset', type=float, default=0.0, help='화면 표시용 각도 보정(도)')
    p.add_argument('--view', type=float, default=1.0, help='화면 반경(m)')
    p.add_argument('--size', type=int, default=800)
    p.add_argument('--roi-max', type=float, default=1.0)
    p.add_argument('--save-frames', type=int, default=30)
    p.add_argument('--out-dir', default='scans')
    args = p.parse_args()

    rclpy.init()
    node = ScanCheck(args)
    last_print = 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            img = draw(node, args)
            cv2.imshow('scan_check', img)
            key = cv2.waitKey(20) & 0xFF
            if key in (ord('q'), 27):
                break
            elif key == ord('3'):
                node.start_save('d30')
            elif key == ord('5'):
                node.start_save('d50')
            elif key == ord('8'):
                node.start_save('d80')
            elif key == ord('s'):
                node.start_save('scan')

            now = time.time()
            if node.msg is not None and now - last_print > 1.0:
                last_print = now
                m = node.msg
                r = np.asarray(m.ranges, dtype=np.float64)
                a = np.degrees(m.angle_min + np.arange(len(r)) * m.angle_increment) + args.yaw_offset
                valid = np.isfinite(r) & (r > m.range_min) & (r < m.range_max)
                if valid.any():
                    idx = np.where(valid)[0]
                    j = idx[np.argmin(r[idx])]
                    print(f'  nearest {r[j] * 100:6.1f} cm @ {wrap_deg(a[j]):+7.1f}°   Hz {node.hz():4.1f}')
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
