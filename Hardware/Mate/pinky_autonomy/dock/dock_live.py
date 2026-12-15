#!/usr/bin/env python3
"""
도킹 대상 인식 실시간 확인 + 정확도 측정 (로봇은 움직이지 않음). 2026-11-27 vdock_live + sdock_live 병합

    python3 dock_live.py --target shelf       # 선반 (스캔 5장 겹침)
    python3 dock_live.py --target v           # V자 (겹침 없음, 예전 vdock_live 와 같음)
    python3 dock_live.py --target v --offset 180   # 정면 쪽을 볼 때

화면: 아래 초록 삼각형 = 라이다, 위쪽 = 로봇 뒤. 그림 설명은 dock_draw.py
키:
  m      : 다음 30프레임 평균/흔들림 → 화면 출력 + <대상>_meas.csv 에 한 줄 (vdock_meas.csv / sdock_meas.csv)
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

from dock_targets import TARGETS, pick_target


class Live(Node):
    def __init__(self, args, target):
        super().__init__(f'{target.prefix}_live')
        self.args = args
        self.tg = target
        self.p = target.params(args, 'live')
        self.create_subscription(LaserScan, args.topic, self.cb, qos_profile_sensor_data)
        self.hist = deque(maxlen=max(1, args.stack))
        self.last_apex = None
        self.t_ok = 0.0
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
        key = (round(float(msg.angle_min), 6), round(float(msg.angle_increment), 8))
        if key != getattr(self, 'hist_key', None):      # 시작 각·간격이 바뀐 스캔 → 지난 스캔 버림 (12-04)
            self.hist.clear()
            self.hist_key = key
        self.hist.append(np.where(np.isfinite(rng), rng, np.inf))
        n = min(len(h) for h in self.hist)              # 빔 수가 조금 다른 스캔이 섞이면 짧은 쪽에 맞춤 (12-04)
        rng = np.min(np.stack([h[:n] for h in self.hist]), axis=0)   # 최근 N개 스캔 겹침 (로봇 정지 상태 전제)
        # 추적 대상(선반·칸): 1초 안에 잡았던 자리 근처만 봄 → 손으로 천천히 밀어 칸 안에 넣어도 계속 잡힘
        # (칸 안에서는 바깥 옆판이 가려져 처음부터 새로 찾을 수 없음. 2026-12-02)
        now = time.time()
        prev = self.last_apex if (self.tg.track and self.last_apex is not None and now - self.t_ok < 1.0) else None
        res, segs = self.tg.detect(rng, msg.angle_min, msg.angle_increment, self.p, prev_apex=prev,
                                   search=self.args.search)
        if res is not None:
            self.last_apex, self.t_ok = res.apex, now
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
            print(f'  [{self.meas_label}] {self.tg.name} 인식 0/{n}')
            return
        d = np.array([r.dist for r in ok]) * 100
        l = np.array([r.lateral for r in ok]) * 100
        y = np.degrees([r.yaw_err for r in ok])
        is_v = self.tg.key in ('v', 'charger', 'park')    # V 계열 결과엔 폭이 없음 (12-07 park m01 측정 끝에 AttributeError)
        extra = '' if is_v else f'  폭 {np.mean([r.width for r in ok]) * 100:.1f}cm'
        print(f'  [{self.meas_label}] 인식 {len(ok)}/{n}  dist {d.mean():.2f}±{d.std():.2f}cm  '
              f'lat {l.mean():+.2f}±{l.std():.2f}cm  yaw {y.mean():+.2f}±{y.std():.2f}°{extra}')
        new = not os.path.exists(self.args.meas_csv)
        with open(self.args.meas_csv, 'a', newline='') as f:
            wr = csv.writer(f)
            head = ['time', 'label', 'det', 'n', 'dist_cm', 'dist_std', 'lat_cm', 'lat_std', 'yaw_deg', 'yaw_std']
            row = [time.strftime('%H:%M:%S'), self.meas_label, len(ok), n,
                   f'{d.mean():.2f}', f'{d.std():.2f}', f'{l.mean():.2f}', f'{l.std():.2f}',
                   f'{y.mean():.2f}', f'{y.std():.2f}']
            if not is_v:   # 선반: 폭 + 줄자 실측 칸 (예전 sdock_meas.csv 형식)
                head += ['width_cm', 'true_dist_cm', 'true_lat_cm', 'true_yaw_deg']
                row += [f'{np.mean([r.width for r in ok]) * 100:.2f}', '', '', '']
            if new:
                wr.writerow(head)
            wr.writerow(row)


def main(argv=None, default_target=None):
    tg = pick_target(argv, default_target)
    ap = argparse.ArgumentParser(description=f'인식 실시간 확인 — 대상: {tg.name}')
    ap.add_argument('--target', choices=list(TARGETS), default=tg.key)
    ap.add_argument('--topic', default='/scan')
    ap.add_argument('--offset', type=float, default=0.0)
    tg.add_args(ap)
    ap.add_argument('--stack', type=int, default=tg.live_stack, help='겹칠 스캔 수 (로봇을 옮긴 뒤 0.5초쯤 기다렸다 m)')
    ap.add_argument('--view', type=float, default=1.0)
    ap.add_argument('--search', choices=['rear', 'all'], default=tg.dock.get('search', 'rear'),
                    help='all = 앞·옆·뒤 360°에서 가장 가까운 대상 (추적 대상만: shelf, bay, charger, park. park 는 기본 all)')
    ap.add_argument('--meas-csv', default=f'{tg.prefix}_meas.csv')
    args = ap.parse_args(argv)

    rclpy.init()
    node = Live(args, tg)
    meas_no = 0
    last_print = 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            if node.scan is not None:
                rng, amin, inc = node.scan
                img = tg.draw(rng, amin, inc, node.res, node.segs, node.p,
                           f'det {node.n_det}/{node.n_total}  {node.ms:.1f}ms', S=700, view=args.view,
                           cy_frac=0.5 if args.search == 'all' else 0.85)
                if node.meas_left > 0:
                    cv2.putText(img, f'MEAS {node.meas_left}', (10, 110), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
            else:
                img = np.zeros((700, 700, 3), np.uint8)
                cv2.putText(img, f'waiting for {args.topic} ...', (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 1)
            cv2.imshow(f'{tg.prefix}_live', img)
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
                # V 계열(v·charger·park)은 결과에 폭·꼭지점 출처가 없음 → 열린 각 (12-07: park 에서 첫 인식 때 AttributeError)
                tail = (f'open {r.open_deg:5.1f}°' if hasattr(r, 'open_deg') else f'폭 {r.width * 100:5.1f}cm  {r.corner_src}')
                print(f'  dist {r.dist * 100:6.1f}cm  lat {r.lateral * 100:+6.1f}cm  yaw {math.degrees(r.yaw_err):+6.1f}°  '
                      f'{tail}  {node.ms:4.1f}ms')
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
