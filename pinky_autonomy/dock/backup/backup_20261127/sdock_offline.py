#!/usr/bin/env python3
"""
선반 인식 오프라인 시험 (scan_check.py 로 저장한 CSV 사용)

    python3 sdock_offline.py scans/shelf_*.csv            # 결과 표 + 이미지(sdock_out/)  — 기본: 열린 선반
    python3 sdock_offline.py scans/*.csv --front closed   # 앞면이 막힌 선반일 때
    python3 sdock_offline.py scans/shelf_*.csv --rotate   # 오인식 시험: 90/180/270° 돌려서 '선반 없음'이 나오는지
    python3 sdock_offline.py scans/*_20261125_*.csv       # V2 스캔 → 선반으로 오인하면 안 됨
"""
import argparse
import math
import os
import time

import cv2
import numpy as np

from sdock_core import ShelfParams, detect_shelf
from vdock_offline import load_csv


def draw(ranges, amin, inc, res, segs, p, title, S=700, view=1.0):
    """화면: 아래 초록 삼각형 = 라이다, 위쪽 = 로봇 뒤(라이다 +x). 격자 10cm."""
    scale = (S / 2) / view
    cx, cy = S // 2, int(S * 0.85)
    img = np.zeros((S, S, 3), np.uint8)

    def px(x, y):
        return int(cx - y * scale), int(cy - x * scale)

    for i in range(-10, 11):
        q = int(i * 0.1 * scale)
        cv2.line(img, (cx + q, 0), (cx + q, S), (50, 50, 50), 1)
        cv2.line(img, (0, cy + q), (S, cy + q), (50, 50, 50), 1)
    r = np.asarray(ranges, dtype=np.float64)
    a = amin + np.arange(len(r)) * inc + math.radians(p.angle_offset_deg)
    ok = np.isfinite(r) & (r > 0.05) & (r < view * 1.5)
    for x, y in zip(r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])):
        cv2.circle(img, px(x, y), 2, (200, 200, 200), -1)
    for s0, s1 in segs:
        cv2.line(img, px(*s0), px(*s1), (90, 90, 160), 1)
    cv2.fillPoly(img, [np.array([px(0.04, 0), px(-0.02, 0.025), px(-0.02, -0.025)], np.int32)], (0, 200, 0))
    if res:
        c1, c2 = res.corners
        cv2.line(img, px(*c1), px(*c2), (0, 255, 255), 2)                 # 앞면
        for c in (c1, c2):
            cv2.circle(img, px(*c), 6, (0, 0, 255), 2)                     # 꼭지점
        cv2.circle(img, px(*res.apex), 3, (0, 0, 255), -1)                 # 앞면 가운데
        cv2.line(img, px(*res.seg2[0]), px(*res.seg2[1]), (255, 120, 0), 1)  # 중심축
        # 선반 몸체(깊이) 윤곽
        into = np.array([math.cos(res.yaw_err), math.sin(res.yaw_err)])
        b1 = np.array(c1) + into * p.depth
        b2 = np.array(c2) + into * p.depth
        for s0, s1 in ((c1, b1), (b1, b2), (b2, c2)):
            cv2.line(img, px(*s0), px(*s1), (0, 140, 140), 1)
        txt = [f'dist {res.dist * 100:.1f}cm  lat {res.lateral * 100:+.1f}cm  yaw {math.degrees(res.yaw_err):+.1f}deg',
               f'width {res.width * 100:.1f}cm  corners {res.corner_src}  pts {res.n_pts}  rms {res.rms * 1000:.1f}mm']
    else:
        txt = ['NO SHELF']
    cv2.putText(img, title, (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    for i, t in enumerate(txt):
        cv2.putText(img, t, (10, 45 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 1)
    return img


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv', nargs='+')
    ap.add_argument('--offset', type=float, default=0.0, help='라이다 각도 보정(후면 주차 = 0)')
    ap.add_argument('--width', type=float, default=30.0, help='선반 폭 cm')
    ap.add_argument('--depth', type=float, default=15.0,
                    help='선반 깊이 cm. 열린 선반은 옆판 앞 모서리 → 뒤판 안쪽 면까지')
    ap.add_argument('--front', choices=['open', 'closed'], default='open',
                    help='open = 라이다 높이에 앞판 없는 열린 선반(뒤판+옆판으로 인식), closed = 앞면이 막힌 선반')
    ap.add_argument('--side-t', type=float, default=1.0, help='열린 선반 옆판 두께 cm')
    ap.add_argument('--rotate', action='store_true')
    ap.add_argument('--out', default='sdock_out')
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    print(f'{"file":30s} {"rot":>4s} {"det":>6s} {"dist cm":>14s} {"lat cm":>14s} {"yaw deg":>14s} {"width":>6s} {"cor":>4s} {"ms":>5s}')
    for path in args.csv:
        frames = load_csv(path)
        name = os.path.splitext(os.path.basename(path))[0]
        for rot in ([0, 90, 180, 270] if args.rotate else [0]):
            p = ShelfParams(angle_offset_deg=args.offset + rot, width=args.width / 100, depth=args.depth / 100,
                    open_front=args.front == 'open', side_t=args.side_t / 100)
            t0 = time.perf_counter()
            res_list = [detect_shelf(rng, amin, inc, p)[0] for rng, amin, inc in frames]
            ms = (time.perf_counter() - t0) * 1000 / len(frames)
            ok = [r for r in res_list if r]
            det = f'{len(ok)}/{len(frames)}'
            if ok:
                d = np.array([r.dist for r in ok]) * 100
                l = np.array([r.lateral for r in ok]) * 100
                y = np.degrees([r.yaw_err for r in ok])
                w = np.mean([r.width for r in ok]) * 100
                src = max(set(r.corner_src for r in ok), key=[r.corner_src for r in ok].count)
                print(f'{name:30s} {rot:4d} {det:>6s} {d.mean():7.2f}±{d.std():.2f} {l.mean():+7.2f}±{l.std():.2f} '
                      f'{y.mean():+7.2f}±{y.std():.2f} {w:6.1f} {src:>4s} {ms:5.1f}')
            else:
                print(f'{name:30s} {rot:4d} {det:>6s} {"-":>14s} {"-":>14s} {"-":>14s} {"-":>6s} {"-":>4s} {ms:5.1f}')
            rng, amin, inc = frames[0]
            res, segs = detect_shelf(rng, amin, inc, p)
            cv2.imwrite(os.path.join(args.out, f'{name}_rot{rot}.png'), draw(rng, amin, inc, res, segs, p, f'{name} rot{rot}'))
    print(f'\n이미지: {args.out}/')


if __name__ == '__main__':
    main()
