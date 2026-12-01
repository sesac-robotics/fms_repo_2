#!/usr/bin/env python3
"""
2단계: 저장한 스캔 CSV로 V 인식 오프라인 시험

    python3 vdock_offline.py scans/*.csv             # 결과 표 + 이미지(vdock_out/)
    python3 vdock_offline.py scans/*.csv --rotate    # 오인식 시험: 스캔을 90/180/270° 돌려서
                                                      # V가 없는 방향에서 'V 없음'이 나오는지
"""
import argparse
import csv
import math
import os
from collections import defaultdict

import cv2
import numpy as np

from vdock_core import VParams, detect_v


def load_csv(path):
    frames = defaultdict(list)
    with open(path) as f:
        for row in csv.DictReader(f):
            frames[int(row['frame'])].append((float(row['angle_deg']), float(row['range_m'])))
    out = []
    for k in sorted(frames):
        arr = np.array(frames[k])
        ang = np.radians(arr[:, 0])
        inc = float(np.median(np.diff(ang)))
        out.append((arr[:, 1], float(ang[0]), inc))
    return out


def draw(ranges, amin, inc, res, segs, p, title, S=700, view=1.0):
    scale = (S / 2) / view
    cx, cy = S // 2, int(S * 0.85)
    img = np.zeros((S, S, 3), np.uint8)

    def px(x, y):
        return int(cx - y * scale), int(cy - x * scale)

    for i in range(-10, 11):
        q = int(i * 0.1 * scale)
        cv2.line(img, (cx + q, 0), (cx + q, S), (50, 50, 50), 1)
        cv2.line(img, (0, cy + q), (S, cy + q), (50, 50, 50), 1)
    r = np.asarray(ranges)
    a = amin + np.arange(len(r)) * inc + math.radians(p.angle_offset_deg)
    ok = np.isfinite(r) & (r > 0.05) & (r < view * 1.5)
    for x, y in zip(r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])):
        cv2.circle(img, px(x, y), 2, (200, 200, 200), -1)
    for s0, s1 in segs:
        cv2.line(img, px(*s0), px(*s1), (90, 90, 160), 1)
    cv2.fillPoly(img, [np.array([px(0.04, 0), px(-0.02, 0.025), px(-0.02, -0.025)], np.int32)], (0, 200, 0))
    if res:
        cv2.line(img, px(*res.seg1[0]), px(*res.seg1[1]), (0, 255, 255), 2)
        cv2.line(img, px(*res.seg2[0]), px(*res.seg2[1]), (0, 255, 255), 2)
        ax, ay = res.apex
        cv2.circle(img, px(ax, ay), 6, (0, 0, 255), 2)
        # V 축(꼭짓점 → 열린 쪽)
        into = np.array([math.cos(res.yaw_err), math.sin(res.yaw_err)])
        e = np.array(res.apex) - into * (res.dist + 0.1)
        cv2.line(img, px(ax, ay), px(*e), (255, 120, 0), 1)
        txt = [f'dist {res.dist * 100:.1f}cm  lat {res.lateral * 100:+.1f}cm  yaw {math.degrees(res.yaw_err):+.1f}deg',
               f'open {res.open_deg:.1f}deg  arms {res.len1 * 100:.0f}/{res.len2 * 100:.0f}cm  rms {res.rms * 1000:.1f}mm']
    else:
        txt = ['NO V']
    cv2.putText(img, title, (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    for i, t in enumerate(txt):
        cv2.putText(img, t, (10, 45 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 1)
    return img


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv', nargs='+')
    ap.add_argument('--offset', type=float, default=0.0, help='라이다 각도 보정(후면 주차 = 0)')
    ap.add_argument('--rotate', action='store_true')
    ap.add_argument('--out', default='vdock_out')
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    print(f'{"file":28s} {"rot":>4s} {"det":>6s} {"dist cm":>14s} {"lat cm":>14s} {"yaw deg":>14s} {"open":>6s} {"arms cm":>9s} {"ms":>5s}')
    import time
    for path in args.csv:
        frames = load_csv(path)
        name = os.path.splitext(os.path.basename(path))[0]
        rots = [0, 90, 180, 270] if args.rotate else [0]
        for rot in rots:
            p = VParams(angle_offset_deg=args.offset + rot)
            res_list = []
            t0 = time.perf_counter()
            for rng, amin, inc in frames:
                res, _ = detect_v(rng, amin, inc, p)
                res_list.append(res)
            ms = (time.perf_counter() - t0) * 1000 / len(frames)
            ok = [r for r in res_list if r]
            det = f'{len(ok)}/{len(frames)}'
            if ok:
                d = np.array([r.dist for r in ok]) * 100
                l = np.array([r.lateral for r in ok]) * 100
                y = np.degrees([r.yaw_err for r in ok])
                o = np.mean([r.open_deg for r in ok])
                arms = f'{np.mean([r.len1 for r in ok]) * 100:.0f}/{np.mean([r.len2 for r in ok]) * 100:.0f}'
                print(f'{name:28s} {rot:4d} {det:>6s} {d.mean():7.2f}±{d.std():.2f} {l.mean():+7.2f}±{l.std():.2f} '
                      f'{y.mean():+7.2f}±{y.std():.2f} {o:6.1f} {arms:>9s} {ms:5.1f}')
            else:
                print(f'{name:28s} {rot:4d} {det:>6s} {"-":>14s} {"-":>14s} {"-":>14s} {"-":>6s} {"-":>9s} {ms:5.1f}')
            rng, amin, inc = frames[0]
            res, segs = detect_v(rng, amin, inc, p)
            img = draw(rng, amin, inc, res, segs, p, f'{name} rot{rot}')
            cv2.imwrite(os.path.join(args.out, f'{name}_rot{rot}.png'), img)
    print(f'\n이미지: {args.out}/')


if __name__ == '__main__':
    main()
