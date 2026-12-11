#!/usr/bin/env python3
"""
저장한 스캔 CSV(scan_check.py)로 인식 오프라인 시험. 2026-11-27 vdock_offline + sdock_offline 병합

    python3 dock_offline.py --target shelf scans/*_20261127_*.csv            # 결과 표 + 이미지(sdock_out/)
    python3 dock_offline.py --target shelf scans/*.csv --front closed         # 앞면이 막힌 선반
    python3 dock_offline.py --target v scans/*_20261125_*.csv --rotate        # V2. 오인식 시험: 90/180/270° 돌려서
                                                                              # 대상 없는 방향에서 '없음'이 나오는지
"""
import argparse
import os
import time

import cv2
import numpy as np

from dock_draw import load_csv  # noqa: F401  (예전처럼 'from vdock_offline import load_csv' 도 됨)
from dock_targets import TARGETS, pick_target


def summary_cols(tg, ok):
    """대상별 끝 열: V = 열린 각·변 길이, 선반 = 폭·꼭지점 방법"""
    if tg.key in ('v', 'charger', 'park'):
        o = np.mean([r.open_deg for r in ok])
        arms = f'{np.mean([r.len1 for r in ok]) * 100:.0f}/{np.mean([r.len2 for r in ok]) * 100:.0f}'
        return f'{o:6.1f} {arms:>9s}'
    w = np.mean([r.width for r in ok]) * 100
    srcs = [r.corner_src for r in ok]
    return f'{w:6.1f} {max(set(srcs), key=srcs.count):>9s}'


def main(argv=None, default_target=None):
    tg = pick_target(argv, default_target)
    ap = argparse.ArgumentParser(description=f'오프라인 인식 시험 — 대상: {tg.name}')
    ap.add_argument('--target', choices=list(TARGETS), default=tg.key)
    ap.add_argument('csv', nargs='+')
    ap.add_argument('--offset', type=float, default=0.0, help='라이다 각도 보정(후면 주차 = 0)')
    tg.add_args(ap)
    ap.add_argument('--rotate', action='store_true')
    ap.add_argument('--out', default=f'{tg.prefix}_out')
    args = ap.parse_args(argv)
    os.makedirs(args.out, exist_ok=True)

    tail = f'{"open":>6s} {"arms cm":>9s}' if tg.key in ('v', 'charger', 'park') else f'{"width":>6s} {"corners":>9s}'
    print(f'{"file":30s} {"rot":>4s} {"det":>6s} {"dist cm":>14s} {"lat cm":>14s} {"yaw deg":>14s} {tail} {"ms":>5s}')
    for path in args.csv:
        frames = load_csv(path)
        name = os.path.splitext(os.path.basename(path))[0]
        for rot in ([0, 90, 180, 270] if args.rotate else [0]):
            p = tg.params(args, 'offline')
            p.angle_offset_deg = args.offset + rot
            t0 = time.perf_counter()
            res_list = [tg.detect(rng, amin, inc, p)[0] for rng, amin, inc in frames]
            ms = (time.perf_counter() - t0) * 1000 / len(frames)
            ok = [r for r in res_list if r]
            det = f'{len(ok)}/{len(frames)}'
            if ok:
                d = np.array([r.dist for r in ok]) * 100
                l = np.array([r.lateral for r in ok]) * 100
                y = np.degrees([r.yaw_err for r in ok])
                print(f'{name:30s} {rot:4d} {det:>6s} {d.mean():7.2f}±{d.std():.2f} {l.mean():+7.2f}±{l.std():.2f} '
                      f'{y.mean():+7.2f}±{y.std():.2f} {summary_cols(tg, ok)} {ms:5.1f}')
            else:
                print(f'{name:30s} {rot:4d} {det:>6s} {"-":>14s} {"-":>14s} {"-":>14s} {"-":>6s} {"-":>9s} {ms:5.1f}')
            rng, amin, inc = frames[0]
            res, segs = tg.detect(rng, amin, inc, p)
            cv2.imwrite(os.path.join(args.out, f'{name}_rot{rot}.png'),
                        tg.draw(rng, amin, inc, res, segs, p, f'{name} rot{rot}'))
    print(f'\n이미지: {args.out}/')


if __name__ == '__main__':
    main()
