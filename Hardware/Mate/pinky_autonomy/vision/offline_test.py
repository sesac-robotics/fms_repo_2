#!/usr/bin/env python3
"""
5~7단계 오프라인 테스트: 로봇 없이 '찍어둔 사진'으로 YOLO → 마스크 → 조향 계산 확인

사용법 (~/pinky_pro/vision 에서, PC GPU 사용):
  python3 offline_test.py
  python3 offline_test.py --images dataset/raw --model runs/segment/path_v4/weights/best.pt

결과:
  - 터미널: 사진별 상태/오차/속도/회전 방향 표
  - offline_result/ : 사진별 오버레이 + 한눈에 보는 contact_sheet.jpg

주의: dataset/raw 사진은 이미 180도 회전된 상태라 기본 --rotate 0.
      (실주행 노드는 카메라 원본을 받으므로 --rotate 180)
"""
import argparse
import glob
import os
import time

import cv2
import numpy as np
from ultralytics import YOLO

import path_follow_core as core


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--images', default='dataset/raw')
    ap.add_argument('--model', default='runs/segment/path_v4/weights/best.pt')
    ap.add_argument('--out', default='offline_result')
    ap.add_argument('--rotate', type=int, default=0, choices=[0, 90, 180, 270])
    ap.add_argument('--conf', type=float, default=0.5)
    ap.add_argument('--imgsz', type=int, default=640)
    ap.add_argument('--no-avoid', action='store_true', help='장애물 회피 끔 (v2 동작)')
    args = ap.parse_args()

    files = sorted(glob.glob(os.path.join(os.path.expanduser(args.images), '*.jpg')))
    if not files:
        raise SystemExit(f'이미지가 없습니다: {args.images}')
    os.makedirs(args.out, exist_ok=True)

    model = YOLO(args.model)
    ctrl = core.Controller(core.Params(avoid=not args.no_avoid))
    model(np.zeros((480, 640, 3), np.uint8), imgsz=args.imgsz, verbose=False)  # GPU 워밍업

    print(f'{"file":<16} {"state":<11} {"err":>6} {"lin":>6} {"ang":>6}  방향     ms  장애물')
    thumbs, times, counts = [], [], {}
    for f in files:
        img = core.to_bgr(core.rotate(cv2.imread(f), args.rotate))
        t0 = time.perf_counter()
        res = model(img, imgsz=args.imgsz, conf=args.conf, retina_masks=True, verbose=False)[0]
        mask = core.masks_from_result(res, img.shape[:2], conf=args.conf)
        m = core.measure(mask)
        ctrl.reset()  # 사진끼리는 연속 프레임이 아니므로 매번 초기화
        state, lin, ang = ctrl.update(m, now=0.0)
        ms = (time.perf_counter() - t0) * 1000
        times.append(ms)
        counts[state] = counts.get(state, 0) + 1

        vis, turn = core.draw_overlay(img, mask, m, state, lin, ang, [os.path.basename(f)],
                                      info=ctrl.info)
        cv2.imwrite(os.path.join(args.out, os.path.basename(f)), vis)
        thumbs.append(cv2.resize(vis, (320, 240)))
        print(f'{os.path.basename(f):<16} {state:<11} {m.err:+6.2f} {lin:6.3f} {ang:+6.2f}  {turn:<6} {ms:5.1f}  {ctrl.info}')

    cols = 6
    while len(thumbs) % cols:
        thumbs.append(np.zeros_like(thumbs[0]))
    sheet = np.vstack([np.hstack(thumbs[i:i + cols]) for i in range(0, len(thumbs), cols)])
    cv2.imwrite(os.path.join(args.out, 'contact_sheet.jpg'), sheet)

    print('\n상태별 개수:', counts)
    print(f'평균 처리 시간: {np.mean(times):.1f} ms  (≈ {1000 / np.mean(times):.0f} FPS 가능)')
    print(f'오버레이: {os.path.abspath(args.out)}/  (contact_sheet.jpg 로 한눈에 확인)')


if __name__ == '__main__':
    main()
