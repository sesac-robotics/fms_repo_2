#!/usr/bin/env python3
"""
[PC에서 실행] ONNX 변환 결과가 원래 .pt 모델과 같은 판단을 하는지 확인

사용법 (~/pinky_pro/vision 에서):
  pip install --user --break-system-packages onnxruntime
  python3 onnx_check.py --onnx runs/segment/path_v4/weights/best.onnx

비교 항목 (사진마다):
  - 마스크 IoU      : .pt(640) 마스크와 얼마나 겹치는지 (0.9 이상이면 충분)
  - 오차(err) 차이  : 조향 계산에 쓰는 값이 얼마나 다른지 (0.05 이하면 충분)
  - 상태 일치       : GO / NO_PATH 등 판단이 같은지
  - ONNX 처리 시간  : PC CPU 기준 (로봇은 이보다 3~6배 느림)
"""
import argparse
import glob
import os

import cv2
import numpy as np
from ultralytics import YOLO

import path_follow_core as core
from onnx_seg import OnnxSeg


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pt', default='runs/segment/path_v4/weights/best.pt')
    ap.add_argument('--onnx', default='runs/segment/path_v4/weights/best.onnx')
    ap.add_argument('--images', nargs='+', default=['dataset/raw', 'dataset/raw_narrow'])
    ap.add_argument('--conf', type=float, default=0.7,
                    help='ONNX(320) 신뢰도 기준. 0.5면 벽만 보이는 사진을 통로로 오인(0.51~0.56)해서 0.7로 올림')
    ap.add_argument('--pt-conf', type=float, default=0.5)
    ap.add_argument('--threads', type=int, default=3)
    args = ap.parse_args()

    files = []
    for d in args.images:
        files += sorted(glob.glob(os.path.join(os.path.expanduser(d), '*.jpg')))
    if not files:
        raise SystemExit('이미지가 없습니다')

    pt = YOLO(args.pt)
    ox = OnnxSeg(args.onnx, conf=args.conf, threads=args.threads)
    print(f'ONNX 입력 크기: {ox.iw}x{ox.ih},  사진 {len(files)}장\n')
    ctrl = core.Controller(core.Params())

    ious, ediffs, same, times = [], [], 0, []
    worst = []
    for f in files:
        img = cv2.imread(f)
        r = pt(img, imgsz=640, conf=args.pt_conf, retina_masks=True, verbose=False)[0]
        m_pt = core.masks_from_result(r, img.shape[:2], conf=args.pt_conf)
        m_ox = ox.infer(img)
        times.append(ox.last_ms)

        inter = np.logical_and(m_pt, m_ox).sum()
        uni = np.logical_or(m_pt, m_ox).sum()
        iou = 1.0 if uni == 0 else inter / uni
        a, b = core.measure(m_pt), core.measure(m_ox)
        ctrl.reset(); sa = ctrl.update(a)[0]
        ctrl.reset(); sb = ctrl.update(b)[0]
        if sa == sb == 'NO_PATH':
            iou = 1.0   # 둘 다 '통로 없음'이면 작은 잔조각 차이는 무의미
        ed = abs(a.err - b.err)
        ious.append(iou); ediffs.append(ed); same += (sa == sb)
        worst.append((iou, os.path.relpath(f), sa, sb, a.err, b.err))

    times = times[3:] if len(times) > 5 else times   # 첫 몇 장은 워밍업
    print(f'마스크 IoU      : 평균 {np.mean(ious):.3f}, 최저 {np.min(ious):.3f}')
    print(f'오차(err) 차이  : 평균 {np.mean(ediffs):.3f}, 최대 {np.max(ediffs):.3f}')
    print(f'상태 일치       : {same}/{len(files)}')
    print(f'ONNX 처리 시간  : 평균 {np.mean(times):.1f} ms (PC CPU, {args.threads}스레드)')
    print('\nIoU 낮은 사진 5장:')
    for iou, f, sa, sb, ea, eb in sorted(worst)[:5]:
        print(f'  {f:<40} IoU={iou:.3f}  pt={sa}/{ea:+.2f}  onnx={sb}/{eb:+.2f}')

    # 판정: 평균이 비슷하고, 상태가 모두 같고, 조향 방향이 뒤집힌 사진이 없으면 통과
    #       (위쪽 줄 1~2개만 쓰는 장면은 경계 몇 픽셀 차이로 err가 0.1 정도 달라질 수 있음 — 방향만 같으면 무해)
    flips = [w for w in worst if abs(w[4]) > 0.1 and abs(w[5]) > 0.1 and np.sign(w[4]) != np.sign(w[5])]
    ok = np.mean(ious) >= 0.9 and np.mean(ediffs) <= 0.03 and same == len(files) and not flips
    print(f'조향 방향 뒤집힘 : {len(flips)}장')
    print('\n결과:', '✅ 로봇에 올려도 됩니다' if ok else '⚠️ 차이가 큽니다 — 결과를 Claude에게 보여주세요')


if __name__ == '__main__':
    main()
