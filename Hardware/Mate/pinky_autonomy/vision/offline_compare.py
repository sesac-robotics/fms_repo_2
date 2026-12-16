#!/usr/bin/env python3
"""
예전 판단(v3-r3) vs 새 판단(won5 코어 + 안정화 모듈) 오프라인 비교 — 로봇 없이, ONNX(onnxruntime)로 (12-16)

같은 사진·같은 ONNX 모델로 두 파이프라인을 돌려 상태가 바뀐 사진만 골라 보여 줌.
  OLD: old/path_follow_core_v3r3.py, seg.infer → measure → Controller
  NEW: path_follow_core.py (won5), floor_view(윗부분 가리기) → clean_floor_mask → shadow_fill
       → measure(known_width_cm) → Controller (+ --seq 면 camera_stability)

사용법 (vision 폴더에서):
  python3 offline_compare.py --images dataset/raw_v4
  python3 offline_compare.py --images dataset/raw_v4 --seq          # 사진을 연속 프레임으로 보고 안정화까지
  python3 offline_compare.py --images dataset/raw_narrow --hide-top 0 --no-shadow-fill   # 모듈 하나씩 끄고 비교

결과: 터미널 표(바뀐 사진만) + <out>/changed_sheet.jpg (왼쪽 OLD, 오른쪽 NEW)
"""
import argparse
import glob
import importlib.util
import os
import sys
from collections import Counter

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, 'to_robot'))   # 새 모듈(camera_stability 등)은 to_robot/ 에 있음

import path_follow_core as new_core                  # noqa: E402  (to_robot/ 것 = vision/ 것과 같은 파일)
from onnx_seg import OnnxSeg                         # noqa: E402
from floor_view import infer_floor                   # noqa: E402
from shadow_fill import fill_shadow_holes            # noqa: E402
from camera_stability import CameraStabilizer        # noqa: E402


def load_old_core():
    spec = importlib.util.spec_from_file_location('core_v3r3', os.path.join(HERE, 'old', 'path_follow_core_v3r3.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--images', default='dataset/raw_v4')
    ap.add_argument('--model', default='to_robot/path_v4.onnx')
    ap.add_argument('--out', default='offline_compare_result')
    ap.add_argument('--rotate', type=int, default=0, choices=[0, 90, 180, 270])
    ap.add_argument('--conf', type=float, default=0.7, help='OLD·NEW 공통 (로봇 기본 0.7)')
    ap.add_argument('--hide-top', type=float, default=0.40, help='NEW: 가릴 화면 윗부분 (0 = 끔)')
    ap.add_argument('--no-shadow-fill', action='store_true')
    ap.add_argument('--no-clean', action='store_true', help='NEW: clean_floor_mask 끔')
    ap.add_argument('--no-known-width', action='store_true', help='NEW: measure(known_width_cm) 끔')
    ap.add_argument('--corridor-cm', type=float, default=22.5)
    ap.add_argument('--seq', action='store_true', help='사진 순서를 연속 프레임으로 보고 컨트롤러·안정화 유지')
    args = ap.parse_args()

    files = sorted(glob.glob(os.path.join(os.path.expanduser(args.images), '*.jpg')))
    if not files:
        raise SystemExit(f'이미지가 없습니다: {args.images}')
    os.makedirs(args.out, exist_ok=True)

    old_core = load_old_core()
    old_core.CORRIDOR_CM = args.corridor_cm
    new_core.CORRIDOR_CM = args.corridor_cm
    seg = OnnxSeg(args.model, conf=args.conf, threads=2)
    old_ctrl = old_core.Controller(old_core.Params())
    new_ctrl = new_core.Controller(new_core.Params())
    stab = CameraStabilizer() if args.seq else None
    known = None if args.no_known_width else args.corridor_cm

    rows, sheet, counts_old, counts_new = [], [], Counter(), Counter()
    for i, f in enumerate(files):
        img = old_core.to_bgr(old_core.rotate(cv2.imread(f), args.rotate))
        now = i * 0.15 if args.seq else 0.0

        seg.ignore_top = 0.0
        mask_o = seg.infer(img)
        m_o = old_core.measure(mask_o)
        if not args.seq:
            old_ctrl.reset()
        s_o, lin_o, ang_o = old_ctrl.update(m_o, now=now)

        seg.ignore_top = args.hide_top
        mask_n = infer_floor(seg, img, args.hide_top) if args.hide_top > 0 else seg.infer(img)
        if not args.no_clean:
            mask_n = new_core.clean_floor_mask(mask_n)
        holes = 0
        if not args.no_shadow_fill:
            mask_n, holes = fill_shadow_holes(img, mask_n, args.hide_top)
        m_n = new_core.measure(mask_n, known_width_cm=known)
        if stab is not None:
            m_n = stab.measurement(m_n)
        if not args.seq:
            new_ctrl.reset()
        s_n, lin_n, ang_n = new_ctrl.update(m_n, now=now)
        if stab is not None:
            s_n, lin_n, ang_n, _ = stab.state(s_n, lin_n, ang_n, True)

        counts_old[s_o] += 1
        counts_new[s_n] += 1
        name = os.path.basename(f)
        changed = s_o != s_n or abs(m_o.err - m_n.err) > 0.15
        if changed:
            rows.append(f'{name:<16} {s_o:<9}→ {s_n:<9} err {m_o.err:+.2f}→{m_n.err:+.2f}  '
                        f'gap L/R {m_o.gap_left_cm:4.1f}/{m_o.gap_right_cm:4.1f} → {m_n.gap_left_cm:4.1f}/{m_n.gap_right_cm:4.1f}cm'
                        f'  holes={holes}  {new_ctrl.info}')
            vo, _ = old_core.draw_overlay(img, mask_o, m_o, s_o, lin_o, ang_o, [f'OLD {name}'], info=old_ctrl.info)
            vn, _ = new_core.draw_overlay(img, mask_n, m_n, s_n, lin_n, ang_n, [f'NEW {name}'], info=new_ctrl.info)
            sheet.append(np.hstack([cv2.resize(vo, (320, 240)), cv2.resize(vn, (320, 240))]))

    print(f'사진 {len(files)}장, 모델 {args.model}, conf {args.conf}, hide_top {args.hide_top}, '
          f'shadow_fill {not args.no_shadow_fill}, clean {not args.no_clean}, known_width {known}, seq {args.seq}')
    print('OLD 상태:', dict(counts_old))
    print('NEW 상태:', dict(counts_new))
    print(f'바뀐 사진 {len(rows)}장 (상태가 다르거나 err 차이 > 0.15)')
    for r in rows:
        print(' ', r)
    if sheet:
        cols = 2
        while len(sheet) % cols:
            sheet.append(np.zeros_like(sheet[0]))
        out = np.vstack([np.hstack(sheet[k:k + cols]) for k in range(0, len(sheet), cols)])
        path = os.path.join(args.out, 'changed_sheet.jpg')
        cv2.imwrite(path, out)
        print('비교 그림:', os.path.abspath(path))


if __name__ == '__main__':
    main()
