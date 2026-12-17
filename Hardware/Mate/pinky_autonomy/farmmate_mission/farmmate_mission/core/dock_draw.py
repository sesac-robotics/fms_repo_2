#!/usr/bin/env python3
"""
도킹 화면 그리기 + 스캔 CSV 읽기 (cv2 사용 — PC 전용). 2026-11-27 vdock_offline / sdock_offline 에서 옮김

화면: 아래 초록 삼각형 = 라이다, 위쪽 = 로봇 뒤(라이다 +x). 격자 10cm.
  --search all / --corridor 일 때는 라이다가 화면 가운데 (대상이 로봇 앞에 있어도 보이게, 12-03)
  draw_v     : 노란 선 = V 두 변, 빨간 원 = 꼭짓점, 파란 선 = V 중심축
  draw_shelf : 노란 선 = 선반 앞면, 빨간 원 = 꼭지점 2개, 파란 선 = 중심축, 청록 = 선반 몸체(깊이)
"""
import csv
import math
from collections import defaultdict

import cv2
import numpy as np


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


def draw_v(ranges, amin, inc, res, segs, p, title, S=700, view=1.0, cy_frac=0.85):
    scale = (S / 2) / view
    cx, cy = S // 2, int(S * cy_frac)          # cy_frac 0.5 = 라이다를 가운데 (360° 탐색: 대상이 앞·옆에 있어도 보이게)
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


def draw_shelf(ranges, amin, inc, res, segs, p, title, S=700, view=1.0, cy_frac=0.85):
    """화면: 아래 초록 삼각형 = 라이다, 위쪽 = 로봇 뒤(라이다 +x). 격자 10cm.
  --search all / --corridor 일 때는 라이다가 화면 가운데 (대상이 로봇 앞에 있어도 보이게, 12-03)"""
    scale = (S / 2) / view
    cx, cy = S // 2, int(S * cy_frac)          # cy_frac 0.5 = 라이다를 가운데 (360° 탐색: 대상이 앞·옆에 있어도 보이게)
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
