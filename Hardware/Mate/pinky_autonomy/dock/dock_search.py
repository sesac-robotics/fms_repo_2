#!/usr/bin/env python3
"""
360° 탐색 (2026-12-03): 앞·옆·뒤 어디에 있든 대상을 찾는다. numpy만.

인식 함수(sdock_core.detect_shelf, vdock_core.detect_v)는 라이다 +x(= 로봇 뒤) 둘레 ±roi 만 본다.
여기서는 각도 보정(angle_offset_deg)을 바꿔 가며 같은 함수를 여러 방향으로 돌린다.

  처음 찾을 때(prev_apex 없음): 0° / 90° / 180° / 270° 네 방향 → 찾은 것 중 **가장 가까운 것**(라이다–앞면 가운데 거리)
  도킹 중(prev_apex 있음)    : 직전 대상이 있던 방향을 정면(+x)으로 삼아 그 근처만 → 돌면서도 같은 대상을 따라감
  지정 칸(hint, 12-09 --bay-id): 처음 찾을 때도 지도에서 계산한 칸 방향만 정면으로 삼아 그 칸만 찾음

결과는 원래 좌표(각도 보정 = p.angle_offset_deg, 후면 주차 기준)로 되돌려 준다.
dist·lateral 은 방향과 상관없고, yaw_err 만 돌린 만큼 바뀐다 (대상이 앞에 있으면 약 ±180°).
"""
import math
from dataclasses import replace

SECTORS = (0.0, 90.0, 180.0, 270.0)


def _rot(pt, deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return (c * pt[0] - s * pt[1], s * pt[0] + c * pt[1])


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def to_base(res, off_deg):
    """방향 off_deg 로 돌려 찾은 결과 → 원래 좌표 (−off_deg 회전)"""
    if res is None:
        return None
    kw = {'apex': _rot(res.apex, -off_deg), 'yaw_err': _wrap(res.yaw_err - math.radians(off_deg))}
    for name in ('corners', 'seg1', 'seg2'):
        v = getattr(res, name, None)
        if v is not None:
            kw[name] = tuple(_rot(q, -off_deg) for q in v)
    return replace(res, **kw)


def _segs_to_base(segs, off_deg):
    return [(_rot(a, -off_deg), _rot(b, -off_deg)) for a, b in segs]


def detect_any(detect, ranges, angle_min, angle_inc, p, prev_apex=None, use_prev=True, hint=None, **kw):
    """detect(ranges, amin, inc, p[, prev_apex]) 를 360° 로. 반환 (결과, 디버그 선분) — 원래 좌표
    hint = (hx, hy, ox, oy) 원래 좌표의 지정 칸 입구 가운데·열린 방향 (prev_apex 없을 때만 씀)"""
    base = p.angle_offset_deg
    if prev_apex is None and hint is not None:
        off = -math.degrees(math.atan2(hint[1], hint[0]))
        q = replace(p, angle_offset_deg=base + off)
        hp, ho = _rot(hint[:2], off), _rot(hint[2:], off)
        res, segs = detect(ranges, angle_min, angle_inc, q, hint=(*hp, *ho), **kw)
        return to_base(res, off), _segs_to_base(segs, off)
    if prev_apex is None:
        best, best_r, segs_all = None, None, []
        for off in SECTORS:
            res, segs = detect(ranges, angle_min, angle_inc, replace(p, angle_offset_deg=base + off))
            segs_all += _segs_to_base(segs, off)
            res = to_base(res, off)
            if res is None:
                continue
            r = math.hypot(*res.apex)
            if best is None or r < best_r:          # 가장 가까운 대상
                best, best_r = res, r
        return best, segs_all
    # 직전 대상 방향을 정면으로
    off = -math.degrees(math.atan2(prev_apex[1], prev_apex[0]))
    q = replace(p, angle_offset_deg=base + off)
    if use_prev:
        res, segs = detect(ranges, angle_min, angle_inc, q, prev_apex=_rot(prev_apex, off), **kw)
    else:
        res, segs = detect(ranges, angle_min, angle_inc, q)
    return to_base(res, off), _segs_to_base(segs, off)
