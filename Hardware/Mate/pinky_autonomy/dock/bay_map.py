#!/usr/bin/env python3
"""
지정 칸 도킹 (--bay-id, 2026-12-09): 지도 칸 좌표(bays.yaml) + 지금 로봇 위치(TF map → 라이다) → 라이다 좌표의 '그 칸'.

  bays.yaml  : 칸 이름 → entry (칸 입구 가운데, 지도 m), open_yaw (칸이 열린 방향, 지도 rad)
  TF         : AMCL 이 내는 map → odom → base → 라이다. 네임스페이스 로봇(mate4)은 /mate4/tf, /mate4/tf_static
               → 여기서 그 토픽을 직접 받아 tf2 Buffer 에 넣음 (tf2_ros.TransformListener 는 /tf 만 들어서)

dock.py 는 정지 상태(IDLE·WAIT)에서 스캔마다 hint() 로 칸 위치를 다시 계산해 인식에 넘김.
출발한 뒤에는 쓰지 않음 (라이다로 그 칸을 따라감 → 도킹 중 AMCL 이 흔들려도 상관없음).
"""
import math
import os

from rclpy.time import Time
import yaml
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer


def load_bays(path):
    with open(path) as f:
        data = yaml.safe_load(f)
    out = {}
    for name, b in (data.get('bays') or {}).items():
        out[str(name)] = (float(b['entry'][0]), float(b['entry'][1]), float(b['open_yaw']))
    return out, data.get('frame', 'map')


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class BayHint:
    def __init__(self, node, bays_path, bay_id, ns='', map_frame=None):
        if not os.path.isabs(bays_path) and not os.path.exists(bays_path):
            here = os.path.join(os.path.dirname(os.path.abspath(__file__)), bays_path)
            if os.path.exists(here):
                bays_path = here
        bays, frame = load_bays(bays_path)
        self.bays = bays
        self.bay_id, self.entry = None, None
        if bay_id and not self.set_bay(bay_id):
            raise SystemExit(f'  {bays_path} 에 {bay_id} 없음 (있는 칸: {", ".join(bays)})')
        self.map_frame = map_frame or frame
        self.buf = Buffer()
        pre = f'/{ns}' if ns else ''
        node.create_subscription(TFMessage, f'{pre}/tf', self._on_tf, QoSProfile(depth=100))
        node.create_subscription(TFMessage, f'{pre}/tf_static', self._on_tf_static,
                                 QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                            reliability=ReliabilityPolicy.RELIABLE))
        self.err = 'no TF yet'
        self.robot = None          # (x, y, yaw) 라이다의 지도 위치 (화면 표시용)
        print(f'  칸 좌표 {bays_path} ({len(bays)}칸), TF {pre or ""}/tf' +
              (f', 지정 칸 {bay_id}: 입구 ({self.entry[0]:.3f}, {self.entry[1]:.3f}) m, 열린 방향 {math.degrees(self.entry[2]):+.1f}°'
               if self.entry else ', 지정 칸은 요청(/dock/bay)으로 받음'))

    def set_bay(self, name):
        """지정 칸 바꾸기 (원격 모드: 요청마다 /dock/bay). 없는 이름이면 False"""
        name = str(name).strip()
        if name not in self.bays:
            return False
        self.bay_id, self.entry = name, self.bays[name]
        return True

    def _on_tf(self, m):
        for t in m.transforms:
            try:
                self.buf.set_transform(t, 'dock')
            except Exception:
                pass

    def _on_tf_static(self, m):
        for t in m.transforms:
            try:
                self.buf.set_transform_static(t, 'dock')
            except Exception:
                pass

    def hint(self, scan_frame, offset_deg=0.0):
        """라이다(스캔 frame, 각도 보정 offset_deg 적용) 좌표의 (입구 x, y, 열린 방향 x, y). 실패하면 None (self.err)"""
        if self.entry is None:
            self.err = 'no bay (waiting /dock/bay)'
            self.robot = None
            return None
        try:
            t = self.buf.lookup_transform(self.map_frame, scan_frame, Time())
        except Exception as e:
            self.err = f'no TF {self.map_frame}->{scan_frame} ({type(e).__name__})'
            self.robot = None
            return None
        tx, ty = t.transform.translation.x, t.transform.translation.y
        th = _yaw(t.transform.rotation)
        self.robot = (tx, ty, th)
        ex, ey, oyaw = self.entry
        # 지도 → 라이다: 빼고 −th 회전, 그다음 dock 좌표(각도 보정 offset) 로 +offset 회전
        a = -th + math.radians(offset_deg)
        ca, sa = math.cos(a), math.sin(a)
        dx, dy = ex - tx, ey - ty
        hx, hy = ca * dx - sa * dy, sa * dx + ca * dy
        ox, oy = math.cos(oyaw + a), math.sin(oyaw + a)
        self.err = ''
        return (hx, hy, ox, oy)


def map_result(h, depth):
    """지도로 계산한 지정 칸 (입구 x, y, 열린 방향 x, y) → 인식 결과와 같은 모양 (corner_src 'M').
    n = 칸 → 바깥(라이다 쪽), dist = 라이다 → 입구 면 수직 거리, lateral·yaw_err 는 sdock_core 와 같은 정의"""
    from sdock_core import ShelfResult
    hx, hy, ox, oy = h
    mid = (hx, hy)
    n = (ox, oy)
    dist = -(hx * ox + hy * oy)
    tl = (-hx, -hy)
    lateral = n[0] * tl[1] - n[1] * tl[0]
    yaw_err = math.atan2(-oy, -ox)
    half = 0.07125
    cf = (hx + oy * half, hy - ox * half)
    cl = (hx - oy * half, hy + ox * half)
    return ShelfResult(apex=mid, dist=dist, lateral=lateral, yaw_err=yaw_err, width=2 * half, rms=0.0, score=-9.0,
                       corners=(cf, cl), corner_src='M', n_pts=0,
                       seg1=(cf, cl), seg2=(mid, (hx + ox * (dist + 0.1), hy + oy * (dist + 0.1))))
