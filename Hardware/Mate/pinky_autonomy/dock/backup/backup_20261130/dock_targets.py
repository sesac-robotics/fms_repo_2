#!/usr/bin/env python3
"""
도킹 대상별 묶음 (2026-11-27 병합): 어떤 인식 함수·기본값·기록 파일을 쓸지

    v     : V자 스테이션 (V2, 한 변 18cm 90°)        — 기존 vdock_* 와 같은 동작
    shelf : 선반 (폭 30 × 깊이 15cm, 라이다 높이에서 앞이 열림) — 기존 sdock_* 와 같은 동작

기본값을 바꾸려면 여기만 고치면 dock.py / dock_live.py / dock_offline.py 에 모두 반영된다.
"""
from dataclasses import dataclass, field

from dock_draw import draw_shelf, draw_v
from sdock_core import ShelfParams, detect_shelf
from vdock_core import VParams, detect_v


@dataclass
class Target:
    key: str              # 명령줄 --target 값
    name: str             # 화면·메시지에 쓰는 이름
    prefix: str           # 기록 파일·창 이름 앞부분 (vdock / sdock) — 예전 기록에 이어서 쌓이도록 그대로
    dock: dict = field(default_factory=dict)   # dock.py 기본값 (cm·도 단위, 명령줄 이름과 같음)
    live_stack: int = 1   # dock_live.py 에서 겹칠 스캔 수
    track: bool = False   # 도킹 중 직전에 잡은 대상 근처만 볼지 (이웃 선반으로 안 바뀌게)
    final_max: float = None   # FINAL 최대 이동 거리 [m]. None = (d_gate − d_stop) + 5cm
    gate_fail: str = '게이트 정렬 실패'
    extra_args: bool = False  # 선반 치수 옵션(--width 등)을 받을지

    # ---- 인식 ----
    def params(self, args, purpose):
        """purpose: 'dock' | 'live' | 'offline'"""
        if self.key == 'v':
            return VParams(angle_offset_deg=args.offset)
        kw = dict(angle_offset_deg=args.offset, width=args.width / 100, depth=args.depth / 100,
                  open_front=args.front == 'open', side_t=args.side_t / 100)
        if purpose == 'dock':
            # 열린 선반 안으로 들어가면 옆판이 옆쪽(70° 넘게)에 보임
            kw['roi_deg'] = 85.0 if args.front == 'open' else 70.0
        return ShelfParams(**kw)

    def detect(self, ranges, angle_min, angle_inc, p, prev_apex=None):
        if self.key == 'v':
            return detect_v(ranges, angle_min, angle_inc, p)
        return detect_shelf(ranges, angle_min, angle_inc, p, prev_apex=prev_apex)

    def draw(self, *a, **kw):
        return (draw_v if self.key == 'v' else draw_shelf)(*a, **kw)

    # ---- 명령줄 ----
    def add_args(self, ap):
        if not self.extra_args:
            return
        ap.add_argument('--width', type=float, default=30.0, help='선반 폭 cm')
        ap.add_argument('--depth', type=float, default=15.0,
                        help='선반 깊이 cm. 열린 선반은 옆판 앞 모서리 → 뒤판 안쪽 면까지')
        ap.add_argument('--front', choices=['open', 'closed'], default='open',
                        help='open = 라이다 높이에 앞판 없는 열린 선반(뒤판+옆판으로 인식), closed = 앞면이 막힌 선반')
        ap.add_argument('--side-t', type=float, default=1.0, help='열린 선반 옆판 두께 cm')


V = Target(
    key='v', name='V', prefix='vdock',
    dock=dict(d_stop=19.7,     # 라이다-꼭짓점 cm. V2+바구니 접촉 실측 19.0cm (2026-11-25)
              d_gate=33.0,     # V2: 입구 12.7 + 바구니 16 + 여유 4
              d_backoff=50.0,
              look=8.0, k_w=1.5,
              lat_bias=0.0, stack=1, run_stack=1),
    live_stack=1, track=False, final_max=0.20, gate_fail='입구 정렬 실패',
)

SHELF = Target(
    key='shelf', name='선반', prefix='sdock',
    dock=dict(d_stop=6.3,      # 라이다-앞면 cm. 바구니가 선반 안, 바퀴가 바닥판 앞 끝 직전 (2026-11-27 확정)
              d_gate=30.0, d_backoff=45.0,
              look=15.0, k_w=1.0,   # 휘청임 줄인 값 (2026-11-27, run 12~)
              lat_bias=-0.7,        # 몸체가 가운데일 때 라이다 lat (2026-11-27 run 08 실측)
              stack=10, run_stack=1),
    live_stack=5, track=True, final_max=None, gate_fail='게이트 정렬 실패', extra_args=True,
)

TARGETS = {'v': V, 'shelf': SHELF}


def pick_target(argv=None, default=None):
    """명령줄에서 --target 만 먼저 읽는다 (대상에 따라 나머지 옵션의 기본값이 달라서)"""
    import argparse
    ap = argparse.ArgumentParser(add_help=False)
    ap.add_argument('--target', choices=list(TARGETS), default=default)
    known, _ = ap.parse_known_args(argv)
    if known.target is None:
        raise SystemExit('--target v 또는 --target shelf 를 정해 주세요')
    return TARGETS[known.target]
