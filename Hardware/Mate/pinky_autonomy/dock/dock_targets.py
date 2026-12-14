#!/usr/bin/env python3
"""
도킹 대상별 묶음 (2026-11-27 병합): 어떤 인식 함수·기본값·기록 파일을 쓸지

    v       : V자 스테이션 (V2, 한 변 18cm 90°)        — 기존 vdock_* 와 같은 동작
    shelf   : 선반 (폭 30 × 깊이 15cm, 라이다 높이에서 앞이 열림) — 기존 sdock_* 와 같은 동작
    bay     : 가운데 가림막(0.5cm)이 있는 선반의 한 칸 (안쪽 폭 약 14.25cm) — 2026-12-02 추가
              --bay left|right 로 칸을 고름 (선반을 정면에서 바라볼 때). 기록 bdock_*
    park    : 주차장 V 4개 나란히 (실물, 한 변 12.5cm 90°, 1~2cm 틈 → 꼭짓점 간격 약 18cm) — 2026-12-04 추가
              어느 방향이든 360° 로 찾고(기본 --search all), 빈 V 중 가장 가까운 V. 기록 pdock_*. park_core.py
    charger : 충전소 V 4개 나란히 (도면 칸 C1~C4 18.25cm, 축소 V 한 변 12.5cm 90°) — 2026-11-30 추가
              옆 오차가 가장 작은 V 를 고르고, 도킹 중에는 그 V 만 따라감

기본값을 바꾸려면 여기만 고치면 dock.py / dock_live.py / dock_offline.py 에 모두 반영된다.
"""
from dataclasses import dataclass, field

from dock_search import detect_any
from dock_draw import draw_shelf, draw_v
from park_core import RowParams, detect_v_row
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
    side_t: float = 1.0       # 선반 옆판 두께 기본값 cm (--side-t)

    vparams: dict = field(default_factory=dict)   # V 계열 인식 값 (VParams 기본값에서 바꿀 것만)

    # ---- 인식 ----
    def params(self, args, purpose):
        """purpose: 'dock' | 'live' | 'offline'"""
        if self.key == 'park':
            kw = dict(self.vparams)
            if getattr(args, 'pick_lat', 0) and args.pick_lat > 0:     # 12-14 충전 칸: 바로 뒤 V (옆 오차 최소)
                kw.update(pick='lateral', max_lat=args.pick_lat / 100.0, max_yaw=args.pick_yaw)
            return RowParams(angle_offset_deg=args.offset, **kw)
        if self.key in ('v', 'charger'):
            return VParams(angle_offset_deg=args.offset, **self.vparams)
        kw = dict(angle_offset_deg=args.offset, width=args.width / 100, depth=args.depth / 100,
                  open_front=args.front == 'open', side_t=args.side_t / 100)
        if self.key == 'bay':
            kw.update(divider_t=args.divider_t / 100, bay=args.bay)
        if purpose == 'dock':
            # 열린 선반 안으로 들어가면 옆판이 옆쪽(70° 넘게)에 보임
            kw['roi_deg'] = 85.0 if args.front == 'open' else 70.0
        return ShelfParams(**kw)

    def detect(self, ranges, angle_min, angle_inc, p, prev_apex=None, search='rear', hint=None, **bay_kw):
        """search='all': 앞·옆·뒤 어디서든 (처음엔 가장 가까운 대상, 도킹 중엔 그 대상을 따라감). dock_search.py
        hint (칸만, 12-09 --bay-id): 지도에서 계산한 지정 칸 (입구 x, y, 열린 방향 x, y). bay_kw: hint_max, info"""
        if self.key == 'park':      # park_core 는 360° 를 한 번에 봄
            return detect_v_row(ranges, angle_min, angle_inc, p, prev_apex=prev_apex)
        if self.key != 'bay':
            hint, bay_kw = None, {}
        if search == 'all':
            return detect_any(lambda r, a0, i0, q, prev_apex=None, **kw: self.detect(r, a0, i0, q, prev_apex=prev_apex, **kw),
                              ranges, angle_min, angle_inc, p, prev_apex=prev_apex, use_prev=self.key != 'v',
                              hint=hint, **bay_kw)
        if hint is not None or bay_kw:
            return detect_shelf(ranges, angle_min, angle_inc, p, prev_apex=prev_apex, hint=hint, **bay_kw)
        if self.key == 'v':
            return detect_v(ranges, angle_min, angle_inc, p)
        if self.key == 'charger':
            return detect_v(ranges, angle_min, angle_inc, p, prev_apex=prev_apex)
        return detect_shelf(ranges, angle_min, angle_inc, p, prev_apex=prev_apex)

    def draw(self, *a, **kw):
        return (draw_v if self.key in ('v', 'charger', 'park') else draw_shelf)(*a, **kw)

    # ---- 명령줄 ----
    def add_args(self, ap):
        if not self.extra_args:
            return
        ap.add_argument('--width', type=float, default=30.0, help='선반 폭 cm')
        ap.add_argument('--depth', type=float, default=15.0,
                        help='선반 깊이 cm. 열린 선반은 옆판 앞 모서리 → 뒤판 안쪽 면까지')
        ap.add_argument('--front', choices=['open', 'closed'], default='open',
                        help='open = 라이다 높이에 앞판 없는 열린 선반(뒤판+옆판으로 인식), closed = 앞면이 막힌 선반')
        ap.add_argument('--side-t', type=float, default=self.side_t, help='열린 선반 옆판 두께 cm')
        if self.key == 'bay':
            ap.add_argument('--bay', choices=['auto', 'left', 'right'], default='auto',
                            help='도킹할 칸: auto = 가장 가까운 빈 칸 (기본, 12-04), left/right = 선반을 정면에서 바라볼 때 왼쪽/오른쪽')
            ap.add_argument('--divider-t', type=float, default=0.5, help='가운데 가림막 두께 cm')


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

BAY = Target(
    key='bay', name='선반 칸', prefix='bdock',
    # 30cm 선반 가운데에 가림막 0.5cm → 칸 안쪽 폭 약 14.25cm (옆판 0.5cm). 바구니 8cm, 몸체(바퀴 포함) 11cm
    dock=dict(d_stop=6.8,      # 30cm 선반 확정값 6.3 은 몸체 뒤끝이 약 0.7cm 들어감 → 칸에서는 몸체 여유가 1.6cm 뿐이라
                               #   처음엔 0.5cm 덜 들어가게. 실측으로 조정 (바구니는 칸 안 약 10cm)
              d_gate=30.0, d_backoff=55.0,   # 재시도 때 더 멀리 빠져 정렬할 거리 확보 (45 → 55, 시뮬 12-02)
              gate_lat=1.5, gate_yaw=5.0,   # 바구니 좌우 여유 약 3cm → 정렬 검사를 30cm 선반(3cm, 6°)보다 좁게. 4° 는 옆 8cm 출발에서 재시도 2번 다 실패 (시뮬 12-02)
              look=15.0, k_w=1.0,
              lat_bias=-0.7,        # 로봇 몸체 값이라 30cm 선반과 같음
              stack=10, run_stack=1),
    live_stack=5, track=True, final_max=None, gate_fail='게이트 정렬 실패', extra_args=True, side_t=0.5,
)

CHARGER = Target(
    key='charger', name='충전 V', prefix='cdock',
    # 시뮬(Gazebo SMART FARM) 기준 시작값. 실물 충전소를 만들면 실측으로 다시 정할 것
    dock=dict(d_stop=11.0,     # 라이다-꼭짓점 cm. 시뮬 로봇(바구니 없음, 라이다→뒤 끝 6cm, 폭 8cm)은 10cm 에서 V 에 닿음
                               #   → 11cm (폐루프 시험 60/60, V 판까지 0.3~0.5cm 남음). 실물+바구니(라이다→16cm)는 약 21cm 로 다시 정할 것
              d_gate=30.0,     # 축소 V: 입구 깊이 8.8 + 로봇 뒤 끝 + 여유
              d_backoff=50.0,
              look=8.0, k_w=1.5,
              lat_bias=0.0, stack=1, run_stack=1),
    vparams=dict(pick='lateral',            # V 4개 중 정면(옆 오차 최소)
                 open_expected=94.0,         # 90° 로 만든 축소 V 가 시뮬 라이다에서 87~100° (평균 94.4) 로 보임
                 open_tol=8.0,
                 arm_min=0.08, arm_max=0.16, # 한 변 12.5cm → 보이는 길이 11.5~13.3cm
                 roi_deg=60.0,               # 정면 ±60° (±45° 는 꼭짓점 10~11cm 에서 변이 잘려 놓침)
                 grow_tol=0.004, end_skip=2,   # 변 끝에 붙은 옆 V·벽 점이 섞이지 않게 (C1·C4 각도 치우침 4° → 1.4°)
                 max_lat=0.09),              # 칸 간격 18.25cm 의 절반: 옆 칸 V 는 고르지 않음
    live_stack=1, track=True, final_max=0.25, gate_fail='입구 정렬 실패',
)

PARK = Target(
    key='park', name='주차 V', prefix='pdock',
    # 실물 V 4개 (한 변 12.5cm, 90°, 입구 폭 약 17.7 · 깊이 약 8.8cm), 틈 1~2cm. 바구니(라이다 → 16.8cm, 폭 8cm)
    dock=dict(d_stop=20.5,     # 라이다-꼭짓점 cm. 실측(12-07 pdock_meas m01·m02): 바구니가 V 에 닿음 18.6, 1cm 앞 19.6.
                               #   정지 명령 뒤 약 1cm 더 밀림(선반 실측) → 명령 20.5 면 약 19.5 에 섬 = 닿기 약 1cm 전 (V 고정 안 됨)
              d_gate=30.0,     # 바구니 끝이 입구 약 4cm 앞일 때 정렬 검사
              d_backoff=50.0,
              gate_lat=2.5, gate_yaw=8.0,   # 입구 반폭 8.85 − 바구니 반폭 4 = 옆 4.8cm 여유. 8° 면 바구니 끝이 2.3cm 더 돌아도 들어감
                                            #   (5° 는 40cm 출발 옆 5cm 에서 재시도 2번 다 실패, 시뮬 12-04)
              look=10.0, k_w=1.2,   # 선반(15, 1.0)과 V(8, 1.5) 사이. 정렬 검사까지 거리가 짧아(30cm) 더 빨리 맞춤 (시뮬 끝 각도 ≤3°)
              lat_bias=-0.7,        # 로봇 몸 값 (선반 실측)
              stack=10, run_stack=1,
              search='all'),        # 어느 방향이든 360° (12-04 요청)
    vparams=dict(),
    live_stack=5, track=True, final_max=None, gate_fail='입구 정렬 실패',
)

TARGETS = {'v': V, 'shelf': SHELF, 'bay': BAY, 'charger': CHARGER, 'park': PARK}


def pick_target(argv=None, default=None):
    """명령줄에서 --target 만 먼저 읽는다 (대상에 따라 나머지 옵션의 기본값이 달라서)"""
    import argparse
    ap = argparse.ArgumentParser(add_help=False)
    ap.add_argument('--target', choices=list(TARGETS), default=default)
    known, _ = ap.parse_known_args(argv)
    if known.target is None:
        raise SystemExit('--target v, shelf, bay, charger 중 하나를 정해 주세요')
    return TARGETS[known.target]
