#!/usr/bin/env python3
"""
오케스트레이터 시험 — ROS 없이 가짜 로봇으로 (PC·로봇 어디서나: python3 orch_test.py)

가짜 세계: 좁은 길이 x=0.50 을 따라 y=0.45~1.35 (끝에 카펫 → NO_PATH)
  - Nav2: 목표를 받으면 (거리/0.15 + 1)초 뒤 목표 근처(위치 ±3cm, yaw ±10°)에 도착
  - 비전: 하트비트가 1초 안에 왔으면 0.06m/s 로 통로 따라 주행, 상태 문자열은 실제 노드와 같은 형식
매 0.1초마다 '동시 주행 금지' 를 검사: Nav2 목표가 살아 있을 때 비전이 켜지거나, 비전 주행 중 Nav2 목표가 나가면 실패
"""
import math
import random

import orch_core as core

DT = 0.1
CORRIDOR_X, CORRIDOR_Y0, CORRIDOR_Y1 = 0.50, 0.45, 1.35


class Violation(Exception):
    pass


class FakeIO:
    def __init__(self, seed=0, vision_alive=True, nav_outcome='SUCCEEDED', blocked_at=None,
                 nav_server=True, dock_alive=True, dock_result='DONE', dock_secs=6.0, dock_deaf=False,
                 dock_bays=None, dock_states=None):
        self.rng = random.Random(seed)
        self.t = 0.0
        self.x, self.y, self.yaw = 0.0, 0.0, 0.0
        self.vision_alive = vision_alive
        self.nav_outcome = nav_outcome
        self.blocked_at = blocked_at          # 이 y 에서 BLOCKED (장애물)
        self.nav_server = nav_server
        self.nav_goal, self.nav_done_t, self.nav_state = None, None, None
        self.enable_t = -10.0
        self.v_text, self.v_t = None, -10.0
        self.last_vstatus_emit = -10.0
        self.cmd_lin, self.cmd_ang = 0.0, 0.0
        self.cancels = 0
        self.clears = 0
        # 가짜 도킹 노드 (dock.py --remote 흉내)
        self.dock_alive, self.dock_result, self.dock_secs, self.dock_deaf = dock_alive, dock_result, dock_secs, dock_deaf
        self.d_req, self.d_state, self.d_on, self.d_en_t, self.d_start = 5, 'IDLE', False, -10.0, None
        self.d_text, self.d_t = None, -10.0
        self.dock_runs = 0
        # 지정 칸 (12-09): dock_bays = 도킹 노드 bays.yaml 칸 이름들 (None = 칸 모드 아님, 상태에 bay= 없음)
        self.dock_bays, self.d_bay, self.d_bay_at_start = dock_bays, '-', None
        self.dock_states = dock_states or ['APPROACH']   # 도킹 중 상태 차례 (복도 모드 흉내)
        self.logs = []
        self.max_simul = 0

    # ---- io 인터페이스 ----
    def pose(self):
        return self.x, self.y, self.yaw

    def nav_ready(self):
        return self.nav_server

    def nav_active(self):
        return self.nav_state == 'ACTIVE'

    def vision_driving(self):
        return self.vision_alive and self.t - self.enable_t < 1.0

    def nav_send(self, x, y, yaw):
        if self.dock_driving():
            raise Violation(f't={self.t:.1f} 도킹 중에 Nav2 목표 전송')
        if self.vision_driving():
            raise Violation(f't={self.t:.1f} 비전 주행 중에 Nav2 목표 전송')
        d = math.hypot(x - self.x, y - self.y)
        self.nav_goal = (x, y, yaw)
        self.nav_done_t = self.t + d / 0.15 + 1.0
        self.nav_state = 'ACTIVE'

    def nav_result(self):
        return None if self.nav_state == 'ACTIVE' else self.nav_state

    def nav_cancel(self):
        self.cancels += 1
        if self.nav_state == 'ACTIVE':
            self.nav_state = 'CANCELED'

    def clear_costmaps(self):
        self.clears += 1

    def vision_enable(self, on):
        if on and self.nav_active():
            raise Violation(f't={self.t:.1f} Nav2 목표가 살아 있는데 비전 켜기')
        self.enable_t = self.t if on else -10.0

    def vision_status(self):
        if self.v_text is None:
            return None, math.inf
        return self.v_text, self.t - self.v_t

    def dock_bay(self, name):
        if self.dock_bays is None or self.dock_driving():
            return
        self.d_bay = name if name in self.dock_bays else '!' + name

    def dock_enable(self, on):
        if self.dock_deaf:
            return
        if on:
            if not self.d_on:
                if self.nav_active() or self.vision_driving():
                    raise Violation(f't={self.t:.1f} Nav2/비전 중에 도킹 시작')
                self.d_on = True
                self.d_req += 1
                if self.d_state in ('IDLE', 'DONE', 'FAIL'):
                    self.d_state, self.d_start = self.dock_states[0], self.t
                    self.d_bay_at_start = self.d_bay
                    self.dock_runs += 1
            self.d_en_t = self.t
        else:
            self.d_on = False
            if self.d_state not in ('IDLE', 'DONE', 'FAIL'):
                self.d_state = 'FAIL'

    def dock_driving(self):
        return self.d_state in ('APPROACH', 'ROTATE', 'FINAL', 'BACKOFF', 'TURN90', 'SLIDE', 'SHIFT')

    def dock_status(self):
        return (self.d_text, self.t - self.d_t) if self.d_text else (None, math.inf)

    def cmd(self, lin, ang):
        if (lin or ang) and (self.nav_active() or self.vision_driving() or self.dock_driving()):
            raise Violation(f't={self.t:.1f} Nav2/비전이 움직이는 중 직접 회전 명령')
        self.cmd_lin, self.cmd_ang = lin, ang

    def log(self, text):
        self.logs.append(f'{self.t:6.1f} {text}')

    # ---- 세계 진행 ----
    def step(self):
        self.t += DT
        # 가짜 도킹 노드
        if self.dock_alive:
            if self.d_on and self.t - self.d_en_t > 1.0:
                self.d_on = False
                if self.dock_driving():
                    self.d_state = 'FAIL'
            if self.dock_driving() and self.t - self.d_start >= self.dock_secs:
                self.d_state = self.dock_result
            elif self.dock_driving():                  # 복도 모드 상태 차례대로
                k = int((self.t - self.d_start) / self.dock_secs * len(self.dock_states))
                self.d_state = self.dock_states[min(k, len(self.dock_states) - 1)]
            bay = f' bay={self.d_bay}' if self.dock_bays is not None else ''
            self.d_text = f'{self.d_state} req={self.d_req} run=1{bay} dist=20.0 lat=+0.1 yaw=-0.5 | ' + \
                ('접촉(멈춤 감지)' if self.d_state == 'DONE' else '입구 정렬 실패' if self.d_state == 'FAIL' else '')
            self.d_t = self.t
        # Nav2
        if self.nav_state == 'ACTIVE' and self.t >= self.nav_done_t:
            if self.nav_outcome == 'SUCCEEDED':
                gx, gy, gyaw = self.nav_goal
                self.x = gx + self.rng.uniform(-0.03, 0.03)
                self.y = gy + self.rng.uniform(-0.03, 0.03)
                self.yaw = core.wrap(gyaw + math.radians(self.rng.uniform(-10, 10)))
            self.nav_state = self.nav_outcome
        # 직접 명령 (align)
        if not self.nav_active() and not self.vision_driving():
            self.yaw = core.wrap(self.yaw + self.cmd_ang * DT)
            self.x += self.cmd_lin * DT * math.cos(self.yaw)
            self.y += self.cmd_lin * DT * math.sin(self.yaw)
        # 비전 노드 (약 7Hz 로 상태 발행)
        if self.vision_alive and self.t - self.last_vstatus_emit >= 0.14:
            self.last_vstatus_emit = self.t
            driving = self.vision_driving()
            if self.blocked_at is not None and self.y >= self.blocked_at:
                state = 'BLOCKED'
            elif CORRIDOR_Y0 - 0.3 <= self.y <= CORRIDOR_Y1:
                state = 'GO'
            else:
                state = 'NO_PATH'
            if driving and state == 'GO':
                # 통로 가운데로 붙으며 직진 (아주 단순화)
                self.yaw = core.wrap(self.yaw + 0.5 * core.wrap(math.pi / 2 - self.yaw)
                                     + 0.8 * (CORRIDOR_X - self.x))
                step = 0.06 * 0.14
                self.x += step * math.cos(self.yaw)
                self.y += step * math.sin(self.yaw)
            self.v_text = f'{"DRIVING" if driving else "PAUSED"} {state} err=+0.00 lin=0.000'
            self.v_t = self.t


def run(route, io, max_t=300.0, abort_at=None, start_at=0, bays=None):
    segs = core.build_segments(route, bays)
    m = core.Mission(segs, start_at=start_at)
    r = core.RUNNING
    while io.t < max_t:
        if abort_at is not None and io.t >= abort_at:
            m.abort(io)
            return 'ABORT', m
        r = m.tick(io, io.t)
        if r != core.RUNNING:
            return r, m
        io.step()
    return 'TIMEOUT', m


ROUTE = [
    dict(type='nav', name='입구 앞', x=0.50, y=0.20, yaw=90),
    dict(type='align', name='정렬', yaw=90),
    dict(type='vision', name='좁은길', exit=[0.50, 1.40], exit_radius=0.10, timeout=60),
    dict(type='nav', name='출구 뒤', x=0.50, y=1.80, yaw=90),
]

failures = []


def expect(name, cond, detail=''):
    print(f'  {"OK  " if cond else "FAIL"} {name} {detail}')
    if not cond:
        failures.append(name)


def summary(m):
    return ' | '.join(f'{i + 1}.{k} {r} {dt:.1f}s {n}' for i, k, nm, r, dt, n in m.results)


print('1) 정상 경로 (seed 20개): nav → align → vision(exit) → nav')
ok = 0
for seed in range(20):
    io = FakeIO(seed)
    r, m = run(ROUTE, io)
    good = r == core.DONE and [x[3] for x in m.results] == [core.DONE] * 4
    ok += good
    if seed == 0 or not good:
        print('    ', r, summary(m))
expect('20/20 DONE', ok == 20, f'({ok}/20)')
io = FakeIO(0)
run(ROUTE, io)
expect('costmap 비우기 2번 (nav 구간마다)', io.clears == 2, f'({io.clears})')

print('2) exit 없이 NO_PATH 로 종료')
route2 = [dict(r) for r in ROUTE]
route2[2] = dict(type='vision', name='좁은길')
io = FakeIO(1)
r, m = run(route2, io)
expect('DONE', r == core.DONE, summary(m))
expect('vision 끝 이유 = NO_PATH', 'NO_PATH' in m.results[2][5])

print('3) 통로 안 장애물 BLOCKED → 실패, 비전 꺼짐, 다음 nav 안 감')
io = FakeIO(2, blocked_at=0.8)
r, m = run(ROUTE, io)
expect('FAIL', r == core.FAIL, summary(m))
expect('BLOCKED 로 실패', 'BLOCKED' in m.results[-1][5])
expect('비전 하트비트 꺼짐', not io.vision_driving())
expect('Nav2 목표 1번만 (마지막 nav 안 감)', len(m.results) == 3)

print('4) 비전 노드가 안 켜져 있음 → 빠르게 실패')
io = FakeIO(3, vision_alive=False)
r, m = run(ROUTE, io)
expect('FAIL', r == core.FAIL, summary(m))
expect('2초 안에 실패', m.results[-1][4] < 2.5, f'({m.results[-1][4]:.1f}s)')

print('5) Nav2 실패(ABORTED) → 미션 중단, 비전 안 켬')
io = FakeIO(4, nav_outcome='ABORTED')
r, m = run(ROUTE, io)
expect('FAIL', r == core.FAIL, summary(m))
expect('1번 구간에서 멈춤', len(m.results) == 1)

print('6) Nav2 서버 없음 → 5초 뒤 실패')
io = FakeIO(5, nav_server=False)
r, m = run(ROUTE, io)
expect('FAIL', r == core.FAIL and 'Nav2 액션 서버' in m.results[-1][5], summary(m))

print('7) 중단(Ctrl+C) — Nav2 중 / 비전 중')
io = FakeIO(6)
r, m = run(ROUTE, io, abort_at=2.0)
expect('Nav2 중 중단 → 취소 요청', r == 'ABORT' and io.cancels == 1, f'(cancels={io.cancels})')
io = FakeIO(6)
r, m = run(ROUTE, io, abort_at=10.0)
expect('비전 중 중단 → 하트비트 꺼짐', r == 'ABORT' and m.results[-1][1] == 'vision' and not io.vision_driving(),
       summary(m))

print('8) --start-at 3 (비전부터): 이미 입구에 있다고 보고 시작')
io = FakeIO(7)
io.x, io.y, io.yaw = 0.50, 0.20, math.pi / 2
r, m = run(ROUTE, io, start_at=2)
expect('DONE, 구간 2개', r == core.DONE and len(m.results) == 2, summary(m))

print('9) 경로 파일 검사')
for bad, why in [([dict(type='nav', x=0, y=0)], 'yaw 빠짐'),
                 ([dict(type='nav', x=0, y=0, yaw=0, tolerance=1)], '모르는 항목'),
                 ([dict(type='fly')], '모르는 type'),
                 ([dict(type='vision', exit=[1])], 'exit 형식'),
                 ([], '빈 목록')]:
    try:
        core.build_segments(bad)
        expect(f'에러: {why}', False)
    except ValueError as e:
        expect(f'에러: {why}', True, f'→ {e}')
frames, segs = core.load_route('route_example.yaml')
expect('route_example.yaml 읽기', len(segs) == 4 and frames['base'] == 'base_footprint')

print('10) drive 구간: 비전 뒤 15cm 직진 → 다음 nav')
route_d = [dict(r) for r in ROUTE]
route_d.insert(3, dict(type='drive', name='통로 빠져나오기', dist=0.15))
io = FakeIO(9)
r, m = run(route_d, io)
expect('DONE, 구간 5개', r == core.DONE and len(m.results) == 5, summary(m))
d = m.results[3]
expect('drive 약 15cm', d[1] == 'drive' and d[3] == core.DONE and '+1' in d[5], d[5])
for bad in ([dict(type='drive', dist=0)], [dict(type='drive', dist=0.8)]):
    try:
        core.build_segments(bad)
        expect(f'drive 잘못된 dist 에러 {bad[0]["dist"]}', False)
    except ValueError:
        expect(f'drive 잘못된 dist 에러 {bad[0]["dist"]}', True)

print('11) dock 구간')
route_k = [dict(type='nav', name='충전소 앞', x=1.94, y=2.33, yaw=-90), dict(type='align', yaw=-90),
           dict(type='dock', name='C2 도킹', target='C2'), dict(type='wait', sec=2),
           dict(type='drive', name='빠져나오기', dist=0.2), dict(type='nav', name='복귀', x=0.43, y=0.2, yaw=0)]
io = FakeIO(10); io.x, io.y = 1.5, 1.5
r, m = run(route_k, io)
expect('정상: DONE, 6구간', r == core.DONE and len(m.results) == 6, summary(m))
expect('도킹 1회, 하트비트 꺼짐', io.dock_runs == 1 and not io.d_on)
expect('도킹 결과 메시지', '접촉' in m.results[2][5], m.results[2][5])
io = FakeIO(11, dock_result='FAIL'); io.x, io.y = 1.5, 1.5
r, m = run(route_k, io)
expect('도킹 FAIL → 미션 FAIL, 3구간에서 멈춤', r == core.FAIL and len(m.results) == 3 and '입구 정렬' in m.results[-1][5],
       summary(m))
io = FakeIO(12, dock_alive=False); io.x, io.y = 1.5, 1.5
r, m = run(route_k, io)
expect('도킹 노드 없음 → 빠르게 FAIL', r == core.FAIL and m.results[-1][4] < 2.0, summary(m))
io = FakeIO(13, dock_deaf=True); io.x, io.y = 1.5, 1.5
r, m = run(route_k, io)
expect('요청 못 받음 → FAIL', r == core.FAIL and '요청을 받지 않음' in m.results[-1][5], summary(m))
io = FakeIO(14, dock_secs=200); io.x, io.y = 1.5, 1.5
rk = [dict(r) for r in route_k]; rk[2] = dict(type='dock', timeout=10)
r, m = run(rk, io)
expect('도킹 시간 초과 → FAIL, 노드도 멈춤', r == core.FAIL and '시간 초과' in m.results[-1][5] and io.d_state == 'FAIL',
       summary(m))
io = FakeIO(15, dock_secs=200); io.x, io.y = 1.5, 1.5
r, m = run(route_k, io, abort_at=20)
expect('도킹 중 중단 → 노드 FAIL(중지)', r == 'ABORT' and io.d_state == 'FAIL', summary(m))

print('13) 지정 칸 (bay 구간·dock bay, 12-09)')
BAYS = {'S4': (3.091, 2.437, -2.685), 'S11': (2.780, 2.202, 0.460)}
segs = core.build_segments([dict(type='bay', bay='S11')], BAYS)
x, y, yaw = core.bay_stage(BAYS, 'S11', 0.20)
expect('bay → nav + dock 두 구간', [s.kind for s in segs] == ['nav', 'dock'] and segs[1].p['bay'] == 'S11',
       str([(s.kind, s.name) for s in segs]))
expect('칸 앞 = 입구에서 열린 방향 20cm, 방향 = 통로 방향(열린 방향 + 90°)', abs(segs[0].p['x'] - x) < 1e-3
       and abs(segs[0].p['y'] - y) < 1e-3 and abs(segs[0].p['axis'] - (math.degrees(0.460) + 90)) < 0.01
       and abs(math.hypot(x - 2.780, y - 2.202) - 0.20) < 1e-6, f'({segs[0].p["x"]}, {segs[0].p["y"]}, axis {segs[0].p["axis"]})')
for (sx, sy), want in (((x + 0.5 * math.cos(0.460 + math.pi / 2), y + 0.5 * math.sin(0.460 + math.pi / 2)), 0.460 - math.pi / 2),
                       ((x - 0.5 * math.cos(0.460 + math.pi / 2), y - 0.5 * math.sin(0.460 + math.pi / 2)), 0.460 + math.pi / 2)):
    io = FakeIO(30); io.x, io.y = sx, sy
    sg = core.build_segments([dict(type='bay', bay='S11')], BAYS)[0]
    sg.start(io, 0.0)
    expect('통로 방향은 들어오는 쪽으로 (앞으로 가며 그대로 섬)', abs(core.wrap(sg.goal[2] - want)) < 1e-3,
           f'{math.degrees(sg.goal[2]):.1f}° (기대 {math.degrees(core.wrap(want)):.1f}°)')
segs = core.build_segments([dict(type='bay', bay='S11', heading='out')], BAYS)
expect('heading: out → 칸을 등진 방향', abs(segs[0].p['yaw'] - math.degrees(0.460)) < 0.01)
segs = core.build_segments([dict(type='bay', bay='S4', heading='out', align=True, stage=0.18)], BAYS)
expect('align: True → nav + align + dock', [s.kind for s in segs] == ['nav', 'align', 'dock'])
for bad, why in (([dict(type='bay', bay='S99')], 'bays.yaml 에 없음'), ([dict(type='bay', bay='S4', foo=1)], '모르는 항목'),
                 ([dict(type='bay')], 'bay 가 필요')):
    try:
        core.build_segments(bad, BAYS)
        expect(f'잘못된 bay 구간 에러 ({why})', False)
    except ValueError as e:
        expect(f'잘못된 bay 구간 에러 ({why})', why in str(e), str(e))
try:
    core.build_segments([dict(type='bay', bay='S4')], None)
    expect('bays 파일 없이 bay 구간 → 에러', False)
except ValueError as e:
    expect('bays 파일 없이 bay 구간 → 에러', 'bays' in str(e), str(e))
route_b = [dict(type='nav', name='출발', x=2.5, y=2.0, yaw=0), dict(type='bay', bay='S11'), dict(type='wait', sec=1),
           dict(type='drive', name='빠져나오기', dist=0.15)]
io = FakeIO(20, dock_bays=['S4', 'S11'], dock_states=['TURN90', 'SLIDE', 'ROTATE', 'APPROACH', 'FINAL'], dock_secs=10)
io.x, io.y = 1.5, 1.5
r, m = run(route_b, io, bays=BAYS)
expect('정상: 출발 → S11 앞 → S11 도킹(복도 상태 지나감) → 대기 → 빠져나오기', r == core.DONE and len(m.results) == 5, summary(m))
expect('도킹 노드가 S11 로 바꾼 뒤 시작', io.d_bay_at_start == 'S11' and io.dock_runs == 1, f'{io.d_bay_at_start}')
io = FakeIO(21, dock_bays=['S4'])
io.x, io.y = 1.5, 1.5
r, m = run(route_b, io, bays=BAYS)
expect('도킹 노드 bays.yaml 에 없는 칸 → 요청 전에 FAIL', r == core.FAIL and io.dock_runs == 0 and '없음' in m.results[-1][5],
       summary(m))
io = FakeIO(22)          # 칸 모드 아닌 도킹 노드 (상태에 bay= 없음)
io.x, io.y = 1.5, 1.5
r, m = run(route_b, io, bays=BAYS)
expect('칸 모드 아닌 도킹 노드 → 요청 전에 FAIL', r == core.FAIL and io.dock_runs == 0 and 'target bay' in m.results[-1][5],
       summary(m))
io = FakeIO(23, dock_states=['TURN90', 'SLIDE', 'SHIFT', 'ROTATE'], dock_secs=8)
io.x, io.y = 1.5, 1.5
r, m = run(route_k, io)
expect('칸 지정 없는 dock 구간도 복도 상태(TURN90·SLIDE·SHIFT) 통과', r == core.DONE, summary(m))

print('12) 동시 주행 검사기 자체가 동작하는지')
io = FakeIO(8)
io.nav_send(1, 1, 0)
try:
    io.vision_enable(True)
    expect('Nav2 중 비전 켜면 잡힘', False)
except Violation:
    expect('Nav2 중 비전 켜면 잡힘', True)

print('\n로그 예 (1번 seed 0):')
io = FakeIO(0)
run(ROUTE, io)
print('\n'.join('   ' + s for s in io.logs))
print('\n결과:', '모두 통과' if not failures else f'실패 {failures}')
raise SystemExit(1 if failures else 0)
