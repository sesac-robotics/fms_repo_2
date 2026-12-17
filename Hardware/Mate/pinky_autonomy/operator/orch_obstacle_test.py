#!/usr/bin/env python3
"""
라이다 정지 → (기다림 | 비전 비켜 가기) → Nav2 다시 — ROS 없이 가짜 로봇으로 (12-16, python3 orch_obstacle_test.py)

가짜 세계: x 축 따라 곧은 통로. 장애물 하나 (x = obs_x, 사라지는 시각 obs_gone)
  - Nav2: 목표를 받으면 0.15 m/s 로 목표 쪽 직진 (through 면 경유 지점 차례로)
  - 라이다 감시 (obstacle_*): Nav2 가 가는 중 장애물이 로봇 앞 25cm 안이면 '진행 경로의 장애물 감지'
    scan_delay=(t0, t1) 이면 그동안 '라이다 수신 지연'
  - 비전 노드 (--avoid-planner 흉내): 하트비트 1초 안이면 0.05 m/s 로 장애물 옆을 지나감.
    장애물 뒤 avoid_past m 까지 가면 상태 'DONE …' (스스로 섬). vision_mode='stuck' 이면 계속 BLOCKED,
    'limit' 이면 0.4m 가서 LIMIT
매 0.1초 '동시 주행 금지' 검사: Nav2 가 가는 중 비전이 켜지거나, 비전 주행 중 Nav2 목표 · 직접 명령이 나가면 실패
"""
import math

import orch_core as core

DT = 0.1
REASON = '진행 경로의 장애물 감지'


class Violation(Exception):
    pass


class FakeIO:
    def __init__(self, obs_x=None, obs_gone=None, vision_mode='pass', avoid_past=0.35, scan_delay=None):
        self.t = 0.0
        self.x, self.y, self.yaw = 0.0, 0.0, 0.0
        self.obs_x, self.obs_gone = obs_x, obs_gone
        self.vision_mode, self.avoid_past, self.scan_delay = vision_mode, avoid_past, scan_delay
        self.goals = []                # Nav2 가 아직 갈 점들 [(x, y, yaw)]
        self.nav_state = None
        self.sent = []                 # 보낸 목표 기록 [[(x, y), …]]
        self.cancels = self.clears = 0
        self.watch, self.clear_since, self.last = None, None, None
        self.enable_t, self.v_text, self.v_t, self.v_start, self.v_done = -10.0, None, -10.0, None, None
        self.v_runs = 0
        self.warm_ts = []              # 12-17 jiu: 준비 신호 보낸 시각
        self.logs = []

    # ---- io ----
    def pose(self):
        return self.x, self.y, self.yaw

    def nav_ready(self, through=False):
        return True

    def nav_active(self):
        return self.nav_state == 'ACTIVE'

    def _send(self, poses):
        if self.vision_driving():
            raise Violation(f't={self.t:.1f} 비전 주행 중 Nav2 목표')
        self.goals = list(poses)
        self.sent.append([(round(p[0], 2), round(p[1], 2)) for p in poses])
        self.nav_state = 'ACTIVE'

    def nav_send(self, x, y, yaw):
        self._send([(x, y, yaw)])

    def nav_send_through(self, poses):
        self._send(poses)

    def nav_remaining(self):
        return len(self.goals) if self.nav_active() else None

    def nav_result(self):
        return None if self.nav_state == 'ACTIVE' else self.nav_state

    def nav_cancel(self):
        self.cancels += 1
        if self.nav_active():
            self.nav_state = 'CANCELED'

    def clear_costmaps(self):
        self.clears += 1

    def obstacle_present(self):
        return self.obs_x is not None and (self.obs_gone is None or self.t < self.obs_gone)

    def _reason(self):
        if self.scan_delay and self.scan_delay[0] <= self.t < self.scan_delay[1]:
            return '라이다 수신 지연'
        if self.obstacle_present() and 0.0 < self.obs_x - self.x <= 0.25:
            return REASON
        return None

    def obstacle_watch(self, goal):
        self.watch, self.clear_since = goal, None

    def obstacle_check(self, now):
        if self.watch is None:
            return None
        self.last = self._reason()
        return self.last

    def obstacle_clear(self, now):
        if self.watch is None:
            return False
        self.last = self._reason()
        if self.last:
            self.clear_since = None
            return False
        self.clear_since = self.clear_since if self.clear_since is not None else self.t
        return self.t - self.clear_since >= 0.8

    def obstacle_is_object(self):
        return self.last == REASON

    def obstacle_hit_xy(self):
        return (self.obs_x, 0.0) if (self.last == REASON and self.obstacle_present()) else None

    def vision_driving(self):
        return self.t - self.enable_t < 1.0 and self.v_done is None

    def vision_warm(self, on):
        if on and self.nav_active():
            raise Violation(f't={self.t:.1f} Nav2 가 가는 중 비전 준비')
        if on:
            self.warm_ts.append(round(self.t, 2))

    def vision_enable(self, on):
        if on and self.nav_active():
            raise Violation(f't={self.t:.1f} Nav2 가 가는 중 비전 켜기')
        if on:
            if self.t - self.enable_t >= 1.0:    # 새로 켬
                self.v_start, self.v_done, self.v_from = self.t, None, self.x
                self.v_runs += 1
            self.enable_t = self.t
        else:
            self.enable_t, self.v_done = -10.0, None

    def vision_status(self):
        return (self.v_text, self.t - self.v_t) if self.v_text else (None, math.inf)

    def cmd(self, lin, ang):
        if (lin or ang) and (self.nav_active() or self.vision_driving()):
            raise Violation(f't={self.t:.1f} Nav2/비전 중 직접 명령')

    def log(self, text):
        self.logs.append(f'{self.t:6.1f} {text}')

    # ---- 세계 ----
    def step(self):
        self.t += DT
        if self.nav_active():
            gx, gy, gyaw = self.goals[0]
            d = math.hypot(gx - self.x, gy - self.y)
            step = 0.15 * DT
            if self.obstacle_present() and self.x < self.obs_x and self.x + step > self.obs_x - 0.06:
                step = max(0.0, self.obs_x - 0.06 - self.x)     # Nav2 도 결국 장애물 앞에서 막힘
            if d <= step:
                self.x, self.y, self.yaw = gx, gy, gyaw
                self.goals.pop(0)
                if not self.goals:
                    self.nav_state = 'SUCCEEDED'
            else:
                self.x += step * (gx - self.x) / d
                self.y += step * (gy - self.y) / d
        mode, state = 'PAUSED', 'GO'
        if self.v_done:
            mode, state = self.v_done, 'BLOCKED'
        elif self.vision_driving() and self.t - self.v_start > 0.3:
            mode = 'DRIVING'
            if self.vision_mode == '025':        # 12-16 044: 025 온보드 주행 흉내 — 처음 1초 WAITING, DONE 안 보냄, 지나면 GO
                if self.t - self.v_start < 1.3:
                    mode, state = 'WAITING', 'BLOCKED'
                else:
                    self.x += 0.05 * DT
                    state = ('AVOID' if self.x < self.obs_x else 'PASS' if self.x < self.obs_x + 0.25 else 'GO')
            elif self.vision_mode == 'stuck':
                state = 'BLOCKED'
            else:
                self.x += 0.05 * DT
                state = 'AVOID' if self.obs_x is not None and self.x < self.obs_x else 'PASS'
                if self.vision_mode == 'limit' and self.x - self.v_from >= 0.4:
                    self.v_done = 'LIMIT'
                elif self.vision_mode == 'pass' and self.obs_x is not None and self.x >= self.obs_x + self.avoid_past:
                    self.v_done = 'DONE'
        self.v_text, self.v_t = f'{mode} {state} err=+0.00 lin=0.050 ang=+0.00', self.t


def run(specs, io, max_t=200.0):
    segs = core.build_segments(specs)
    i, results = 0, []
    segs[0].start(io, io.t)
    while io.t < max_t:
        r = segs[i].tick(io, io.t)
        if r != core.RUNNING:
            results.append((segs[i].name, r, segs[i].note))
            if r == core.FAIL or i == len(segs) - 1:
                break
            i += 1
            segs[i].start(io, io.t)
        io.step()
    return results


FAILS = []


def expect(name, cond, detail=''):
    print(f'  {"OK  " if cond else "FAIL"} {name}' + (f'  ({detail})' if not cond or detail else ''))
    if not cond:
        FAILS.append(name)


NAV = dict(type='nav', name='끝', x=1.5, y=0.0, yaw=0, clear_costmaps=False, obstacle=True, avoid=True,
           obstacle_wait=2.0, obstacle_timeout=12.0)


def main():
    print('A. 장애물이 1초 뒤 치워짐 → 비전 없이 Nav2 다시')
    io = FakeIO(obs_x=0.8, obs_gone=4.7)    # 3.7초에 섬 → 1초 뒤 치워짐
    res = run([NAV], io)
    expect('DONE', res and res[-1][1] == core.DONE, res)
    expect('비전 안 씀', io.v_runs == 0, io.v_runs)
    expect('목표 2번 (처음 + 다시)', len(io.sent) == 2, io.sent)
    expect('취소 1번', io.cancels == 1, io.cancels)

    print('B. 장애물이 그대로 → 2초 기다린 뒤 비켜 가기 → DONE → Nav2 다시 → 도착')
    io = FakeIO(obs_x=0.8)
    res = run([NAV], io)
    expect('DONE', res and res[-1][1] == core.DONE, res)
    expect('비전 1번', io.v_runs == 1, io.v_runs)
    expect('목표 2번', len(io.sent) == 2, io.sent)
    expect('비켜 간 뒤 costmap 비움', io.clears >= 1, io.clears)
    expect('도착 x=1.5', abs(io.x - 1.5) < 1e-6, io.x)
    blk = [l for l in io.logs if '라이다 정지' in l]
    av = [l for l in io.logs if '비켜 가기' in l]
    expect('기다림 ≥ 2초', blk and av and float(av[0].split()[0]) - float(blk[0].split()[0]) >= 2.0, (blk[:1], av[:1]))

    print('B2. (12-16 044) 025 온보드 주행: WAITING 뒤 비켜 지남 · DONE 안 보냄 → 오케스트레이터가 지남(몸 뒤끝) · GO 보고 끝 → Nav2 다시')
    io = FakeIO(obs_x=0.8, vision_mode='025')
    res = run([NAV], io)
    expect('DONE', res and res[-1][1] == core.DONE, res)
    expect('비전 1번', io.v_runs == 1, io.v_runs)
    end = [l for l in io.logs if '비켜 가기 끝' in l]
    expect('오케스트레이터 판단 (지남 · 비전 GO)', bool(end) and '비전 GO' in end[0], end[:1] or io.logs[-6:])
    expect('Nav2 다시 보낸 자리는 몸 뒤끝이 물체를 지난 뒤', len(io.sent) >= 2 and io.sent and
           any('남은 경로' in l or '목표 다시' in l for l in io.logs), io.sent)

    print('B3. (12-16 F2) 비켜 가기 2번 다 실패, 그 뒤 8초 만에 치워짐 → 비켜 가던 시간은 obstacle_timeout(12s) 에 안 세서 DONE')
    io = FakeIO(obs_x=0.8, vision_mode='stuck')
    t_fail = []
    orig_log = io.log
    def log2(text, io=io, t_fail=t_fail):
        orig_log(text)
        if '비켜 가기 실패' in text:
            t_fail.append(io.t)
            if len(t_fail) == 2:
                io.obs_gone = io.t + 8.0
    io.log = log2
    res = run([dict(NAV, obstacle_timeout=12.0)], io)
    expect('비켜 가기 2번 실패 뒤 치워짐 → DONE (예전: 서 있던 · 비켜 간 시간 합쳐 12초 넘어 FAIL)',
           len(t_fail) == 2 and res and res[-1][1] == core.DONE, (t_fail, res))

    print('C. 비켜 가기 계속 BLOCKED (틈 없음) → 2번 시도 뒤 FAIL (obstacle_timeout)')
    io = FakeIO(obs_x=0.8, vision_mode='stuck')
    res = run([dict(NAV, obstacle_timeout=30.0)], io)
    expect('FAIL', res and res[-1][1] == core.FAIL, res)
    expect('비전 2번', io.v_runs == 2, io.v_runs)
    expect('이유에 비켜 가기 실패', res and '비켜 가기 2번 실패' in res[-1][2], res[-1][2] if res else '')

    print('D. 장애물이 목표 바로 앞 (남은 < 30cm) → 비켜 가지 않고 기다리다 FAIL')
    io = FakeIO(obs_x=1.45)
    res = run([dict(NAV, obstacle_timeout=5.0)], io)
    expect('FAIL', res and res[-1][1] == core.FAIL, res)
    expect('비전 안 씀', io.v_runs == 0, io.v_runs)
    expect('이유에 남은 거리', res and '비켜 가기 안 함' in res[-1][2], res[-1][2] if res else '')

    print('E. 지나가기(through): A 지나고 B 앞에서 막힘 → 비켜 가며 B 도 지남 → 다시 보낼 때 목표만')
    io = FakeIO(obs_x=1.1)
    via = [dict(name='A', x=0.5, y=0.0, yaw=0), dict(name='B', x=0.9, y=0.0, yaw=0)]
    res = run([dict(NAV, through=True, via=via, x=1.8)], io)
    expect('DONE', res and res[-1][1] == core.DONE, res)
    expect('처음 3점 → 다시 1점 (A·B 지남)', [len(s) for s in io.sent] == [3, 1], io.sent)
    expect('B 지남 기록', any('경유 지점 B 은 비켜 가며 지남' in l for l in io.logs), io.logs[-4:])

    print('E2. 지나가기: 막혔다가 그냥 치워짐 (안 움직임) → B 는 아직 앞 → 다시 보낼 때 B + 목표')
    io = FakeIO(obs_x=1.1, obs_gone=6.8)
    res = run([dict(NAV, through=True, via=via, x=1.8)], io)
    expect('DONE', res and res[-1][1] == core.DONE, res)
    expect('처음 3점 → 다시 2점', [len(s) for s in io.sent] == [3, 2], io.sent)

    print('F. 라이다 수신 지연 (장애물 아님) → 서지만 비켜 가지 않음, 지연 끝나면 다시')
    io = FakeIO(scan_delay=(2.0, 5.5))
    res = run([NAV], io)
    expect('DONE', res and res[-1][1] == core.DONE, res)
    expect('비전 안 씀', io.v_runs == 0, io.v_runs)
    expect('목표 2번', len(io.sent) == 2, io.sent)

    print('G. 비전 LIMIT (최대 거리) → 실패로 기록하고 다시 섬 → (가짜 비전은 장애물 옆으로 지나갔으므로) 비면 Nav2 다시')
    io = FakeIO(obs_x=0.8, vision_mode='limit', avoid_past=0.5)
    res = run([dict(NAV, obstacle_timeout=40.0)], io)
    lim = [l for l in io.logs if 'LIMIT' in l]
    expect('LIMIT 기록', bool(lim), io.logs[-5:])
    expect('그 뒤 DONE', res and res[-1][1] == core.DONE, res)

    print('H. obstacle 끔 (기본) → 예전과 같음: 감시 안 부름')
    io = FakeIO(obs_x=None)
    res = run([dict(type='nav', name='끝', x=1.0, y=0.0, yaw=0, clear_costmaps=False)], io)
    expect('DONE', res and res[-1][1] == core.DONE, res)
    expect('감시 안 켬', io.watch is None, io.watch)

    print('I. 비켜 가는 중 중단(abort) → 비전 끔')
    io = FakeIO(obs_x=0.8)
    segs = core.build_segments([NAV])
    segs[0].start(io, io.t)
    while io.t < 60 and segs[0].phase != 'avoid':
        segs[0].tick(io, io.t)
        io.step()
    for _ in range(10):
        segs[0].tick(io, io.t)
        io.step()
    segs[0].abort(io)
    io.step()
    expect('비켜 가기까지 감', segs[0].phase == 'avoid', segs[0].phase)
    expect('abort 뒤 비전 꺼짐', not io.vision_driving())

    print('K. (12-17 jiu) 라이다로 서서 기다리는 2초 동안 비전 준비(warm) 신호 → 비켜 가기 시작하면 멈춤')
    io = FakeIO(obs_x=0.8)
    en_ts = []
    orig_en = io.vision_enable
    def en2(on, io=io, en_ts=en_ts, orig_en=orig_en):
        if on:
            en_ts.append(round(io.t, 2))
        orig_en(on)
    io.vision_enable = en2
    res = run([NAV], io)
    blk = [float(l.split()[0]) for l in io.logs if '라이다 정지' in l]
    expect('DONE', res and res[-1][1] == core.DONE, res)
    expect('준비 신호가 비켜 가기(첫 enable) 전 2초 동안 나감', bool(io.warm_ts) and bool(en_ts) and bool(blk)
           and io.warm_ts[0] <= blk[0] + 0.2 and max(io.warm_ts) <= en_ts[0] and en_ts[0] - io.warm_ts[0] >= 1.8,
           (io.warm_ts[:2], io.warm_ts[-1:], en_ts[:1], blk[:1]))
    expect('비켜 가는 중 · 다시 Nav2 간 뒤에는 준비 신호 없음', not any(t > en_ts[0] for t in io.warm_ts), io.warm_ts[-3:])
    io = FakeIO(obs_x=0.8, obs_gone=4.7)
    run([NAV], io)
    expect('A (1초 뒤 치워짐): 준비만 하고 비전은 안 켬, 치운 뒤엔 준비 끊김', io.v_runs == 0 and bool(io.warm_ts)
           and max(io.warm_ts) < 4.8, (io.v_runs, io.warm_ts[-1:]))
    io = FakeIO(obs_x=1.45)
    run([dict(NAV, obstacle_timeout=5.0)], io)
    expect('D (목표 30cm 안, 비켜 가기 안 함): 준비 신호 없음', not io.warm_ts, io.warm_ts[:3])
    io = FakeIO(obs_x=0.8)
    run([dict(NAV, avoid=False, obstacle_timeout=5.0)], io)
    expect('avoid 끔: 준비 신호 없음', not io.warm_ts, io.warm_ts[:3])
    io = FakeIO(obs_x=0.8, vision_mode='stuck')
    starts = []
    orig_en = io.vision_enable
    def en3(on, io=io, starts=starts, orig_en=orig_en):
        n = io.v_runs
        orig_en(on)
        if io.v_runs > n:
            starts.append(io.t)
    io.vision_enable = en3
    run([dict(NAV, obstacle_timeout=30.0)], io)
    expect('C (2번 다 실패): 마지막 시도를 시작한 뒤로는 준비 신호 없음 (더 비켜 갈 일 없음)',
           len(starts) == 2 and bool(io.warm_ts) and max(io.warm_ts) <= starts[-1] + 1e-6, (starts, io.warm_ts[-2:]))

    print('J. move_core: obstacle_stop 이면 FM 이동 nav 구간에 obstacle · avoid 들어감')
    import move_core as mc
    cfg = dict(mc.DEFAULT_CFG, obstacle_stop=True, obstacle_avoid=True)
    d = mc._nav('W1', 0.5, 1.0, 0.0, cfg, clear=False)
    expect('obstacle·avoid', d.get('obstacle') is True and d.get('avoid') is True, d)
    cfg = dict(mc.DEFAULT_CFG)
    d = mc._nav('W1', 0.5, 1.0, 0.0, cfg, clear=False)
    expect('기본은 꺼짐', 'obstacle' not in d, d)

    print('\n결과:', '모두 통과' if not FAILS else f'실패 {len(FAILS)}개 {FAILS}')
    return 0 if not FAILS else 1


if __name__ == '__main__':
    raise SystemExit(main())
