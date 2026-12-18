#!/usr/bin/env python3
"""
drive_mode: path (그래프 경로 → FollowPath) 시험 — ROS 없이 가짜 로봇으로 (python3 path_test.py) (12-16)

가짜 로봇: FollowPath 경로를 받으면 0.15 m/s 로 경로 점을 따라감 (방향 = 경로 방향), 끝에서 0.3초 뒤 SUCCEEDED.
          새 경로는 앞 경로를 바로 대신함 (같은 액션 선점). 경로가 없을 때는 /cmd_vel (제자리 회전 등)
          라이다 감시: obstacle=(x, y, 사라지는 시각) 이 감시 경로 앞 25cm 안이면 '진행 경로의 장애물 감지'
지도 · 그래프: 실제 move_config.yaml (map_farm_1cm, robot_graph_mate2)
"""
import math
import os
import sys

# 이 시험은 배포용 core 를 검증한다. operator 의 별도 원본을 가져오면
# farmmate_mission 에 적용한 출차 정책을 시험하지 못한다.
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'farmmate_mission', 'farmmate_mission', 'core'))

import move_core as mc
import orch_core as core
import path_plan as pp

DT = 0.1
V = 0.15
REASON = '진행 경로의 장애물 감지'
fails = 0


def expect(name, cond, info=''):
    global fails
    print(('  OK   ' if cond else '  FAIL ') + name + (f'  {info}' if info else ''))
    if not cond:
        fails += 1


class FakeIO:
    def __init__(self, x, y, yawd, obstacle=None, slip=1.0, check=False, lost_at=None, blink=None, vision=None):
        self.t = 0.0
        self.x, self.y, self.yaw = x, y, math.radians(yawd)
        self.path, self.s, self.nav_state, self.end_t = None, 0.0, None, None
        self.sends, self.cancels, self.clears, self.nav_sends = [], 0, 0, 0
        self.lin = self.ang = 0.0
        self.max_ang = 0.0
        self.turn_while_path = 0
        self.obstacle = obstacle
        self.watch, self.watch_path, self.clear_since, self.last = None, None, None, None
        self.logs = []
        self.slip, self.true_yaw = slip, self.yaw       # 제자리 회전 때 실제로는 slip 배만 돎 (pose 는 명령대로 돈 줄 앎)
        self.lost_at = lost_at                          # 이 시각부터 라이다 감시 '현재 경로상의 위치 미확인'
        self.stop_t, self.set_yaws = 0.0, []
        self.blink = blink                              # (t0, t1, 주기): 그 사이 물체가 주기마다 나타났다 사라짐 (장애물 가장자리 깜빡임)
        self.sweep_calls, self.turn_ang_t = 0, []       # 제자리 회전 명령이 나간 시각들
        # 비전 비켜 가기 흉내 (--avoid-planner): 하트비트 1초 안이면 0.05 m/s 로 앞으로, 물체 옆을 지날 때 side 쪽으로 4cm 비킴.
        #   물체를 past m 지나면 DONE (스스로 섬). 경로 주행 중 비전이 켜지면 vision_while_path 증가
        self.vision = vision
        self.enable_t, self.v_start, self.v_done, self.v_runs, self.v_text, self.v_t = -10.0, 0.0, None, 0, None, 0.0
        self.offset, self.vision_while_path = 0.0, 0
        self.warm_ts, self.en_ts = [], []                # 12-17 jiu: 준비 · 허가 신호 시각
        if vision is not None:
            self.vision_enable = self._vision_enable
            self.vision_status = self._vision_status
            self.vision_warm = self._vision_warm
        if check:
            self.heading_check = self._heading_check
            self.set_heading = self._set_heading

    def _heading_check(self, since):
        if self.t < since + 0.6:
            return 'wait'
        err = core.wrap(self.true_yaw - self.yaw)
        return (err if abs(math.degrees(err)) >= 8 else None), f'가짜 {math.degrees(err):+.0f}°'

    def _vision_driving(self):
        return self.t - self.enable_t < 1.0 and self.v_done is None

    def _vision_warm(self, on):
        if on:
            self.warm_ts.append(round(self.t, 2))

    def _vision_enable(self, on):
        if on:
            self.en_ts.append(round(self.t, 2))
        if on and self.nav_state == 'ACTIVE':
            self.vision_while_path += 1
        if on:
            if self.t - self.enable_t >= 1.0:
                self.v_start, self.v_done, self.offset = self.t, None, 0.0
                self.v_runs += 1
            self.enable_t = self.t
        else:
            self.enable_t, self.v_done = -10.0, None

    def _vision_status(self):
        return (self.v_text, self.t - self.v_t) if self.v_text else (None, math.inf)

    def _obstacle_now(self):
        o = self.obstacle
        if not o or (o[2] is not None and self.t >= o[2]):
            return None
        if self.blink is not None:
            t0, t1, per = self.blink
            if t0 <= self.t < t1 and int((self.t - t0) / per) % 2 == 1:
                return None
        return o

    def sweep_check(self, yaw_from, yaw_to, foot=None):
        self.sweep_calls += 1
        o = self._obstacle_now()
        if o is None:
            return None
        hit = pp.sweep_hits([o[0]], [o[1]], (self.x, self.y), yaw_from, yaw_to, foot)
        return None if hit is None else f'회전 자리의 장애물 감지 ({hit})'

    def _set_heading(self, yaw):
        self.set_yaws.append(round(math.degrees(yaw)))
        self.yaw = yaw
        return True

    def _step_025(self):
        """025 온보드 주행 흉내 (12-16 044): DONE 을 안 보냄. 처음 1초 WAITING (빈틈 확인) → 물체 옆으로 4cm 비켜 AVOID/PASS
        → 몸 뒤끝(17.7cm)+3cm 지나면 가운데로 돌아옴(PASS) → 가운데면 GO, 그대로 계속 앞으로. never_go 면 GO 를 안 냄"""
        o, v = self.obstacle, self.vision
        c, s_ = math.cos(self.yaw), math.sin(self.yaw)
        side = v.get('side', 1.0)
        if self.t - self.v_start < 1.0:
            self.v_text, self.v_t = 'WAITING BLOCKED err=+0.00 lin=0.000 ang=+0.00', self.t
            return
        ahead = ((o[0] - self.x) * c + (o[1] - self.y) * s_) if o else -1.0
        past = ahead < -0.207
        side_max = v.get('side', 1.0) and float(v.get('shift', 0.04))
        if not past and self.offset < side_max:
            d = min(0.02 * DT, side_max - self.offset)
        elif past and self.offset > 0.0 and not v.get('no_recenter'):
            d = -min(0.02 * DT, self.offset)
        else:
            d = 0.0
        self.offset += d
        self.x += -s_ * side * d + 0.05 * DT * c
        self.y += c * side * d + 0.05 * DT * s_
        self.v_far = getattr(self, 'v_far', 0.0) + 0.05 * DT
        if ahead > 0:
            state = 'AVOID'
        elif past and (self.offset < 0.005 or v.get('no_recenter')) and not v.get('never_go'):
            state = 'GO'
        else:
            state = 'PASS'
        self.v_text, self.v_t = f'DRIVING {state} err=+0.00 lin=0.050 ang=+0.00', self.t

    def obstacle_hit_xy(self):
        o = self._obstacle_now()
        return (o[0], o[1]) if (o is not None and self.last == REASON and not (self.vision or {}).get('no_hit')) else None

    # ---- io ----
    def pose(self):
        return self.x, self.y, self.yaw

    def nav_ready(self, through=False):
        return True

    def nav_send(self, x, y, yaw):
        self.nav_sends += 1
        self.path, self.s, self.nav_state = [(self.x, self.y, yaw), (x, y, yaw)], 0.0, 'ACTIVE'

    def path_ready(self):
        return True

    def path_send(self, poses, controller='FollowPathGraph', checker='general_goal_checker'):
        self.sends.append((round(self.t, 1), list(poses), controller))
        self.rev = controller == 'FollowPathReverse'
        if self.rev:
            self.checkers = getattr(self, 'checkers', []) + [checker]
        self.true_at_send = self.true_yaw
        self.path, self.s, self.nav_state, self.end_t = list(poses), 0.0, 'ACTIVE', None

    def nav_result(self):
        return None if self.nav_state == 'ACTIVE' else self.nav_state

    def nav_cancel(self):
        if self.nav_state == 'ACTIVE':
            self.cancels += 1
            self.nav_state, self.path = 'CANCELED', None

    def clear_costmaps(self):
        self.clears += 1

    def cmd(self, lin, ang):
        self.lin, self.ang = lin, ang
        self.max_ang = max(self.max_ang, abs(ang))
        if ang:
            self.turn_ang_t.append(round(self.t, 1))
        if ang and self.nav_state == 'ACTIVE':
            self.turn_while_path += 1

    def log(self, text):
        self.logs.append(f'{self.t:6.1f} {text}')

    # 라이다 감시
    def _reason(self):
        if self.lost_at is not None and self.t >= self.lost_at:
            return '현재 경로상의 위치 미확인'
        o = self._obstacle_now()
        if o is None:
            return None
        ahead = (o[0] - self.x) * math.cos(self.yaw) + (o[1] - self.y) * math.sin(self.yaw)
        side = abs(-(o[0] - self.x) * math.sin(self.yaw) + (o[1] - self.y) * math.cos(self.yaw))
        return REASON if 0.0 < ahead <= 0.25 and side < 0.08 else None

    def obstacle_watch(self, goal, path=None, reverse=False):
        self.watch, self.watch_path, self.clear_since = goal, path, None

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

    def step(self):
        self.t += DT
        if self.nav_state == 'ACTIVE' and self.path:
            L = pp.length(self.path)
            self.s = min(L, self.s + V * DT)
            acc = 0.0
            for (x0, y0, a0), (x1, y1, _) in zip(self.path, self.path[1:]):
                d = math.hypot(x1 - x0, y1 - y0)
                if acc + d >= self.s - 1e-9:
                    f = (self.s - acc) / d if d > 1e-9 else 1.0
                    self.x, self.y = x0 + (x1 - x0) * f, y0 + (y1 - y0) * f
                    self.yaw = self.true_yaw = (a0 if getattr(self, 'rev', False) else math.atan2(y1 - y0, x1 - x0))
                    break
                acc += d
            if self.s >= L - 1e-9:
                self.end_t = self.end_t if self.end_t is not None else self.t
                if self.t - self.end_t >= 0.3:
                    self.nav_state = 'SUCCEEDED'
        elif self.vision is not None and self.vision.get('style') == '025' and self._vision_driving():
            self._step_025()
        elif self.vision is not None and self._vision_driving() and self.t - self.v_start > 0.3:
            o = self.obstacle
            c, s_ = math.cos(self.yaw), math.sin(self.yaw)
            ahead = ((o[0] - self.x) * c + (o[1] - self.y) * s_) if o else -1.0
            side = self.vision.get('side', 1.0)
            if ahead > -0.05 and self.offset < 0.04:    # 물체 옆을 지나는 동안 옆으로 비킴 (최대 4cm)
                d = min(0.02 * DT, 0.04 - self.offset)
                self.offset += d
                self.x += -s_ * side * d
                self.y += c * side * d
            self.x += 0.05 * DT * c
            self.y += 0.05 * DT * s_
            if o and ahead < -float(self.vision.get('past', 0.15)):
                self.v_done = 'DONE'
            state = 'AVOID' if ahead > 0 else 'PASS'
            mode = self.v_done or 'DRIVING'
            self.v_text, self.v_t = f'{mode} {state} err=+0.00 lin=0.050 ang=+0.00', self.t
        elif self.nav_state != 'ACTIVE':
            if self.vision is not None:
                mode = self.v_done or 'PAUSED'
                self.v_text, self.v_t = f'{mode} {"BLOCKED" if self.v_done else "GO"} err=+0.00 lin=0.000 ang=+0.00', self.t
            self.yaw = core.wrap(self.yaw + self.ang * DT)
            self.true_yaw = core.wrap(self.true_yaw + self.slip * self.ang * DT)
            self.x += self.lin * DT * math.cos(self.yaw)
            self.y += self.lin * DT * math.sin(self.yaw)


cfg, bays = mc.load_config(os.path.join(HERE, 'move_config.yaml'))
cfg.update(obstacle_stop=False, obstacle_avoid=False, path_reroute=True)   # 시험은 현장 설정과 무관하게 (12-16 jiu 비켜 가기 켬 · reroute 끔)
cfg['drive_mode'] = 'path'
G = cfg['graph_nodes']
FIT = pp.load_map(cfg['map_path'])
cfg_n, _ = mc.load_config(os.path.join(HERE, 'move_config.yaml'))   # drive_mode nav (12-17: 설정 파일 기본은 path → 여기서 nav 로)
cfg_n.update(obstacle_stop=False, obstacle_avoid=False, drive_mode='nav')


def C(no, typ, names, slot=''):
    xy = [G[n] for n in names]
    yaws = [math.atan2(xy[i + 1][1] - xy[i][1], xy[i + 1][0] - xy[i][0]) if i + 1 < len(xy) else 0.0 for i in range(len(xy))]
    return mc.Cmd(no, typ, names, [a for a, _ in xy], [b for _, b in xy], yaws, slot, 4)


def run(runner, io, cmds, until=120.0):
    cmds = sorted(cmds, key=lambda c: c[0])
    out = []
    while io.t < until:
        while cmds and cmds[0][0] <= io.t + 1e-9:
            runner.command(io, cmds.pop(0)[1], io.t)
        runner.tick(io, io.t)
        for e in runner.events:
            out.append((round(io.t, 1), mc.STATE_NAME[e[0]], e[1], e[2], e[3]))
        runner.events.clear()
        io.step()
        if not cmds and not runner.busy() and io.t > 1.0:
            break
    return out


def short(ev):
    return [(s, n, node) for _, s, n, node, _ in ev]


def at(io, n, tol=0.03):
    return math.dist((io.x, io.y), G[n]) <= tol


print('1) 모퉁이 반지름 (041 관제와 같은 값: R4 4cm, R6 30cm, MB 26cm)')
for a, b, c, r in (('R3', 'R4', 'R5', 0.04), ('R5', 'R6', 'CA4', 0.30), ('M1', 'MB', 'EB', 0.26)):
    got = pp.best_radius(FIT, G[a], G[b], G[c])
    expect(f'{a}→{b}→{c} {r * 100:.0f}cm', got[0] == r, got)
poses, kind, corners = pp.plan([G['R3'], G['R4'], G['R5'], G['R6'], G['CA4']], FIT)
expect('R3→…→CA4 fit 경로 몸이 지도에 다 들어감', kind == 'fit' and FIT.fits_path(poses), (kind, corners))
expect('약 2cm 간격 (2.5cm 안)', max(math.dist(a[:2], b[:2]) for a, b in zip(poses, poses[1:])) <= 0.025)

print('2) MOVE [R5, R6, CA4] (R4 에서 남쪽) → FollowPath 한 번, 모퉁이에서 안 섬')
r, io = mc.MoveRunner(cfg, bays, robot_id=4), FakeIO(*G['R4'], -90)
ev = run(r, io, [(0, C(1, mc.MOVE, ['R5', 'R6', 'CA4']))])
expect('보고', short(ev) == [('ACCEPTED', 1, ''), ('PASSED', 1, 'R5'), ('PASSED', 1, 'R6'), ('ARRIVED', 1, 'CA4')], short(ev))
expect('경로 1번 · Nav2 목표 0번 · 취소 0번', len(io.sends) == 1 and io.nav_sends == 0 and io.cancels == 0,
       (len(io.sends), io.nav_sends, io.cancels))
expect('controller FollowPathGraph (앞으로 전용)', io.sends[0][2] == 'FollowPathGraph')
expect('CA4 도착', at(io, 'CA4'), (io.x, io.y))
t_r6 = next(t for t, s, _, n, _ in ev if n == 'R6')
expect('R6 PASSED 는 모퉁이를 돈 뒤 (R5→R6 0.95m / 0.15 ≈ 6s 넘어)', t_r6 > 6.0, t_r6)

print('3) 첫 방향이 많이 다르면 먼저 제자리 회전 (R6 에서 동쪽을 보고 MOVE [R5] → 북쪽)')
r, io = mc.MoveRunner(cfg, bays, robot_id=4), FakeIO(*G['R6'], 0)
ev = run(r, io, [(0, C(1, mc.MOVE, ['R5']))])
expect('보고', short(ev) == [('ACCEPTED', 1, ''), ('ARRIVED', 1, 'R5')], short(ev))
expect('회전 뒤 경로 보냄, 회전 속도 0.2 이하', len(io.sends) == 1 and 0.05 < io.max_ang <= 0.2 + 1e-9, io.max_ang)
expect('경로 주행 중 회전 명령 없음', io.turn_while_path == 0)
expect('회전 로그', any('먼저 제자리 회전' in s for s in io.logs))

print('4) 30° 안이면 돌지 않음 (R6 에서 북쪽 +20°)')
r, io = mc.MoveRunner(cfg, bays, robot_id=4), FakeIO(*G['R6'], 110)
ev = run(r, io, [(0, C(1, mc.MOVE, ['R5']))])
expect('회전 없음 · 도착', io.max_ang == 0.0 and short(ev)[-1] == ('ARRIVED', 1, 'R5'), (io.max_ang, short(ev)))

print('5) 주행 중 다음 MOVE (FM 은 R4 PASSED 를 받고 [R5, R6] 을 보냄) → 멈추지 않고 새 경로로 이어감')
r, io = mc.MoveRunner(cfg, bays, robot_id=4), FakeIO(*G['R3'], 0)
ev = run(r, io, [(0, C(1, mc.MOVE, ['R4', 'R5'])), (4.5, C(2, mc.MOVE, ['R5', 'R6']))])
expect('보고', short(ev) == [('ACCEPTED', 1, ''), ('PASSED', 1, 'R4'), ('ACCEPTED', 2, ''), ('PASSED', 2, 'R5'), ('ARRIVED', 2, 'R6')],
       short(ev))
t_r4 = next(t for t, s_, _, n, _ in ev if n == 'R4')
expect('R4 PASSED 는 모퉁이(4cm 호) 근처에서 (R3→R4 0.615m / 0.15 ≈ 4.1s)', 3.6 < t_r4 < 4.5, t_r4)
expect('취소 없음 · 경로 2번', io.cancels == 0 and len(io.sends) == 2, (io.cancels, len(io.sends)))
expect('R6 도착', at(io, 'R6'), (io.x, io.y))

print('6) 라이다 정지 → 비면 남은 경로를 지금 자리에서 다시 만들어 보냄')
cfg_o = dict(cfg, obstacle_stop=True)
r, io = mc.MoveRunner(cfg_o, bays, robot_id=4), FakeIO(*G['R4'], -90, obstacle=(2.04, 0.85, 8.0))
ev = run(r, io, [(0, C(1, mc.MOVE, ['R5', 'R6', 'CA4']))])
expect('보고', [e for e in short(ev) if e != ('ACCEPTED', 1, 'R5')] == [('ACCEPTED', 1, ''), ('PASSED', 1, 'R5'), ('PASSED', 1, 'R6'), ('ARRIVED', 1, 'CA4')], short(ev))
expect('섬(취소 1번) → 다시 보냄 (경로 2번)', io.cancels == 1 and len(io.sends) == 2, (io.cancels, len(io.sends)))
p2 = io.sends[1][1]
expect('다시 보낸 경로는 지금 자리에서 시작 · R5 는 안 되돌아감', p2[0][1] < G['R5'][1] and all(p[1] <= G['R5'][1] + 1e-6 for p in p2),
       (p2[0][:2],))
expect('감시 경로 = 보낸 경로 (Nav2 /plan 아님)', io.watch_path is None or len(io.watch_path) > 2)

mv = [(s_, m) for _, s_, _, _, m in ev if m.startswith(('OBSTACLE', 'RESUME'))]
expect('FM 에 알림: ACCEPTED OBSTACLE <이유> → ACCEPTED RESUME', mv == [('ACCEPTED', 'OBSTACLE 진행 경로의 장애물 감지'), ('ACCEPTED', 'RESUME')], mv)

print('7) plan: DOCK_IN C4 [R6, CA4, C4] → 접근 노드 · CA4 가 한 path 로 묶이고 뒤는 정렬 · 도킹 (nav 없음)')
raw, marks = mc.plan(C(1, mc.DOCK_IN, ['R6', 'CA4', 'C4'], 'C4') if 'C4' in G else
                     mc.Cmd(1, mc.DOCK_IN, ['R6', 'CA4', 'C4'], [G['R6'][0], G['CA4'][0], cfg['chargers']['C4']['tx']],
                            [G['R6'][1], G['CA4'][1], cfg['chargers']['C4']['ty']], [0, 0, 0], 'C4', 4),
                     cfg, bays, 'R5')
kinds = [s['type'] for s in raw]
expect('첫 구간 path (via R6 → CA4)', kinds[0] == 'path' and [v['name'] for v in raw[0]['via']] == ['R6'] and raw[0]['name'] == 'CA4',
       kinds)
expect('nav 구간 없음', 'nav' not in kinds, kinds)

print('9) 돈 뒤 라이다 방향 확인: 바퀴가 미끄러져 실제로는 2/3 만 돎 → AMCL 방향 고치고 다시 돎 (041 mate4)')
r, io = mc.MoveRunner(cfg, bays, robot_id=4), FakeIO(*G['R6'], 0, slip=2 / 3, check=True)
ev = run(r, io, [(0, C(1, mc.MOVE, ['R5']))])
expect('도착', short(ev) == [('ACCEPTED', 1, ''), ('ARRIVED', 1, 'R5')], short(ev))
expect('AMCL 방향 고침 1~2번', 1 <= len(io.set_yaws) <= 2, io.set_yaws)
expect('경로 보낼 때 실제 방향이 북쪽 ±12° 안 (고치지 않으면 약 -30°)', abs(math.degrees(core.wrap(io.true_at_send - math.pi / 2))) < 12,
       round(math.degrees(io.true_at_send)))
r, io = mc.MoveRunner(cfg, bays, robot_id=4), FakeIO(*G['R6'], 0, slip=1.0, check=True)
ev = run(r, io, [(0, C(1, mc.MOVE, ['R5']))])
expect('미끄러짐 없으면 고치지 않음', io.set_yaws == [] and any('맞음' in l for l in io.logs), io.set_yaws)

print('10) 라이다 감시가 경로 위치를 못 찾고 세우면 8초 뒤 FAILED (장애물 30초 아님)')
r, io = mc.MoveRunner(dict(cfg, obstacle_stop=True), bays, robot_id=4), FakeIO(*G['R4'], -90, lost_at=2.0)
ev = run(r, io, [(0, C(1, mc.MOVE, ['R5', 'R6']))])
expect('FAILED', short(ev)[-1][0] == 'FAILED' and '경로 위치' in ev[-1][4], ev[-1])
expect('약 8초 뒤', 9.5 < ev[-1][0] < 12.0, ev[-1][0])

print('11) turn_check 계산 (실제 지도 · 로봇 감시기 지도 형식): 지도에서 만든 스캔, AMCL 이 25° 틀렸을 때')
import numpy as np
from rpp_replay import OccupancyMap1cm
from scan_monitor import ScanPathMonitor
import turn_check
occ = OccupancyMap1cm(os.path.join(HERE, 'map_farm_1cm.pgm'), os.path.join(HERE, 'map_farm_1cm.yaml'))
f_, r_, w_ = cfg['footprint']
mon = ScanPathMonitor(0, [(f_, w_), (f_, -w_), (r_, -w_), (r_, w_)], occ_map=occ)
sensor = (-0.017, 0.0, math.pi)


def fake_scan(x, y, yaw, n=360):
    """지도 벽까지 광선 (1cm 걸음) → LaserScan 같은 dict. 센서는 뒤를 봄"""
    sx, sy = x + math.cos(yaw) * sensor[0], y + math.sin(yaw) * sensor[0]
    rs = []
    for k in range(n):
        a = yaw + sensor[2] - math.pi + 2 * math.pi * k / n
        r = float('inf')
        for j in range(5, 300):
            d = j * 0.01
            if FIT.wall[FIT._ij(sx + d * math.cos(a), sy + d * math.sin(a))[1], FIT._ij(sx + d * math.cos(a), sy + d * math.sin(a))[0]]:
                r = d
                break
        rs.append(r)
    return dict(stamp_ns=1, angle_min=-math.pi, angle_increment=2 * math.pi / n, range_min=0.05, range_max=8.0,
                ranges=np.asarray(rs), sensor_offset=sensor)


for name, true_d, amcl_d in (('R6', 90, 115), ('R5', -90, -65), ('T2', 90, 90)):
    x, y = G[name]
    sd = fake_scan(x, y, math.radians(true_d))
    sd['capture_map_pose'] = (x, y, math.radians(amcl_d))
    fix, now_s, best_s, best_d = turn_check.heading_error(sd, mon.bounds, mon.known)
    want = true_d - amcl_d
    got = None if fix is None else round(math.degrees(fix))
    expect(f'{name} 실제 {true_d}° · AMCL {amcl_d}° → 고칠 각 {want if want else "없음"}',
           (got is None and want == 0) or (got is not None and abs(got - want) <= 3), (got, now_s, best_s, best_d))

# 이전 시험은 C2/C3/C4의 후진 호를 정답으로 삼았다. 충전소 뒤와 옆 차량을
# 정적 지도만으로 피할 수 없으므로 새 정책은 현재 방향에 이어지는 전진 경로만
# 허용한다. 검증된 경로가 없으면 회전·후진 명령 없이 FAILED 로 정지해야 한다.
def expect_exit_stopped(name, ev, io, start):
    expect(name + ' FAILED · 전진 출차 불가 이유', short(ev)[-1][0] == 'FAILED'
           and '전진 출차' in ev[-1][4], short(ev))
    expect(name + ' 경로·제자리 회전·이동 명령 없음', not io.sends and io.max_ang == 0
           and io.lin == 0 and io.ang == 0 and math.dist((io.x, io.y), start[:2]) < 1e-9,
           ([x[2] for x in io.sends], io.max_ang, io.lin, io.ang))


print('13) C4/C3: 현재 방향에서 검증된 전진 출차가 없으면 후진 호 대신 정지')
for ca, yd, nodes in (('CA4', -90, ['R6', 'R7']), ('CA3', 90, ['R5', 'R4'])):
    r, io = mc.MoveRunner(cfg, bays, robot_id=4), FakeIO(*G[ca], yd)
    r.last_node = ca
    ev = run(r, io, [(0, C(1, mc.MOVE, nodes))])
    expect_exit_stopped(ca, ev, io, G[ca])

print('14) 바구니 없는 path_footprint 만 지정해도 출차 중 제자리 회전은 허용하지 않음')
cfg_p = dict(cfg, path_footprint=[[0.04, 0.056], [0.04, -0.056], [-0.075, -0.056], [-0.075, 0.056]])
r, io = mc.MoveRunner(cfg_p, bays, robot_id=4), FakeIO(*G['CA4'], -90)
r.last_node = 'CA4'
ev = run(r, io, [(0, C(1, mc.MOVE, ['R6', 'R7']))])
expect_exit_stopped('CA4 작은 경로 footprint', ev, io, G['CA4'])

print('15) C1 정면 출차는 전진 · C2 nominal/실측 및 C3 는 경로를 확보하지 못하면 정지')
r, io = mc.MoveRunner(cfg, bays, robot_id=4), FakeIO(*G['CA1'], -90)
r.last_node = 'CA1'
ev = run(r, io, [(0, C(1, mc.MOVE, ['N1', 'R4']))])
expect('CA1 → [N1, R4]: 전진 도착 · 제자리 회전 없음', short(ev)[-1] == ('ARRIVED', 1, 'R4')
       and io.max_ang == 0 and [x[2] for x in io.sends] == ['FollowPathGraph']
       and all(FIT.fits_path(x[1]) for x in io.sends),
       (short(ev), io.max_ang, [x[2] for x in io.sends]))
for name, start, yd, nodes in (('CA2 nominal', G['CA2'], -90, ['N1', 'R4']),
                              ('CA2 실측 dock-out 끝', (2.294, 2.329), -92.7, ['N1', 'R4']),
                              ('CA3', G['CA3'], 90, ['R5', 'R4'])):
    r, io = mc.MoveRunner(cfg, bays, robot_id=4), FakeIO(*start, yd)
    r.last_node = 'CA2' if name.startswith('CA2') else 'CA3'
    ev = run(r, io, [(0, C(1, mc.MOVE, nodes))])
    expect_exit_stopped(name, ev, io, start)

print('   C2 → [N1, O1]: 전진 두 원호로 N1 근처를 거쳐 O1에 합류 (후진·제자리 회전 없음)')
r, io = mc.MoveRunner(cfg, bays, robot_id=4), FakeIO(2.294, 2.329, -92.7)
r.last_node = 'CA2'
ev = run(r, io, [(0, C(1, mc.MOVE, ['N1', 'O1']))])
expect('보고 N1 PASSED → O1 ARRIVED', short(ev) == [('ACCEPTED', 1, ''), ('PASSED', 1, 'N1'), ('ARRIVED', 1, 'O1')], short(ev))
expect('전진 controller 하나 · 제자리 회전 없음', [x[2] for x in io.sends] == ['FollowPathGraph'] and io.max_ang == 0,
       ([x[2] for x in io.sends], io.max_ang))
expect('N1 9cm 이내 · 최초 위치 뒤쪽으로 돌아가지 않음',
       io.sends and min(math.dist(q[:2], G['N1']) for q in io.sends[0][1]) <= 0.09
       and all(q[1] <= 2.329 + 1e-9 for q in io.sends[0][1]))

print('16) 출차 guard 는 충전 칸 앞에서만 켜지고 경로 묶음에도 유지 · 후진 출차는 끔')
raw, _ = mc.plan(C(1, mc.MOVE, ['R6', 'R7']), cfg, bays, 'R5')
raw2, _ = mc.plan(C(1, mc.MOVE, ['R6', 'R7']), cfg, bays, 'CA4')
expect('R5 guard False · CA4 True · rev_exit 둘 다 False (묶어도 유지)',
       raw[0]['charger_exit'] is False and raw2[0]['charger_exit'] is True
       and raw[0]['rev_exit'] is False and raw2[0]['rev_exit'] is False and len(raw2) == 1,
       (raw[0]['charger_exit'], raw2[0]['charger_exit'], raw2[0]['rev_exit'], len(raw2)))

print('17) FM_SKIP_CORNER: CA2 → [R4] 에 N1 을 채우지만 전진 출차가 불가능하면 보내지 않음')
r, io = mc.MoveRunner(cfg, bays, robot_id=4), FakeIO(*G['CA2'], -90)
r.last_node = 'CA2'
ev = run(r, io, [(0, C(1, mc.MOVE, ['R4']))])
expect_exit_stopped('CA2 N1 보완 경로', ev, io, G['CA2'])
raw, _ = mc.plan(C(1, mc.MOVE, ['R4']), cfg, bays, 'CA2')
expect('경로 명세에 빠진 N1 을 보완 (대각선 아님)', [v['name'] for v in raw[0]['via']] == ['N1'], raw[0]['via'])
expect('로그에 관제 설정 안내', any('FM_SKIP_CORNER=0' in l for l in io.logs))
raw, _ = mc.plan(C(1, mc.MOVE, ['R4']), cfg_n, bays, 'CA2')
expect('nav 모드는 채우지 않음 (예전 그대로)', [s_['name'] for s_ in raw] == ['R4'], [s_['name'] for s_ in raw])

print('18) 관제가 노드 10cm 앞(PASS_R)에서 다음 MOVE → R4 를 거쳐 모퉁이를 돎, 제자리 회전 · 취소 없이 이어 감 (검토 3번)')
r, io = mc.MoveRunner(cfg, bays, robot_id=4), FakeIO(*G['R3'], 0)
ev = run(r, io, [(0, C(1, mc.MOVE, ['R4', 'R5'])), (3.45, C(2, mc.MOVE, ['R5', 'R6']))])
p1 = io.sends[1][1]
d0 = math.dist((io.sends[1][1][0][0], io.sends[1][1][0][1]), G['R4'])
expect('보고', short(ev) == [('ACCEPTED', 1, ''), ('ACCEPTED', 2, ''), ('PASSED', 2, 'R4'), ('PASSED', 2, 'R5'), ('ARRIVED', 2, 'R6')], short(ev))
expect('바로 이어 보냄 · 취소 0 · 회전 0', io.sends[1][0] <= 3.6 and io.cancels == 0 and io.max_ang == 0,
       (io.sends[1][0], io.cancels, io.max_ang))
expect('새 경로가 R4 모퉁이를 돎 (대각선 아님, 몸이 지도에 들어감)', min(math.dist(q[:2], G['R4']) for q in p1) < 0.10 and FIT.fits_path(p1),
       (round(d0, 3), round(min(math.dist(q[:2], G['R4']) for q in p1), 3)))

print('19) 노드 8cm 앞에 섰고 거기서 크게 꺾임 → 노드로 되돌아가지 않고 지금 자리에서 돎 (041 mate4 R6 134°)')
r, io = mc.MoveRunner(cfg, bays, robot_id=4), FakeIO(G['R6'][0], G['R6'][1] + 0.08, -90)
r.last_node = 'R5'
ev = run(r, io, [(0, C(1, mc.MOVE, ['R6', 'R7']))])
r2, io2 = mc.MoveRunner(cfg, bays, robot_id=4), FakeIO(G['R6'][0] + 0.06, G['R6'][1] + 0.06, 180)
r2.last_node = 'R5'
ev2 = run(r2, io2, [(0, C(1, mc.MOVE, ['R6', 'R7']))])
expect('곧게 가는 경우는 R6 를 그대로 거쳐 감', not any('뺌' in l for l in io.logs) and short(ev)[-1] == ('ARRIVED', 1, 'R7'), short(ev))
expect('R6 옆 8cm 에서 서쪽을 보고 섬 → R6 빼고 지금 자리에서 남쪽으로 돎', any('R6 를 경로에서 뺌' in l for l in io2.logs) and io2.max_ang > 0
       and short(ev2)[-1] == ('ARRIVED', 1, 'R7'), ([l[7:] for l in io2.logs if '뺌' in l or '회전' in l][:2], short(ev2)))

print('20) 라이다 감시기 실제 계산 (041 판 scan_monitor, 실제 지도): 모퉁이 호를 따라가며 헛정지 없음 · 호 위 물체에는 섬')
from scan_monitor import PoseSample


def drive_monitor(box=None):
    """R3 → R4 → R5 경로(호)를 0.15 m/s 로 따라가며 0.1초마다 지도로 만든 스캔 → 감시. box = (x, y) 5cm 물체"""
    poses, _, _ = pp.plan([G['R3'], G['R4'], G['R5']], FIT)
    m = ScanPathMonitor(0, [(f_, w_), (f_, -w_), (r_, -w_), (r_, w_)], occ_map=occ)
    m.track_path(poses)
    stops, L, t = [], pp.length(poses), 0.0
    wall = FIT.wall.copy()
    if box:
        i, j = FIT._ij(np.array([box[0] - 0.025, box[0] + 0.025]), np.array([box[1] - 0.025, box[1] + 0.025]))
        FIT.wall[min(j):max(j) + 1, min(i):max(i) + 1] = True
    try:
        s_ = 0.0
        while s_ < L - 0.05:
            k = pp.progress(poses, *poses[0][:2]) if s_ == 0 else k
            acc = 0.0
            for (x0, y0, a0), (x1, y1, _) in zip(poses, poses[1:]):
                d = math.hypot(x1 - x0, y1 - y0)
                if acc + d >= s_:
                    f = (s_ - acc) / d if d else 0.0
                    x, y, yaw = x0 + (x1 - x0) * f, y0 + (y1 - y0) * f, math.atan2(y1 - y0, x1 - x0)
                    break
                acc += d
            ns = int(t * 1e9) + 1
            m.update_pose(PoseSample(ns, (x, y), yaw))
            sd = fake_scan(x, y, yaw, n=240)
            m.receive_scan(stamp_ns=ns, rx_mono=t, angle_min=sd['angle_min'], angle_increment=sd['angle_increment'],
                           range_min=sd['range_min'], range_max=sd['range_max'], ranges=sd['ranges'],
                           capture_map_pose=(x, y, yaw), sensor_offset_xy_yaw=sensor)
            why = m.evaluate(t, ns)
            if why:
                stops.append((round(s_, 2), why))
                break
            s_ += 0.015
            t += 0.1
    finally:
        FIT.wall[:] = wall
    return stops


st = drive_monitor()
expect('물체 없음 → 끝까지 정지 없음 (호 위 위치 추적 · 스캔 지연 없음)', st == [], st[:2])
mid = pp.plan([G['R3'], G['R4'], G['R5']], FIT)[0]
q = min(mid, key=lambda p_: math.dist(p_[:2], G['R4']))
st = drive_monitor(box=(q[0], q[1]))
expect('호 가운데 5cm 물체 → 앞에서 섬 (장애물)', len(st) == 1 and '장애물' in st[0][1], st)

print('21) F1W 에서 서쪽을 봄 → MOVE [F1M, F1E] (12-16 mate4 실주행: 줄 안에서 못 돌아 2.5초마다 FAILED)')
for nm in ('F1W', 'F1M', 'F1E'):
    expect(f'{nm} 에서 제자리 180° 는 지도상 안 됨 (바구니형)', not pp.sweep_ok(FIT, *G[nm], math.pi, 0.0))
r, io = mc.MoveRunner(cfg, bays, robot_id=4), FakeIO(*G['F1W'], 180)
r.last_node = 'F1W'
ev = run(r, io, [(0, C(1, mc.MOVE, ['F1M', 'F1E']))])
msg = ev[-1][4] if ev else ''
expect('움직이지 않고 FAILED REROUTE at=F1W fwd=F2W (F1W 에서 남쪽 F2W 로는 제자리 90° 가 됨)',
       [e[1] for e in ev] == ['ACCEPTED', 'FAILED'] and 'REROUTE at=F1W fwd=F2W' in msg and not io.sends, (short(ev), msg))

print('    path_reroute: false 면 곧은 줄 따라 후진 (12-16 앞 판)')
r, io = mc.MoveRunner(dict(cfg, path_reroute=False), bays, robot_id=4), FakeIO(*G['F1W'], 180)
r.last_node = 'F1W'
ev = run(r, io, [(0, C(1, mc.MOVE, ['F1M', 'F1E']))])
expect('보고 (F1M 지나 F1E 도착)', short(ev) == [('ACCEPTED', 1, ''), ('PASSED', 1, 'F1M'), ('ARRIVED', 1, 'F1E')], short(ev))
expect('FollowPathReverse 하나로 끝까지 (줄 안에 돌 노드 없음)', [x[2] for x in io.sends] == ['FollowPathReverse'], [x[2] for x in io.sends])
expect('후진 경로 몸이 앞으로 갈 때만큼 지도에 들어감 · 몸은 서쪽을 봄',
       all(FIT.fits(*q) or not FIT.fits(q[0], q[1], pp.wrap(q[2] + math.pi)) for q in io.sends[0][1])
       and all(abs(pp.wrap(a - math.pi)) < 0.2 for _, _, a in io.sends[0][1]), io.sends[0][1][:2])
expect('F1E 도착 (줄 끝 벽에 바구니가 닿기 전 10cm 안에서 섬)', math.dist((io.x, io.y), G['F1E']) <= 0.10, (io.x, io.y))

print('    후진 중에 받은 MOVE 는 이어받지 않음 (12-16 mate4: 서쪽을 본 채 앞으로 이어 보내 경로를 놓침)')
r, io = mc.MoveRunner(dict(cfg, path_reroute=False), bays, robot_id=4), FakeIO(*G['F1W'], 180)
r.last_node = 'F1W'
ev = run(r, io, [(0, C(1, mc.MOVE, ['F1M', 'F1E'])), (4.0, C(2, mc.MOVE, ['F1E']))], until=60)
expect('#2 는 앞 명령을 멈추고 새로 (이어받기 아님)', any('#2' in l and '멈춤' in l for l in io.logs)
       and not any('#2' in l and '멈추지 않고' in l for l in io.logs), [l for l in io.logs if '#2' in l][:2])
expect('그다음도 후진으로 (앞으로 보내지 않음)', all(x[2] == 'FollowPathReverse' for x in io.sends), [x[2] for x in io.sends])

print('    F1E 에서 동쪽을 봄 (줄 끝, 앞으로 갈 이웃 없음)')
r, io = mc.MoveRunner(cfg, bays, robot_id=4), FakeIO(*G['F1E'], 0)
r.last_node = 'F1E'
ev = run(r, io, [(0, C(1, mc.MOVE, ['F1M', 'F1W']))], until=80)
expect('→ [F1M, F1W]: 곧은 줄이라 후진으로 F1W', [x[2] for x in io.sends] == ['FollowPathReverse']
       and short(ev)[-1][0] == 'ARRIVED', (short(ev), [x[2] for x in io.sends]))
r, io = mc.MoveRunner(cfg, bays, robot_id=4), FakeIO(*G['F1E'], 0)
r.last_node = 'F1E'
ev = run(r, io, [(0, C(1, mc.MOVE, ['F2E']))])
msg = ev[-1][4] if ev else ''
expect('→ [F2E]: 모퉁이라 후진도 안 함 → FAILED REROUTE fwd= (사람 확인)', not io.sends and 'REROUTE at=F1E fwd= ' in msg, (short(ev), msg))

r, io = mc.MoveRunner(dict(cfg, path_back_out=False), bays, robot_id=4), FakeIO(*G['F1W'], 180)
r.last_node = 'F1W'
raw, _ = mc.plan(C(1, mc.MOVE, ['F1M', 'F1E']), dict(cfg, path_back_out=False), bays, 'F1W')
expect('path_back_out: false 면 예전처럼 (후진 없음)', raw[0].get('back_out') is False, raw[0].get('back_out'))
raw, _ = mc.plan(C(1, mc.MOVE, ['F1M', 'F1E']), cfg, bays, 'F1W')
expect('path 구간은 obstacle_stop 이 false 여도 라이다 감시 (path_obstacle_stop)', raw[0].get('obstacle') is True
       and not cfg.get('obstacle_stop'), (raw[0].get('obstacle'), cfg.get('obstacle_stop')))

print('12) drive_mode nav 면 예전 그대로 (코드 기본값도 nav, 12-17 설정 파일 기본은 path)')
raw, _ = mc.plan(C(1, mc.MOVE, ['R5', 'R6']), cfg_n, bays, 'R4')
expect('nav', [s['type'] for s in raw] == ['nav'], [s['type'] for s in raw])
expect('코드 기본값 nav · 설정 파일 path', mc.DEFAULT_CFG['drive_mode'] == 'nav' and cfg['drive_mode'] == 'path', (mc.DEFAULT_CFG['drive_mode'],))
import tempfile
with open(os.path.join(HERE, 'move_config.yaml'), encoding='utf-8') as f:
    text = f.read()
with tempfile.NamedTemporaryFile('w', suffix='.yaml', dir=HERE, delete=False, encoding='utf-8') as f:
    f.write(text + '\ndrive_mode: pathh\n')
try:
    mc.load_config(f.name)
    ok = False
except ValueError:
    ok = True
finally:
    os.unlink(f.name)
expect('drive_mode 오타는 설정 읽을 때 에러', ok)

# ---------- 12-16 jiu: 2차 검토 수정 (PATH_mode_fixes_2026-12-16.md 1 · 4 · 5 · 6) ----------

def mv_reports(ev):
    return [(s_, m) for _, s_, _, _, m in ev if m.startswith(('OBSTACLE', 'RESUME'))]


print('21) 제자리 회전 자리(꼬리가 쓸고 갈 곳)에 물체 → 돌지 않고 섬 → 치우면 0.8초 뒤 마저 돎 (검토 1)')
spot = (G['R6'][0] + 0.12 * math.cos(math.radians(225)), G['R6'][1] + 0.12 * math.sin(math.radians(225)))
r, io = mc.MoveRunner(cfg, bays, robot_id=4), FakeIO(*G['R6'], 0, obstacle=(spot[0], spot[1], 5.0))
ev = run(r, io, [(0, C(1, mc.MOVE, ['R5']))])
expect('도착', short(ev)[-1] == ('ARRIVED', 1, 'R5'), short(ev))
expect('물체가 있는 동안(5초 전) 회전 명령 없음 · 치운 뒤 0.8초 넘어 돎', io.turn_ang_t and io.turn_ang_t[0] >= 5.8, io.turn_ang_t[:3])
expect('로그: 회전 중 라이다 정지 → 비었음', any('제자리 회전 중 라이다 정지' in l for l in io.logs)
       and any('회전 자리 비었음' in l for l in io.logs))
expect('FM 알림 OBSTACLE → RESUME', [m.split(' (')[0] for _, m in mv_reports(ev)] == ['OBSTACLE 회전 자리의 장애물 감지', 'RESUME'],
       mv_reports(ev))
r, io = mc.MoveRunner(cfg, bays, robot_id=4), FakeIO(*G['R6'], 0, obstacle=(G['R6'][0] + 0.5, G['R6'][1] + 0.5, None))
ev = run(r, io, [(0, C(1, mc.MOVE, ['R5']))])
expect('쓸고 갈 자리 밖(70cm) 물체는 무시하고 바로 돎', io.turn_ang_t and io.turn_ang_t[0] < 1.0 and short(ev)[-1][0] == 'ARRIVED',
       (io.turn_ang_t[:1], short(ev)[-1]))
r, io = mc.MoveRunner(dict(cfg, path_turn_guard=False), bays, robot_id=4), FakeIO(*G['R6'], 0, obstacle=(spot[0], spot[1], None))
ev = run(r, io, [(0, C(1, mc.MOVE, ['R5']))])
expect('path_turn_guard: false 면 예전처럼 지도만 보고 돎', io.sweep_calls == 0 and short(ev)[-1][0] == 'ARRIVED', io.sweep_calls)

print('22) 회전 자리가 계속 막힘 → obstacle_timeout 뒤 FAILED')
r, io = mc.MoveRunner(dict(cfg, obstacle_stop=True, obstacle_timeout=5.0), bays, robot_id=4), \
    FakeIO(*G['R6'], 0, obstacle=(spot[0], spot[1], None))
ev = run(r, io, [(0, C(1, mc.MOVE, ['R5']))], until=30.0)
expect('FAILED (회전 자리 막힘)', short(ev)[-1][0] == 'FAILED' and '회전 자리' in ev[-1][4], ev[-1])
expect('약 5초 뒤 · 회전 명령 0번', 5.0 < ev[-1][0] < 7.0 and not io.turn_ang_t, (ev[-1][0], io.turn_ang_t[:2]))

print('23) sweep_hits 계산 (실제 몸 모양): 꼬리 쪽 · 앞쪽 · 먼 점')
expect('0° → 90° 돌 때 225° 방향 12cm 점에 닿음', pp.sweep_hits([spot[0]], [spot[1]], G['R6'], 0.0, math.pi / 2) is not None)
expect('0° → -90° (반대로) 돌면 그 점은 안 지나감',
       pp.sweep_hits([spot[0]], [spot[1]], G['R6'], 0.0, -math.pi / 2) is None)
expect('30cm 밖 점은 안 닿음', pp.sweep_hits([G['R6'][0] - 0.30], [G['R6'][1]], G['R6'], 0.0, math.pi) is None)

print('24) 장애물 가장자리 깜빡임: 섰다 · 갔다 반복해도 FM 알림은 OBSTACLE 1번 · RESUME 1번 (검토 6)')
cfg_o = dict(cfg, obstacle_stop=True)
r, io = mc.MoveRunner(cfg_o, bays, robot_id=4), FakeIO(*G['R4'], -90, obstacle=(2.04, 0.85, 9.0), blink=(3.0, 9.0, 1.3))
ev = run(r, io, [(0, C(1, mc.MOVE, ['R5', 'R6', 'CA4']))])
mv = mv_reports(ev)
expect('도착', short(ev)[-1] == ('ARRIVED', 1, 'CA4'), short(ev)[-1])
expect('실제로 2번 넘게 섰음 (깜빡임 재현)', io.cancels >= 2, io.cancels)
expect('알림 OBSTACLE 1번 · RESUME 1번', [m.split(' ')[0] for _, m in mv] == ['OBSTACLE', 'RESUME'], mv)
r, io = mc.MoveRunner(dict(cfg_o, obstacle_resume_hold=0.0), bays, robot_id=4), \
    FakeIO(*G['R4'], -90, obstacle=(2.04, 0.85, 9.0), blink=(3.0, 9.0, 1.3))
ev = run(r, io, [(0, C(1, mc.MOVE, ['R5', 'R6', 'CA4']))])
expect('obstacle_resume_hold: 0 이면 예전처럼 설 때마다 알림', len(mv_reports(ev)) >= 4, len(mv_reports(ev)))

print('25) body (몸 꼭짓점 하나로): 라이다 감시 · 경로 검사가 같은 값 (검토 4)')
import tempfile
with open(os.path.join(HERE, 'move_config.yaml'), encoding='utf-8') as f:
    text = f.read()
body = [[0.045, 0.057], [0.045, -0.057], [-0.075, -0.057], [-0.177, -0.042], [-0.177, 0.042], [-0.075, 0.057]]
with tempfile.NamedTemporaryFile('w', suffix='.yaml', dir=HERE, delete=False, encoding='utf-8') as f:
    f.write(text + f'\nbody: {body}\n')
try:
    cb, _ = mc.load_config(f.name)
finally:
    os.unlink(f.name)
expect('footprint = path_footprint = body', cb['footprint'] == body and cb['path_footprint'] == body)
seg = mc._drive('R5', *G['R5'], 0.0, dict(cb, drive_mode='path'), False)
expect('path 구간 foot = body', seg['foot'] == body, seg.get('foot'))
expect('감시기 꼭짓점 = body (6점)', pp.body_corners(cb['footprint']) == [tuple(q) for q in body])
expect('body 없으면 예전 그대로 (감시 네모 · 경로 기본 바구니형)',
       pp.body_corners(cfg['footprint']) == [(0.055, 0.055), (0.055, -0.055), (-0.177, -0.055), (-0.177, 0.055)]
       and cfg['path_footprint'] is None)

print('26) path 모드 비켜 가기: 재배지 F1 고랑(28cm)에 물체(가장자리가 가운데에서 6cm) → 서서 2초 → 비전으로 반대쪽 4cm 비켜 지나감 '
      '→ 지금 자리에서 경로 다시 → F1E (검토 5)')
cfg_a = dict(cfg, obstacle_stop=True, obstacle_avoid=True)
r, io = mc.MoveRunner(cfg_a, bays, robot_id=4), FakeIO(*G['F1W'], 0, obstacle=(0.55, G['F1W'][1] + 0.06, None),
                                                     vision=dict(side=-1.0))
ev = run(r, io, [(0, C(1, mc.MOVE, ['F1M', 'F1E']))], until=90.0)
expect('보고', [e for e in short(ev) if e[0] != 'ACCEPTED'] == [('PASSED', 1, 'F1M'), ('ARRIVED', 1, 'F1E')], short(ev))
expect('비전 1번 · 경로 주행 중 비전 켜짐 없음', io.v_runs == 1 and io.vision_while_path == 0, (io.v_runs, io.vision_while_path))
expect('경로 2번 (처음 · 비켜 간 뒤)', len(io.sends) == 2, len(io.sends))
p2 = io.sends[1][1]
expect('다시 보낸 경로는 물체 뒤에서 시작 · 되돌아가지 않음', p2[0][0] > 0.55 and all(b[0] >= a[0] - 1e-6 for a, b in zip(p2, p2[1:])),
       (round(p2[0][0], 3),))
kind_logs = [l for l in io.logs if '비켜 가기 끝' in l or 'FollowPath 전송' in l]
fits = FIT.fits_path(p2)
expect('다시 만든 경로 몸이 지도에 들어감 (28cm 고랑, 4cm 비킨 자리)', fits, kind_logs[-1][-80:] if kind_logs else '')
expect('FM 알림 OBSTACLE → RESUME', [m.split(' ')[0] for _, m in mv_reports(ev)] == ['OBSTACLE', 'RESUME'], mv_reports(ev))
expect('F1E 도착', at(io, 'F1E'), (round(io.x, 3), round(io.y, 3)))

print('27) path 모드 비켜 가기: 모퉁이(R4, 4cm 호) 25cm 앞 물체(안쪽 5cm) → 바깥쪽으로 비켜 지나감 → R4 를 거쳐 R5')
r, io = mc.MoveRunner(cfg_a, bays, robot_id=4), FakeIO(*G['R3'], 0, obstacle=(G['R4'][0] - 0.25, G['R4'][1] - 0.05, None),
                                                     vision=dict(side=1.0, past=0.10))
ev = run(r, io, [(0, C(1, mc.MOVE, ['R4', 'R5']))], until=90.0)
expect('보고', [e for e in short(ev) if e[0] != 'ACCEPTED'] == [('PASSED', 1, 'R4'), ('ARRIVED', 1, 'R5')], short(ev))
expect('비전 1번 · 경로 2번', io.v_runs == 1 and len(io.sends) == 2, (io.v_runs, len(io.sends)))
p2 = io.sends[1][1]
expect('다시 만든 경로 몸이 지도에 들어감', FIT.fits_path(p2), [l for l in io.logs if 'FollowPath 전송' in l][-1][-60:])
expect('R5 도착', at(io, 'R5'), (round(io.x, 3), round(io.y, 3)))

print('28) 025 온보드 주행으로 비켜 가기 (DONE 안 보냄, 12-16 044): F1 고랑 물체 → 서서 2초 → 비전 WAITING 1초 → 비켜 지나 가운데로 → GO '
      '→ 오케스트레이터가 지남 판단 → 비전 끄고 경로 다시 → F1E')
r, io = mc.MoveRunner(cfg_a, bays, robot_id=4), FakeIO(*G['F1W'], 0, obstacle=(0.55, G['F1W'][1] + 0.06, None),
                                                     vision=dict(side=-1.0, style='025'))
ev = run(r, io, [(0, C(1, mc.MOVE, ['F1M', 'F1E']))], until=90.0)
expect('보고', [e for e in short(ev) if e[0] != 'ACCEPTED'] == [('PASSED', 1, 'F1M'), ('ARRIVED', 1, 'F1E')], short(ev))
expect('비전 1번 · 경로 주행 중 비전 켜짐 없음', io.v_runs == 1 and io.vision_while_path == 0, (io.v_runs, io.vision_while_path))
expect('경로 2번 (처음 · 비켜 간 뒤)', len(io.sends) == 2, len(io.sends))
end_log = [l for l in io.logs if '비켜 가기 끝' in l]
expect('오케스트레이터가 끝 판단 (몸 뒤끝이 지남 · 경로선 · 비전 GO)', bool(end_log) and '비전 GO' in end_log[0] and '지남' in end_log[0],
       end_log[0][-90:] if end_log else io.logs[-5:])
p2 = io.sends[1][1] if len(io.sends) > 1 else [(0, 0, 0)]
expect('다시 보낸 경로는 몸 뒤끝(17.7cm)+5cm 가 물체를 지난 뒤', p2[0][0] - 0.177 >= 0.55 + 0.05 - 0.01, round(p2[0][0], 3))
expect('비전이 너무 멀리 가지 않음 (물체 뒤 50cm 안에서 끔)', p2[0][0] < 0.55 + 0.50, round(p2[0][0], 3))
expect('WAITING 으로 실패하지 않음', not any('주행 상태가 아님' in l for l in io.logs))
expect('FM 알림 OBSTACLE → RESUME', [m.split(' ')[0] for _, m in mv_reports(ev)] == ['OBSTACLE', 'RESUME'], mv_reports(ev))
expect('F1E 도착', at(io, 'F1E'), (round(io.x, 3), round(io.y, 3)))

print('29) 025 가 가운데로 와도 GO 를 안 냄 → 경로 따라 avoid_max_m(0.4) 넘게 가면 실패 → 다시 섬 → 물체가 뒤라 비어서 경로 다시 → F1E')
r, io = mc.MoveRunner(dict(cfg_a, avoid_max_m=0.4), bays, robot_id=4), FakeIO(
    *G['F1W'], 0, obstacle=(0.55, G['F1W'][1] + 0.06, None), vision=dict(side=-1.0, style='025', never_go=True))
ev = run(r, io, [(0, C(1, mc.MOVE, ['F1M', 'F1E']))], until=90.0)
expect('보고', [e for e in short(ev) if e[0] != 'ACCEPTED'] == [('PASSED', 1, 'F1M'), ('ARRIVED', 1, 'F1E')], short(ev))
expect('최대 거리로 비켜 가기 실패 기록', any('avoid_max_m' in l for l in io.logs), [l for l in io.logs if '비켜' in l][-3:])
expect('비전 1번 (물체가 뒤라 또 비켜 가지 않음)', io.v_runs == 1, io.v_runs)

print('30) 장애물 위치를 모름 (회전 원 감지 등) → 기준선 따라 avoid_clear_m(30cm) 가고 GO 면 끝')
r, io = mc.MoveRunner(cfg_a, bays, robot_id=4), FakeIO(*G['F1W'], 0, obstacle=(0.55, G['F1W'][1] + 0.06, None),
                                                     vision=dict(side=-1.0, style='025', no_hit=True))
ev = run(r, io, [(0, C(1, mc.MOVE, ['F1M', 'F1E']))], until=90.0)
end_log = [l for l in io.logs if '비켜 가기 끝' in l]
expect('위치 모름 → 지나간 거리로 끝', bool(end_log) and '위치 모름' in end_log[0], end_log[0][-80:] if end_log else '')
expect('F1E 도착', at(io, 'F1E'), (round(io.x, 3), round(io.y, 3)))

print('31) 025 가 비켜 가다 목표 근처까지 옴 (물체가 F1E 앞 45cm) → 기준선 끝에서 비전 끄고 도착')
r, io = mc.MoveRunner(cfg_a, bays, robot_id=4), FakeIO(*G['F1W'], 0, obstacle=(G['F1E'][0] - 0.45, G['F1W'][1] + 0.06, None),
                                                     vision=dict(side=-1.0, style='025', never_go=True))
ev = run(r, io, [(0, C(1, mc.MOVE, ['F1M', 'F1E']))], until=90.0)
expect('보고 끝 ARRIVED F1E', short(ev)[-1][:3] == ('ARRIVED', 1, 'F1E'), short(ev))
expect('F1E 를 크게 지나치지 않음 (5cm 안)', io.x <= G['F1E'][0] + 0.05, round(io.x, 3))
expect('지난 뒤 목표 30cm 안에서 비전 끔 (avoid_end_left, 12-16 F2 줄 끝까지 가던 것)',
       any('비켜 가기 끝' in l and '목표' in l and 'cm 앞' in l for l in io.logs), [l for l in io.logs if '비켜' in l][-2:])

def side_check(io, k_send, lat_expect):
    """다시 보낸 경로: 첫 점 옆 거리 · 바구니 뒤끝(17.7cm)이 처음 옆 거리보다 벽 쪽으로 더 간 양(cm)"""
    p = io.sends[k_send][1]
    y_line = G['F1W'][1]
    lat0 = p[0][1] - y_line
    worst = 0.0
    for x, y, a in p:            # 뒤끝 왼쪽 · 오른쪽 모서리의 옆 위치
        for sy in (0.055, -0.055):
            ry = y + math.sin(a) * (-0.177) + math.cos(a) * sy
            wall_side = math.copysign(1.0, lat0)
            worst = max(worst, wall_side * (ry - (p[0][1] + math.cos(p[0][2]) * sy * 1.0)) if sy * wall_side > 0 else worst)
    return lat0, worst

print('32) (12-16 19:28 mate4 F2) 좁은 줄 가운데 물체 → 025 가 벽 옆 7cm 로 지나 가운데로 못 돌아옴 (바구니) · GO → '
      '옆으로 떨어진 채 넘김 → 나란히 가다 천천히 합류 → F1E')
r, io = mc.MoveRunner(cfg_a, bays, robot_id=4), FakeIO(*G['F1W'], 0, obstacle=(0.45, G['F1W'][1] + 0.0, None),
                                                     vision=dict(side=-1.0, style='025', shift=0.07, no_recenter=True))
ev = run(r, io, [(0, C(1, mc.MOVE, ['F1M', 'F1E']))], until=90.0)
expect('보고', [e for e in short(ev) if e[0] != 'ACCEPTED'] == [('PASSED', 1, 'F1M'), ('ARRIVED', 1, 'F1E')], short(ev))
end_log = [l for l in io.logs if '비켜 가기 끝' in l]
expect('옆으로 떨어진 채 넘김 (나란히 → 합류)', bool(end_log) and '나란히' in end_log[0], end_log[0][-90:] if end_log else io.logs[-4:])
send_log = [l for l in io.logs if 'FollowPath 전송' in l]
expect('합류 경로를 보냄', len(send_log) >= 2 and '합류' in send_log[1], send_log[1][-80:] if len(send_log) > 1 else '')
lat0, worst = side_check(io, 1, -0.07)
expect('다시 보낸 경로 첫 점은 벽 옆 그대로 (옆 -6~-8cm)', -0.08 <= lat0 <= -0.06, round(lat0 * 100, 1))
expect('합류 동안 바구니 뒤끝이 벽 쪽으로 1.2cm 넘게 안 감', worst <= 0.012, round(worst * 100, 2))
expect('F1E 도착 (가운데로 합류해서)', at(io, 'F1E'), (round(io.x, 3), round(io.y, 3)))

print('33) 같은데 물체가 F1E 쪽 (남은 줄 < 합류 길이) → 끝까지 나란히, 목표 30cm 안에서 넘김')
r, io = mc.MoveRunner(cfg_a, bays, robot_id=4), FakeIO(*G['F1W'], 0, obstacle=(1.05, G['F1W'][1] + 0.0, None),
                                                     vision=dict(side=-1.0, style='025', shift=0.07, no_recenter=True))
ev = run(r, io, [(0, C(1, mc.MOVE, ['F1M', 'F1E']))], until=90.0)
expect('보고 끝 ARRIVED F1E', short(ev)[-1][:3] == ('ARRIVED', 1, 'F1E'), short(ev))
send_log = [l for l in io.logs if 'FollowPath 전송' in l]
expect('끝까지 나란히 또는 목표 앞에서 넘김', any('나란히' in l for l in io.logs), [l[-70:] for l in io.logs if '비켜 가기 끝' in l or '나란히' in l][-2:])
expect('비전이 줄 끝(F1E 3cm 앞)까지 가지 않음', not any('기준선 끝까지 옴' in l for l in io.logs))
expect('F1E 근처 도착 (옆 8cm 안)', math.dist((io.x, io.y), G['F1E']) <= 0.08, (round(io.x, 3), round(io.y, 3)))

print('34) (12-16 19:52 mate4) 빈틈 지난 뒤 F2W 6cm 앞 · 옆 6.5cm 에 서쪽 보고 섬 → 관제가 앞으로 나가는 길 F3W → F3M '
      '(관제 U턴 금지 패치) → 여기서는 못 돌고 몇 cm 앞에서 돎 → 앞으로 가서 돌고 F3M')
r, io = mc.MoveRunner(cfg, bays, robot_id=4), FakeIO(0.228, 2.155, 180)
ev = run(r, io, [(0, C(1, mc.MOVE, ['F3W', 'F3M']))], until=90.0)
expect('보고 PASSED F3W · ARRIVED F3M', [e for e in short(ev) if e[0] != 'ACCEPTED'] == [('PASSED', 1, 'F3W'), ('ARRIVED', 1, 'F3M')], short(ev))
cl = [l for l in io.logs if '가서 돎' in l or 'cm 감' in l or '제자리 회전' in l]
expect('앞으로 가서 돎 (돌지 않고 보내지 않음)', any('가서 돎' in l for l in cl) and not any('돌지 않고 보냄' in l for l in io.logs), cl[:3])
expect('앞으로 12cm 넘게 가지 않음 (줄 끝 벽)', all(not ('cm 감' in l) or float(l.split('앞으로 ')[1].split('cm')[0]) <= 12 for l in cl), cl[:3])
expect('F3M 도착', at(io, 'F3M'), (round(io.x, 3), round(io.y, 3)))

print('35) 같은 자리 · 가운데선 (F2W 6cm 앞) 에서 F3W 쪽 → 여기서 바로 돎 (앞으로 안 감)')
r, io = mc.MoveRunner(cfg, bays, robot_id=4), FakeIO(0.20, 2.22, 180)
ev = run(r, io, [(0, C(1, mc.MOVE, ['F3W', 'F3M']))], until=90.0)
expect('ARRIVED F3M', short(ev)[-1][:3] == ('ARRIVED', 1, 'F3M'), short(ev))
expect('앞으로 가지 않음', not any('가서 돎' in l for l in io.logs), [l for l in io.logs if '회전' in l][:2])

print('36) (12-16 20:25 mate4 F1) 비켜 가는 중에 관제가 다음 MOVE → 비켜 가기를 끊지 않고 이어받음 → F2E')
r, io = mc.MoveRunner(cfg_a, bays, robot_id=4), FakeIO(*G['F1W'], 0, obstacle=(0.72, G['F1M'][1], None), vision=dict(side=-1.0, style='025'))
ev = run(r, io, [(0, C(1, mc.MOVE, ['F1M'])), (9.0, C(2, mc.MOVE, ['F1E', 'F2E']))], until=90.0)
expect('보고 끝 ARRIVED F2E', short(ev)[-1][:3] == ('ARRIVED', 2, 'F2E'), short(ev))
expect('끊지 않고 이어받음', any('끊지 않고 이어서 비켜 감' in l for l in io.logs) and any('비켜 가기를 이어받음' in l for l in io.logs),
       [l for l in io.logs if 'move_cmd #2' in l][:1])
expect('비전은 한 번만 켬 (다시 서서 비켜 가기 2 없음)', sum('비전 주행 시작' in l for l in io.logs) == 1 and not any('비켜 가기 2' in l for l in io.logs))
expect('끝 판단은 장애물을 지나서', any('비켜 가기 끝' in l and '지남' in l for l in io.logs), [l[-80:] for l in io.logs if '비켜 가기 끝' in l])
expect('F2E 도착', at(io, 'F2E'), (round(io.x, 3), round(io.y, 3)))
expect('시간이 음수 아님', all('(-' not in l for l in io.logs if 'DONE (' in l), [l for l in io.logs if 'DONE (' in l])

print('37) 물체가 목표 바로 앞 (F1M 18cm 앞) · 다음 명령 없음 → 비켜 가며 목표에 옴 → 옆 4cm 목표로 다시 보내지 않고 도착')
r, io = mc.MoveRunner(cfg_a, bays, robot_id=4), FakeIO(*G['F1W'], 0, obstacle=(0.72, G['F1M'][1], None), vision=dict(side=-1.0, style='025'))
ev = run(r, io, [(0, C(1, mc.MOVE, ['F1M']))], until=90.0)
expect('ARRIVED F1M (REROUTE · FAIL 아님)', short(ev)[-1][:3] == ('ARRIVED', 1, 'F1M'), short(ev))
expect('목표 8cm 안', math.dist((io.x, io.y), G['F1M']) <= 0.08, (round(io.x, 3), round(io.y, 3)))

print('38) (12-17 jiu) path 모드: 라이다로 서서 기다리는 동안 비전 준비(warm) → 비켜 가기 시작부터는 허가(enable)만')
r, io = mc.MoveRunner(cfg_a, bays, robot_id=4), FakeIO(*G['F1W'], 0, obstacle=(0.55, G['F1W'][1] + 0.06, None),
                                                     vision=dict(side=-1.0))
ev = run(r, io, [(0, C(1, mc.MOVE, ['F1M', 'F1E']))], until=90.0)
expect('도착', short(ev)[-1][:3] == ('ARRIVED', 1, 'F1E'), short(ev)[-1])
expect('준비 신호 ≥ 1.8초 먼저 · 첫 허가 뒤로는 없음', bool(io.warm_ts) and bool(io.en_ts)
       and io.en_ts[0] - io.warm_ts[0] >= 1.8 and max(io.warm_ts) <= io.en_ts[0],
       (io.warm_ts[:1], io.warm_ts[-1:], io.en_ts[:1]))

print('39) (12-17 15:07 mate1) 4-1 에서 나와 E1 북서 1~2cm · 북쪽을 봄 → MOVE [T2, TM]: T2 를 "지남" 으로 빼지 않음 (모퉁이 대각선 X)')
for (x, y) in [(1.425, 0.94), (1.39, 1.00), (1.38, 1.01)]:
    r, io = mc.MoveRunner(cfg, bays, robot_id=4), FakeIO(x, y, 87)
    r.last_node = 'E1'
    ev = run(r, io, [(0, C(1, mc.MOVE, ['T2', 'TM']))], until=40)
    p0 = io.sends[0][1] if io.sends else []
    expect(f'({x}, {y}): T2 를 안 뺌 · 경로가 T2 를 지남 · 지도에 맞음 · 보고 T2 → TM',
           not any('경로에서 뺌' in l for l in io.logs) and p0 and min(math.dist(q[:2], G['T2']) for q in p0) < 0.10
           and FIT.fits_path(p0) and not any('(old)' in l for l in io.logs)
           and short(ev) == [('ACCEPTED', 1, ''), ('PASSED', 1, 'T2'), ('ARRIVED', 1, 'TM')],
           ([l for l in io.logs if '뺌' in l or '전송' in l][:2], short(ev)))
print('   직선에서 실제로 지난 노드는 여전히 뺌: R4 를 지나 R3 쪽 6cm (선분 위) → MOVE [R4, R3]')
r, io = mc.MoveRunner(cfg, bays, robot_id=4), FakeIO(G['R4'][0] - 0.06, G['R4'][1], 180)
r.last_node = 'R5'
ev = run(r, io, [(0, C(1, mc.MOVE, ['R4', 'R3']))], until=40)
expect('R4 를 경로에서 뺌 (이미 지남) · R3 도착', any('R4 를 경로에서 뺌 (이미 지남)' in l for l in io.logs) and short(ev)[-1] == ('ARRIVED', 1, 'R3'),
       ([l for l in io.logs if '뺌' in l][:1], short(ev)))

print('40) (12-17) 바구니 없는 로봇 설정 (config/move_config_no_basket.yaml = move_config + no_basket.yaml)')
cfg_nb, bays_nb = mc.load_config(os.path.join(HERE, '..', 'farmmate_mission', 'config', 'move_config_no_basket.yaml'))
expect('몸 뒤 -7.5cm (라이다 감시 · 경로 검사 같은 값) · 후진 호 끔 · 비켜 가기는 공용 값 (12-17 mate1 카메라) · 나머지 그대로 (path · 칸 14)',
       cfg_nb['footprint'] == cfg_nb['path_footprint'] and min(q[0] for q in cfg_nb['footprint']) == -0.075
       and cfg_nb['path_rev_exit'] is False and cfg_nb['obstacle_avoid'] is True and cfg_nb['drive_mode'] == 'path'
       and len(bays_nb) == len(bays), (cfg_nb['footprint'], cfg_nb['path_rev_exit'], cfg_nb['obstacle_avoid']))
cfg_nb.update(obstacle_stop=False)
for ca, yd, nodes in (('CA2', -90, ['N1', 'R4']), ('CA3', 90, ['R5', 'R4'])):
    r, io = mc.MoveRunner(cfg_nb, bays_nb, robot_id=4), FakeIO(*G[ca], yd)
    r.last_node = ca
    ev = run(r, io, [(0, C(1, mc.MOVE, nodes))])
    # 작은 차체라도 출발 방향을 제자리 회전으로 뒤집는 옛 경로는 허용하지 않는다.
    expect_exit_stopped(f'{ca} 바구니 없음', ev, io, G[ca])

print('\n결과:', '모두 통과' if not fails else f'{fails}개 실패')
sys.exit(1 if fails else 0)
