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

import move_core as mc
import orch_core as core
import path_plan as pp

DT = 0.1
V = 0.15
HERE = os.path.dirname(os.path.abspath(__file__))
REASON = '진행 경로의 장애물 감지'
fails = 0


def expect(name, cond, info=''):
    global fails
    print(('  OK   ' if cond else '  FAIL ') + name + (f'  {info}' if info else ''))
    if not cond:
        fails += 1


class FakeIO:
    def __init__(self, x, y, yawd, obstacle=None, slip=1.0, check=False, lost_at=None):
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
        if check:
            self.heading_check = self._heading_check
            self.set_heading = self._set_heading

    def _heading_check(self, since):
        if self.t < since + 0.6:
            return 'wait'
        err = core.wrap(self.true_yaw - self.yaw)
        return (err if abs(math.degrees(err)) >= 8 else None), f'가짜 {math.degrees(err):+.0f}°'

    def _set_heading(self, yaw):
        self.set_yaws.append(round(math.degrees(yaw)))
        self.yaw = yaw
        return True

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
        if ang and self.nav_state == 'ACTIVE':
            self.turn_while_path += 1

    def log(self, text):
        self.logs.append(f'{self.t:6.1f} {text}')

    # 라이다 감시
    def _reason(self):
        if self.lost_at is not None and self.t >= self.lost_at:
            return '현재 경로상의 위치 미확인'
        o = self.obstacle
        if not o or (o[2] is not None and self.t >= o[2]):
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
        elif self.nav_state != 'ACTIVE':
            self.yaw = core.wrap(self.yaw + self.ang * DT)
            self.true_yaw = core.wrap(self.true_yaw + self.slip * self.ang * DT)
            self.x += self.lin * DT * math.cos(self.yaw)
            self.y += self.lin * DT * math.sin(self.yaw)


cfg, bays = mc.load_config(os.path.join(HERE, 'move_config.yaml'))
cfg['drive_mode'] = 'path'
G = cfg['graph_nodes']
FIT = pp.load_map(cfg['map_path'])
cfg_n, _ = mc.load_config(os.path.join(HERE, 'move_config.yaml'))   # drive_mode nav (기본)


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

print('13) C4 에서 나와 CA4 (남쪽을 봄) → MOVE [R6, R7]: 바구니형은 CA4 에서 못 돎 → 조금 돌고 후진 호로 R6 → R6 에서 돌아 R7')
r, io = mc.MoveRunner(cfg, bays, robot_id=4), FakeIO(*G['CA4'], -90)
r.last_node = 'CA4'
ev = run(r, io, [(0, C(1, mc.MOVE, ['R6', 'R7']))])
expect('보고', short(ev) == [('ACCEPTED', 1, ''), ('PASSED', 1, 'R6'), ('ARRIVED', 1, 'R7')], short(ev))
expect('첫 전송 = FollowPathReverse + general_goal_checker, 끝 = R6', io.sends[0][2] == 'FollowPathReverse' and io.checkers == ['general_goal_checker']
       and math.dist(io.sends[0][1][-1][:2], G['R6']) < 0.01, [x[2] for x in io.sends])
expect('후진 호 몸이 지도에 다 들어감', FIT.fits_path(io.sends[0][1]))
expect('그다음 R6 에서 제자리 회전 → FollowPathGraph 로 R7', len(io.sends) == 2 and io.sends[1][2] == 'FollowPathGraph' and io.max_ang > 0,
       ([x[2] for x in io.sends], io.max_ang))
expect('R7 도착', at(io, 'R7'), (io.x, io.y))

r, io = mc.MoveRunner(cfg, bays, robot_id=4), FakeIO(*G['CA3'], 90)
r.last_node = 'CA3'
ev = run(r, io, [(0, C(1, mc.MOVE, ['R5', 'R4']))])
expect('C3 (CA3 북쪽을 봄) → [R5, R4] 도 후진 호 → R5 → R4', short(ev) == [('ACCEPTED', 1, ''), ('PASSED', 1, 'R5'), ('ARRIVED', 1, 'R4')]
       and io.sends[0][2] == 'FollowPathReverse' and FIT.fits_path(io.sends[0][1]), (short(ev), [x[2] for x in io.sends]))

print('14) 같은 자리, 바구니 없는 로봇 (path_footprint) → CA4 에서 제자리 회전 후 앞으로 (후진 없음)')
cfg_p = dict(cfg, path_footprint=[[0.04, 0.056], [0.04, -0.056], [-0.075, -0.056], [-0.075, 0.056]])
r, io = mc.MoveRunner(cfg_p, bays, robot_id=4), FakeIO(*G['CA4'], -90)
r.last_node = 'CA4'
ev = run(r, io, [(0, C(1, mc.MOVE, ['R6', 'R7']))])
expect('보고', short(ev) == [('ACCEPTED', 1, ''), ('PASSED', 1, 'R6'), ('ARRIVED', 1, 'R7')], short(ev))
expect('후진 없음 · 회전 있음', all(x[2] == 'FollowPathGraph' for x in io.sends) and io.max_ang > 0, ([x[2] for x in io.sends], io.max_ang))

print('15) C1 · C2 · C3→N3: CA 에서 다음 노드가 정면 → 돌지도 후진하지도 않고 바로 앞으로')
for ca, yd, nodes in (('CA1', -90, ['N1', 'R4']), ('CA2', -90, ['N3', 'R4']), ('CA3', 90, ['N3', 'R4'])):
    r, io = mc.MoveRunner(cfg, bays, robot_id=4), FakeIO(*G[ca], yd)
    r.last_node = ca
    ev = run(r, io, [(0, C(1, mc.MOVE, nodes))])
    expect(f'{ca} → {nodes}', short(ev)[-1] == ('ARRIVED', 1, nodes[-1]) and io.max_ang == 0 and
           [x[2] for x in io.sends] == ['FollowPathGraph'], (short(ev), io.max_ang, [x[2] for x in io.sends]))

print('16) 후진 호는 충전 칸 앞에서 출발할 때만 (R5 에서 출발하면 rev_exit 없음)')
raw, _ = mc.plan(C(1, mc.MOVE, ['R6', 'R7']), cfg, bays, 'R5')
raw2, _ = mc.plan(C(1, mc.MOVE, ['R6', 'R7']), cfg, bays, 'CA4')
expect('R5 출발 False · CA4 출발 True (묶어도 유지)', raw[0]['rev_exit'] is False and raw2[0]['rev_exit'] is True and len(raw2) == 1,
       (raw[0]['rev_exit'], raw2[0]['rev_exit'], len(raw2)))

print('17) 관제가 모퉁이 노드를 빼고 보냄 (FM_SKIP_CORNER): CA2 에서 MOVE [R4] (N3 빠짐) → 로봇이 그래프로 N3 를 채움')
r, io = mc.MoveRunner(cfg, bays, robot_id=4), FakeIO(*G['CA2'], -90)
r.last_node = 'CA2'
ev = run(r, io, [(0, C(1, mc.MOVE, ['R4']))])
expect('보고 (채운 N3 도 PASSED)', short(ev) == [('ACCEPTED', 1, ''), ('PASSED', 1, 'N3'), ('ARRIVED', 1, 'R4')], short(ev))
p0 = io.sends[0][1]
expect('경로가 N3 모퉁이를 돎 (대각선 아님) · 몸이 지도에 들어감', min(math.dist(q[:2], G['N3']) for q in p0) < 0.10 and FIT.fits_path(p0),
       round(min(math.dist(q[:2], G['N3']) for q in p0), 3))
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

print('21) F1W 에서 서쪽을 봄 → MOVE [F1M, F1E] (12-16 mate4 실주행: 줄 안에서 못 돌아 2.5초마다 FAILED) → 줄 따라 후진')
for nm in ('F1W', 'F1M', 'F1E'):
    expect(f'{nm} 에서 제자리 180° 는 지도상 안 됨 (바구니형)', not pp.sweep_ok(FIT, *G[nm], math.pi, 0.0))
r, io = mc.MoveRunner(cfg, bays, robot_id=4), FakeIO(*G['F1W'], 180)
r.last_node = 'F1W'
ev = run(r, io, [(0, C(1, mc.MOVE, ['F1M', 'F1E']))])
expect('보고 (F1M 지나 F1E 도착)', short(ev) == [('ACCEPTED', 1, ''), ('PASSED', 1, 'F1M'), ('ARRIVED', 1, 'F1E')], short(ev))
expect('FollowPathReverse 하나로 끝까지 (줄 안에 돌 노드 없음)', [x[2] for x in io.sends] == ['FollowPathReverse'], [x[2] for x in io.sends])
expect('후진 경로 몸이 앞으로 갈 때만큼 지도에 들어감 · 몸은 서쪽을 봄',
       all(FIT.fits(*q) or not FIT.fits(q[0], q[1], pp.wrap(q[2] + math.pi)) for q in io.sends[0][1])
       and all(abs(pp.wrap(a - math.pi)) < 0.2 for _, _, a in io.sends[0][1]), io.sends[0][1][:2])
expect('F1E 도착 (줄 끝 벽에 바구니가 닿기 전 10cm 안에서 섬)', math.dist((io.x, io.y), G['F1E']) <= 0.10, (io.x, io.y))

r, io = mc.MoveRunner(dict(cfg, path_back_out=False), bays, robot_id=4), FakeIO(*G['F1W'], 180)
r.last_node = 'F1W'
raw, _ = mc.plan(C(1, mc.MOVE, ['F1M', 'F1E']), dict(cfg, path_back_out=False), bays, 'F1W')
expect('path_back_out: false 면 예전처럼 (후진 없음)', raw[0].get('back_out') is False, raw[0].get('back_out'))
raw, _ = mc.plan(C(1, mc.MOVE, ['F1M', 'F1E']), cfg, bays, 'F1W')
expect('path 구간은 obstacle_stop 이 false 여도 라이다 감시 (path_obstacle_stop)', raw[0].get('obstacle') is True
       and not cfg.get('obstacle_stop'), (raw[0].get('obstacle'), cfg.get('obstacle_stop')))

print('12) drive_mode 기본은 nav (예전 그대로)')
raw, _ = mc.plan(C(1, mc.MOVE, ['R5', 'R6']), cfg_n, bays, 'R4')
expect('nav', [s['type'] for s in raw] == ['nav'], [s['type'] for s in raw])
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

print('\n결과:', '모두 통과' if not fails else f'{fails}개 실패')
sys.exit(1 if fails else 0)
