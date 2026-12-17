#!/usr/bin/env python3
"""
추종 상태 시험 — ROS 없이 가짜 로봇으로 (12-16, python3 follow_test.py)

FM follow_cmd 로 추종 상태에 들어가 Nav2 값을 추종용으로 바꾸고, STOP · move_cmd 로 나오며 읽어 둔 값으로 되돌리는지.
가짜 Nav2 파라미터 서비스: get · set 이 delay 초 뒤 답함. fail_get / fail_set / deaf 로 실패 · 무응답 흉내.
가짜 Nav2 주행: 목표를 받으면 0.15m/s 로 곧장 (move_test 와 같은 방식, 간단히)
"""
import copy
import math
import sys
import tempfile
from pathlib import Path
import yaml

import move_core as mc

DT = 0.1
fails = 0
# 12-17: xy_goal_tolerance 도 추종 중 바뀜 (팀 0.05 → 추종 0.03)
TEAM = {'controller_server': {'FollowPath.desired_linear_vel': 0.12, 'general_goal_checker.yaw_goal_tolerance': 0.15,
                              'general_goal_checker.xy_goal_tolerance': 0.05},
        'velocity_smoother': {'max_velocity': [0.14, 0.0, 0.55], 'min_velocity': [-0.08, 0.0, -0.55]}}
BASKET = {'controller_server': {'FollowPath.desired_linear_vel': 0.10, 'general_goal_checker.yaw_goal_tolerance': 0.22,
                                'general_goal_checker.xy_goal_tolerance': 0.05},
          'velocity_smoother': {'max_velocity': [0.12, 0.0, 0.40], 'min_velocity': [-0.10, 0.0, -0.40]}}


class FakeIO:
    def __init__(self, params=TEAM, delay=0.3, fail_get=(), fail_set=(), deaf=()):
        self.t = 0.0
        self.x, self.y, self.yaw = 0.0, 0.0, 0.0
        self.params = copy.deepcopy(params)
        self.delay, self.fail_get, self.fail_set, self.deaf = delay, set(fail_get), set(fail_set), set(deaf)
        self.jobs, self.no = {}, 0
        self.goal, self.nav_state, self.sent_goals, self.cancels = None, None, [], 0
        self.yaw_tol_at_goal = []          # 목표 보낼 때의 yaw 허용 (칸 앞 정렬이 추종 값으로 돌면 안 됨)
        self.calls = []                    # (시각, 'get'|'set', node, 값)
        self.logs = []

    # ---- 파라미터 서비스 ----
    def _job(self, fn):
        self.no += 1
        self.jobs[self.no] = (self.t + self.delay, fn)
        return self.no

    def param_get(self, node, names):
        self.calls.append((round(self.t, 1), 'get', node, list(names)))

        def fn():
            if node in self.deaf:
                return None
            if node in self.fail_get:
                return ('err', '서비스 없음')
            return ('ok', {n: copy.deepcopy(self.params[node][n]) for n in names})
        return self._job(fn)

    def param_set(self, node, values):
        self.calls.append((round(self.t, 1), 'set', node, copy.deepcopy(values)))

        def fn():
            if node in self.deaf:
                return None
            if node in self.fail_set:
                return ('err', 'not dynamic')
            self.params[node].update(copy.deepcopy(values))
            return ('ok', None)
        return self._job(fn)

    def param_poll(self, no):
        due, fn = self.jobs.get(no, (None, None))
        if due is None or self.t < due:
            return None
        r = fn()
        if r is not None:
            del self.jobs[no]
        return r

    # ---- 주행 (간단) ----
    def pose(self):
        return self.x, self.y, self.yaw

    def nav_ready(self, through=False):
        return True

    def nav_send(self, x, y, yaw):
        self.goal, self.nav_state = (x, y, yaw), 'ACTIVE'
        self.sent_goals.append((round(self.t, 1), x, y))
        self.yaw_tol_at_goal.append(self.params['controller_server']['general_goal_checker.yaw_goal_tolerance'])

    def nav_send_through(self, poses):
        self.nav_send(*poses[-1])

    def nav_remaining(self):
        return 1 if self.nav_state == 'ACTIVE' else None

    def nav_result(self):
        return None if self.nav_state == 'ACTIVE' else self.nav_state

    def nav_cancel(self):
        self.cancels += 1
        if self.nav_state == 'ACTIVE':
            self.nav_state = 'CANCELED'

    def clear_costmaps(self):
        pass

    def vision_enable(self, on):
        pass

    def vision_status(self):
        return None, math.inf

    def dock_enable(self, on, topic='dock'):
        pass

    def dock_bay(self, name, topic='dock'):
        pass

    def dock_status(self, topic='dock'):
        return None, math.inf

    def cmd(self, lin, ang):
        pass

    def log(self, text):
        self.logs.append(f'{self.t:6.1f} {text}')

    def step(self):
        self.t += DT
        if self.nav_state == 'ACTIVE':
            gx, gy, gyaw = self.goal
            d = math.hypot(gx - self.x, gy - self.y)
            if d <= 0.15 * DT:
                self.x, self.y, self.yaw, self.nav_state = gx, gy, gyaw, 'SUCCEEDED'
            else:
                self.x += 0.15 * DT * (gx - self.x) / d
                self.y += 0.15 * DT * (gy - self.y) / d


CFG = dict(mc.DEFAULT_CFG, graph_nodes={}, vision_edges={}, nav_through=False)
CFG['follow_nav2'] = mc.load_follow_nav2('nav2_follow.yaml')
CFG['follow_nav2_file'] = None
FOLLOW = CFG['follow_nav2']


def run(runner, io, script, until=30.0):
    """script: [(시각, ('F', action, reason) | ('M', Cmd))] → 이벤트 [(시각, state, cmd_no, node)]"""
    script = sorted(script, key=lambda s: s[0])
    out = []
    while io.t < until:
        while script and script[0][0] <= io.t + 1e-9:
            ev = script.pop(0)[1]
            if ev[0] == 'F':
                runner.follow_cmd(io, 4, ev[1], ev[2], 'card-7', io.t)
            else:
                runner.command(io, ev[1], io.t)
        runner.tick(io, io.t)
        for e in runner.events:
            out.append((round(io.t, 1), mc.STATE_NAME[e[0]], e[1], e[2]))
        runner.events.clear()
        io.step()
    return out


def mv(no, x=0.6, y=0.0, rid=4):
    return mc.Cmd(no, mc.MOVE, ['N1'], [x], [y], [0.0], '', rid)


def expect(name, cond, info=''):
    global fails
    print(('  OK   ' if cond else '  FAIL ') + name + (f'  {info}' if info else ''))
    if not cond:
        fails += 1


def new(**kw):
    return mc.MoveRunner(CFG, None, robot_id=4), FakeIO(**kw)


S, U, P, X = mc.F_START, mc.F_UPDATE, mc.F_PAUSE, mc.F_STOP

print('1) START → 지금 값 읽기 → 추종 값 쓰기 → ON / UPDATE · PAUSE 동안 유지 / STOP → 읽어 둔 값으로 → OFF')
r, io = new()
states = {}


def watch(script, until):
    global states
    seq = []
    out = []
    script = sorted(script, key=lambda s: s[0])
    while io.t < until:
        while script and script[0][0] <= io.t + 1e-9:
            ev = script.pop(0)[1]
            if ev[0] == 'F':
                r.follow_cmd(io, 4, ev[1], ev[2], 'card-7', io.t)
            else:
                r.command(io, ev[1], io.t)
        r.tick(io, io.t)
        if not seq or seq[-1][1] != r.follow.state:
            seq.append((round(io.t, 1), r.follow.state))
        for e in r.events:
            out.append((round(io.t, 1), mc.STATE_NAME[e[0]], e[1], e[2]))
        r.events.clear()
        io.step()
    return seq, out


script = [(0.5, ('F', S, 0))] + [(1.0 + 0.2 * k, ('F', U, 0)) for k in range(20)] + [(5.5, ('F', P, 1)), (8.0, ('F', S, 3)),
                                                                                     (10.0, ('F', X, 0))]
seq, _ = watch(script, 13.0)
expect('상태 OFF → ENTER → ON → LEAVE → OFF', [s for _, s in seq] == ['OFF', 'ENTER', 'ON', 'LEAVE', 'OFF'], seq)
on_t = dict((s, t) for t, s in seq)
expect('ON 은 읽기 + 쓰기 뒤 (0.5 + 0.3 + 0.3 = 1.1초 무렵)', 1.0 <= on_t['ON'] <= 1.3, on_t)
expect('PAUSE(LOST) · START(FOUND) 로 다시 읽거나 쓰지 않음', [c[1] for c in io.calls].count('get') == 2, io.calls)
expect('끝난 뒤 팀 값 그대로', io.params == TEAM, io.params)
sets = [c for c in io.calls if c[1] == 'set']
expect('추종 값 쓰기 2번 + 되돌리기 2번', len(sets) == 4, sets)
expect('추종 값 = nav2_follow.yaml', sets[0][3] == FOLLOW[sets[0][2]] and sets[1][3] == FOLLOW[sets[1][2]], sets[:2])

print('2) 추종 중 move_cmd (FM 이 STOP 없이 이동시킴) → 값 되돌린 뒤 이동, 목표 보낼 때 yaw 허용 = 팀 값')
r, io = new()
seq, ev = watch([(0.5, ('F', S, 0)), (3.0, ('M', mv(11)))], 12.0)
expect('상태 … ON → LEAVE → OFF', [s for _, s in seq][-3:] == ['ON', 'LEAVE', 'OFF'], seq)
expect('move_cmd 는 되돌린 뒤 ACCEPTED (3.0초 + 0.3)', ev and ev[0][1] == 'ACCEPTED' and ev[0][0] >= 3.3, ev[:2])
expect('목표 보낼 때 yaw 허용 0.15 (추종 3.14 아님)', io.yaw_tol_at_goal == [0.15], io.yaw_tol_at_goal)
expect('도착 ARRIVED', [e[1] for e in ev] == ['ACCEPTED', 'ARRIVED'], ev)

print('3) 바구니 로봇 (원래 값이 다름) → 그 값으로 되돌림')
r, io = new(params=BASKET)
watch([(0.5, ('F', S, 0)), (4.0, ('F', X, 0))], 6.0)
expect('바구니 값 그대로', io.params == BASKET, io.params)

print('4) velocity_smoother 못 읽음 → 그 노드는 안 바꾸고 controller 만 / 되돌리기도 controller 만')
r, io = new(fail_get=['velocity_smoother'])
seq, _ = watch([(0.5, ('F', S, 0)), (2.0, ('F', U, 0))], 2.5)
expect('ON (못 읽은 것 표시)', r.follow.state == 'ON' and 'velocity_smoother' in r.follow.note, (r.follow.state, r.follow.note))
expect('controller 는 추종 값, smoother 는 팀 값', io.params['controller_server'] == {**TEAM['controller_server'], **FOLLOW['controller_server']}
       and io.params['velocity_smoother'] == TEAM['velocity_smoother'], io.params)
watch([(3.0, ('F', X, 0))], 5.0)
expect('끝난 뒤 팀 값', io.params == TEAM, io.params)
expect('smoother 에는 set 안 함', not [c for c in io.calls if c[1] == 'set' and c[2] == 'velocity_smoother'], io.calls)

print('5) 파라미터 서비스 무응답 → 3초 뒤 못 읽은 것으로 보고 ON (값 안 바꿈) / 나올 때 되돌릴 것 없음')
r, io = new(deaf=['controller_server', 'velocity_smoother'])
seq, _ = watch([(0.5, ('F', S, 0))], 5.0)
expect('ENTER 3초 뒤 ON', [s for _, s in seq] == ['OFF', 'ENTER', 'ON'] and 3.4 <= dict((s, t) for t, s in seq)['ON'] <= 3.8, seq)
expect('set 안 함', not [c for c in io.calls if c[1] == 'set'], io.calls)
seq, ev = watch([(6.0, ('M', mv(12)))], 12.0)
expect('move_cmd 바로 실행 (되돌릴 것 없음)', ev and ev[0][1] == 'ACCEPTED' and ev[0][0] <= 6.2, ev[:1])

print('6) 추종 값 쓰기 거절 (실행 중 못 바꾸는 값) → 기록하고 ON, 나올 때는 읽어 둔 값으로 되돌리기 시도')
r, io = new(fail_set=['velocity_smoother'])
watch([(0.5, ('F', S, 0))], 2.0)
expect('ON + 못 바꿈 표시', r.follow.state == 'ON' and '못 바꿈' in r.follow.note, r.follow.note)
watch([(2.5, ('F', X, 0))], 4.0)
expect('OFF, 되돌리기 실패 기록', r.follow.state == 'OFF' and any('되돌리기 실패' in l for l in io.logs), io.logs[-3:])

print('7) 이동 중에 START → 이동 멈춤 (FAILED 보고 없음), Nav2 취소, 추종 ON')
r, io = new()
seq, ev = watch([(0.0, ('M', mv(13, x=1.5))), (2.0, ('F', S, 0))], 4.0)
expect('ACCEPTED 뒤 보고 없음', [e[1] for e in ev] == ['ACCEPTED'], ev)
expect('Nav2 취소 1번', io.cancels == 1, io.cancels)
expect('추종 ON', r.follow.state == 'ON', seq)

print('8) STOP 뒤 늦게 온 UPDATE → 무시 (뒤에 온 FM 이동을 멈추지 않음)')
r, io = new()
seq, ev = watch([(0.5, ('F', S, 0)), (3.0, ('F', X, 0)), (4.0, ('M', mv(14))), (4.2, ('F', U, 0)), (4.4, ('F', P, 1))], 12.0)
expect('추종 다시 안 들어감', [s for _, s in seq] == ['OFF', 'ENTER', 'ON', 'LEAVE', 'OFF'], seq)
expect('이동 끝까지 (ACCEPTED → ARRIVED)', [e[1] for e in ev] == ['ACCEPTED', 'ARRIVED'], ev)
expect('무시 기록 한 번', sum('무시' in l for l in io.logs) == 1, [l for l in io.logs if '무시' in l])

print('9) 되돌리는 중에 START (작업자가 바로 다시 호출) → 다 되돌린 뒤 다시 들어감')
r, io = new()
seq, _ = watch([(0.5, ('F', S, 0)), (3.0, ('F', X, 0)), (3.1, ('F', S, 0))], 6.0)
expect('OFF → … → LEAVE → (OFF) → ENTER → ON', [s for _, s in seq][-3:] == ['LEAVE', 'ENTER', 'ON'], seq)
expect('추종 값', io.params['controller_server']['general_goal_checker.yaw_goal_tolerance'] == 3.14, io.params)
expect('추종 값 도착 3 cm (12-17)', io.params['controller_server']['general_goal_checker.xy_goal_tolerance'] == 0.03, io.params)
watch([(6.5, ('F', X, 0))], 8.0)
expect('다시 끝내면 팀 값', io.params == TEAM, io.params)

print('10) 되돌리는 중에 move_cmd 가 또 옴 → 마지막 것만 되돌린 뒤 실행')
r, io = new()
seq, ev = watch([(0.5, ('F', S, 0)), (3.0, ('M', mv(15, x=0.3))), (3.1, ('M', mv(16, x=0.6)))], 12.0)
expect('#16 만 ACCEPTED · ARRIVED', [(e[1], e[2]) for e in ev] == [('ACCEPTED', 16), ('ARRIVED', 16)], ev)

print('11) 다른 robot_id 의 follow_cmd → 무시')
r, io = new()
r.follow_cmd(io, 5, S, 0, 'x', 0.0)
expect('OFF 그대로', r.follow.state == 'OFF')

print('12) follow_nav2: {} → 상태만 바꿈 (서비스 안 부름)')
cfg2 = dict(CFG, follow_nav2={})
r, io = mc.MoveRunner(cfg2, None, robot_id=4), FakeIO()
r.follow_cmd(io, 4, S, 0, 'x', 0.0)
expect('바로 ON, 호출 없음', r.follow.state == 'ON' and not io.calls, (r.follow.state, io.calls))

print('13) follow_idle_s 3 → follow_cmd 가 3초 끊기면 되돌림 (기본은 끔)')
cfg3 = dict(CFG, follow_idle_s=3.0)
r, io = mc.MoveRunner(cfg3, None, robot_id=4), FakeIO()
seq, _ = watch([(0.5, ('F', S, 0)), (1.0, ('F', U, 0))], 6.0)
expect('4초 무렵 LEAVE → OFF', [s for _, s in seq][-2:] == ['LEAVE', 'OFF'] and io.params == TEAM, seq)

print('14) 실제 설정 파일에서 추종 YAML을 읽는다')
cfg4, _ = mc.load_config('move_config.yaml')
expect('follow_nav2 = nav2_follow.yaml 값', cfg4['follow_nav2'] == mc.load_follow_nav2('nav2_follow.yaml'), cfg4['follow_nav2'])

print('15) 다음 추종에서 변경된 YAML을 다시 읽고, 종료 시 팀 값을 복원한다')
with tempfile.TemporaryDirectory() as directory:
    path = Path(directory) / 'nav2_follow.yaml'
    data = yaml.safe_load(Path('nav2_follow.yaml').read_text())
    path.write_text(yaml.safe_dump(data))
    cfg5 = dict(CFG, follow_nav2_file=str(path))
    r, io = mc.MoveRunner(cfg5, None, robot_id=4), FakeIO(params=BASKET)
    watch([(0.5, ('F', S, 0)), (3.0, ('F', X, 0))], 4.0)
    expect('첫 추종 종료 후 바구니 팀 값 복원', io.params == BASKET, io.params)
    data['/**/controller_server']['ros__parameters']['FollowPath']['desired_linear_vel'] = .035
    path.write_text(yaml.safe_dump(data))
    watch([(4.2, ('F', S, 0))], 6.0)
    expect('두 번째 시작 때 YAML 변경값 적용', io.params['controller_server']['FollowPath.desired_linear_vel'] == .035, io.params)
    watch([(6.1, ('F', X, 0))], 8.0)
    expect('두 번째 종료 후 바구니 팀 값 복원', io.params == BASKET, io.params)

print('\n결과: ' + ('모두 통과' if fails == 0 else f'{fails}개 실패'))
sys.exit(1 if fails else 0)
