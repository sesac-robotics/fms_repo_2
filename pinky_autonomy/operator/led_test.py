#!/usr/bin/env python3
"""상태별 LED 판단 시험 — ROS 없이 (python3 led_test.py) (2026-12-18)
실제 MoveRunner 를 path_test · move_test 의 가짜 로봇으로 돌리며 0.1초마다 led_state 를 적어, 바뀐 순서를 봄"""
import os
import sys
import types

import move_core as mc
import orch_core as core
from led_status import COLORS, LedOut, led_state

HERE = os.path.dirname(os.path.abspath(__file__))
fails = 0


def expect(name, cond, info=''):
    global fails
    print(('  OK   ' if cond else '  FAIL ') + name + (f'  {info}' if info else ''))
    fails += not cond


def common(name, end):
    """시험 파일의 앞부분(가짜 로봇 · 설정)만 가져옴 — 그 파일의 시험은 돌리지 않음"""
    m = types.ModuleType(name)
    m.__file__ = os.path.join(HERE, name + '.py')
    with open(m.__file__, encoding='utf-8') as f:
        text = f.read()
    assert end in text, (name, end)
    exec(compile(text.split(end)[0], m.__file__, 'exec'), m.__dict__)
    return m


P = common('path_test', '\ndef short(ev):')
M = common('move_test', "\nprint('1)")
R6 = P.G['R6']


def states(runner, io, cmds, until=90.0, tail=0.5):
    cmds, out, idle_t = list(cmds), [led_state(runner)], None
    while io.t < until:
        while cmds and cmds[0][0] <= io.t + 1e-9:
            runner.command(io, cmds.pop(0)[1], io.t)
        runner.tick(io, io.t)
        s = led_state(runner)
        if s != out[-1]:
            out.append(s)
        io.step()
        if not cmds and not runner.busy():
            idle_t = idle_t if idle_t is not None else io.t
            if io.t - idle_t > tail:
                break
    return out


def runner(cfg=None, bays=None):
    return mc.MoveRunner(cfg or P.cfg, bays or P.bays, robot_id=4)


cfg_a = dict(P.cfg, obstacle_stop=True, obstacle_avoid=True)

print('1) 이동: 대기 → 주행 → 대기')
s = states(runner(), P.FakeIO(*P.G['F1W'], 0), [(0.5, P.C(1, mc.MOVE, ['F1M', 'F1E']))])
expect('순서', s == ['idle', 'drive', 'idle'], s)

print('2) 장애물이 잠깐 있다 사라짐: 주행 → 감지 → 주행')
s = states(runner(dict(P.cfg, obstacle_stop=True)), P.FakeIO(*P.G['F1W'], 0, obstacle=(0.55, P.G['F1W'][1], 8.0)),
           [(0.5, P.C(1, mc.MOVE, ['F1M', 'F1E']))])
expect('순서', s == ['idle', 'drive', 'obstacle', 'drive', 'idle'], s)

print('3) 장애물이 그대로 있음: 주행 → 감지 → 비켜 가기 → 주행')
s = states(runner(cfg_a), P.FakeIO(*P.G['F1W'], 0, obstacle=(0.55, P.G['F1W'][1] + 0.06, None),
                                   vision=dict(side=-1.0, style='025')), [(0.5, P.C(1, mc.MOVE, ['F1M', 'F1E']))])
expect('순서', s == ['idle', 'drive', 'obstacle', 'avoid', 'drive', 'idle'], s)

print('4) 제자리 회전 자리가 막힘 → 감지, 비면 주행')
s = states(runner(), P.FakeIO(*R6, 0, obstacle=(R6[0] - 0.085, R6[1] - 0.085, 5.0)), [(0.5, P.C(1, mc.MOVE, ['R5']))])
expect('순서', s == ['idle', 'drive', 'obstacle', 'drive', 'idle'], s)

print('5) 돌 자리로 조금 나가는 중 막힘 → 감지')
io = P.FakeIO(*R6, 0)
r = runner(dict(P.cfg, obstacle_stop=True))
r.command(io, P.C(1, mc.MOVE, ['R5']), 0.0)
r.tick(io, 0.0)
seg = r.mission.cur
seg.phase, seg.t_phase, seg.creep = 'creep', io.t, dict(d=0.05, x0=R6[0], y0=R6[1])
io.sweep_check = lambda *a: '막힘'
r.tick(io, 0.1)
a = led_state(r)
io.sweep_check = lambda *a: None
r.tick(io, 0.2)
expect('막힘 → 비었음', (a, led_state(r)) == ('obstacle', 'drive'), (a, led_state(r)))

print('6) 칸 들어가기 · 나오기')
io = M.FakeIO()
io.x, io.y = 2.2, 1.9
s = states(runner(M.cfg, M.bays), io, [(0.5, M.C(1, mc.DOCK_IN, [('S_F', 2.25, 1.93), ('S8', 2.512, 2.068)], slot='S8'))])
expect('들어가기: 칸 앞까지 주행 → 준비 → 도킹', s == ['idle', 'drive', 'dock_prep', 'dock', 'idle'], s)
s = states(runner(M.cfg, M.bays), M.FakeIO(), [(0.5, M.C(1, mc.DOCK_OUT, [('S_F', 0.6, 0.0)], slot='S8'))])
expect('나오기: 도킹 → 접근 노드까지 주행', s == ['idle', 'dock', 'drive', 'idle'], s)

print('7) 명령 구간 종류별 (충전소 정렬 · 줄 맞추기 · V 도킹 · 나오기)')


def fake(kind, typ, **kw):
    cur = types.SimpleNamespace(kind=kind, **kw)
    return types.SimpleNamespace(mission=types.SimpleNamespace(cur=cur, segs=[cur]), cmd=types.SimpleNamespace(type=typ))


def planned(cmd, cfg):
    """실제 계획의 구간마다 (종류, LED 상태)"""
    segs = core.build_segments(mc.plan(cmd, cfg, P.bays, None)[0], P.bays)
    out = []
    for seg in segs:
        seg.phase = ''
        out.append((seg.kind, led_state(types.SimpleNamespace(mission=types.SimpleNamespace(cur=seg, segs=segs), cmd=cmd))))
    return out


for c in ('C1', 'C2', 'C3', 'C4'):
    ch = P.cfg['chargers'][c]
    cmd = mc.Cmd(1, mc.DOCK_IN, [ch['approach'], c], [ch['ax'], ch['tx']], [ch['ay'], ch['ty']], [0.0, 0.0], c)
    s = planned(cmd, dict(P.cfg, charger_mode='lidar'))
    expect(f'{c} 들어가기 (V 라이다)', s == [('path', 'drive'), ('align', 'dock_prep'), ('line', 'dock_prep'), ('dock', 'dock')], s)
    s = planned(cmd, dict(P.cfg, charger_mode='map'))
    expect(f'{c} 들어가기 (지도 후진): 마지막 후진만 점등', s[-1] == ('line', 'dock')
           and all(x[1] == 'dock_prep' for x in s[1:-1]), s)
expect('충전소 나오기', led_state(fake('drive', mc.DOCK_OUT, phase='')) == 'dock')
expect('MOVE 안의 align 은 주행', led_state(fake('align', mc.MOVE, phase='')) == 'drive')
expect('비전 구간 막힘은 감지', led_state(fake('vision', mc.MOVE, phase='drive', state='BLOCKED')) == 'obstacle')

print('8) STOP → 대기, 추종 → 주행')
s = states(runner(), P.FakeIO(*P.G['F1W'], 0), [(0.5, P.C(1, mc.MOVE, ['F1M', 'F1E'])), (2.0, mc.Cmd(2, mc.STOP))])
expect('STOP', s == ['idle', 'drive', 'idle'], s)
if hasattr(mc, 'FollowMode'):
    r = runner()
    r.follow.state = mc.FollowMode.ON
    expect('추종', led_state(r) == 'drive')
else:
    print('  (추종이 없는 버전 → 추종 시험 건너뜀)')

print('8-2) 명령 실패 → 꺼짐, 다음 명령이 오면 다시')
r, io = runner(), P.FakeIO(*P.G['F1W'], 0)
io.path_ready = lambda: False            # Nav2 없음 → 5초 뒤 FAILED
s = states(r, io, [(0.5, P.C(1, mc.MOVE, ['F1M', 'F1E']))])
expect('실패하면 꺼진 채로', s == ['idle', 'drive', 'failed'], s)
io.path_ready = lambda: True
s = states(r, io, [(io.t, P.C(2, mc.MOVE, ['F1M', 'F1E']))])
expect('다음 명령 → 주행 → 대기', s == ['failed', 'drive', 'idle'], s)
r.command(io, mc.Cmd(3, 9, ['A'], [0.0], [0.0], [0.0]), io.t)
expect('잘못된 명령(모르는 종류)도 실패', led_state(r) == 'failed')
r.command(io, mc.Cmd(4, mc.STOP), io.t)
expect('실패 뒤 STOP → 대기', led_state(r) == 'idle')

print('9) LedOut: 바뀔 때 한 번, 실패하면 2초 뒤 다시, 성공해도 10초마다 다시, 서버가 없어도 안 멈춤')


class Client:
    srv_name, ready, ok = '/mate4/set_led', True, True

    def __init__(self):
        self.sent = []

    def service_is_ready(self):
        return self.ready

    def call_async(self, req):
        self.sent.append(req.command)
        res = types.SimpleNamespace(success=self.ok, message='x')
        return types.SimpleNamespace(add_done_callback=lambda cb: cb(types.SimpleNamespace(result=lambda: res)))


logs = []
led = LedOut.__new__(LedOut)
led.log, led.retry, led.refresh = logs.append, 2.0, 10.0
led.shown, led.next_t, led.no, led.warned, led.result = None, 0.0, 0, None, None
led.SetLed = types.SimpleNamespace(Request=lambda: types.SimpleNamespace())
led.client = c = Client()


def go(state, t0, sec):
    n = len(c.sent)
    for i in range(int(sec * 10)):
        led.tick(state, t0 + i / 10)
    return c.sent[n:]


expect('대기 5초 → rainbow 한 번', go('idle', 0.0, 5) == ['rainbow'])
expect('주행으로 바뀌면 바로 fill', go('drive', 5.0, 5) == ['fill'])
expect('계속 주행 10초 → 다시 한 번', go('drive', 10.0, 9) == ['fill'])
c.ok = False
expect('실패하면 2초마다 다시', len(go('dock', 19.0, 5)) == 3, c.sent[-3:])
c.ready = False
expect('서버가 없으면 안 보냄', go('idle', 24.0, 5) == [])
expect('같은 알림은 한 번만', len(logs) == 2, logs)
c.ready = c.ok = True
expect('서버가 돌아오면 다시 보냄', go('idle', 29.0, 3) == ['rainbow'])

led.update(None, 31.9)
expect('판단 중 예외도 밖으로 안 나감', any('상태 판단 실패' in x for x in logs))
c.service_is_ready = lambda: 1 / 0
expect('부르다 예외가 나도 밖으로 안 나감', go('drive', 32.0, 1) == [])

expect('색: 주행 초록 · 감지 · 회피 빨강 · 도킹 노랑 · 대기 무지개',
       COLORS['drive'][1:] == (0, 255, 0) and COLORS['obstacle'][1:] == (255, 0, 0)
       and COLORS['failed'][0] == 'clear' and COLORS['avoid'] == ('fill', 255, 0, 0) and COLORS['dock'] == ('fill', 255, 180, 0)
       and COLORS['dock_prep'] == ('blink', 255, 180, 0) and COLORS['idle'][0] == 'rainbow')

print('\n결과: ' + ('모두 통과' if not fails else f'{fails}개 실패'))
sys.exit(1 if fails else 0)
