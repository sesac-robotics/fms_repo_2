#!/usr/bin/env python3
"""
move_core 시험 — ROS 없이 가짜 로봇으로 (python3 move_test.py) (2026-12-09)

가짜 로봇: Nav2 목표를 받으면 0.15m/s 로 곧장 가서 (거리/0.15 + 0.5)초 뒤 도착. 새 목표는 앞 목표를 바로 대신함(선점)
          비전: 하트비트 동안 0.06m/s 로 지금 방향으로 / 도킹: 요청 뒤 3초에 DONE
검사: 보고 순서 · cmd_no · Nav2 와 비전 동시 주행 없음 · 취소 횟수
"""
import math
import os
import sys

import move_core as mc
import orch_core as core

DT = 0.1
HERE = os.path.dirname(os.path.abspath(__file__))
fails = 0


class FakeIO:
    def __init__(self, nav_fail_at=None, dock_result='DONE', dock_secs=3.0):
        self.dock_secs = dock_secs
        self.t = 0.0
        self.x, self.y, self.yaw = 0.0, 0.0, 0.0
        self.goal, self.goal_t, self.nav_state = None, None, None
        self.nav_fail_at = nav_fail_at     # 이 번째 목표는 ABORTED
        self.n_goals, self.cancels, self.clears = 0, 0, 0
        self.v_en_t, self.v_text, self.v_t = -9.0, 'PAUSED GO err=+0.00', 0.0
        self.d_req, self.d_state, self.d_bay, self.d_en, self.d_start = 0, 'IDLE', '-', False, None
        self.dock_result = dock_result
        self.dock_bays_seen = []
        self.dock_topics = set()
        self.simul = 0
        self.n_through, self.through = 0, False
        self.lin, self.ang = 0.0, 0.0
        self.logs = []

    # Nav2
    def pose(self):
        return self.x, self.y, self.yaw

    def nav_ready(self, through=False):
        return True

    def nav_send(self, x, y, yaw):
        self.n_goals += 1
        self._path([(x, y, yaw)])
        self.through = False

    def nav_send_through(self, poses):
        self.n_goals += 1
        self.n_through += 1
        self._path(list(poses))
        self.through = True

    def _path(self, poses):
        """poses 를 0.15m/s 로 차례로 지나 마지막에 섬 (경유 지점에서 서지 않음)"""
        self.goal = poses[-1]
        self.pts = [(self.x, self.y)] + [(p[0], p[1]) for p in poses]
        self.cum = [0.0]
        for a, b in zip(self.pts, self.pts[1:]):
            self.cum.append(self.cum[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
        self.goal_t = self.t + self.cum[-1] / 0.15 + 0.5
        self.nav_state = 'PENDING'
        self.start = (self.x, self.y, self.t)

    def nav_remaining(self):
        if not self.nav_active():
            return None
        s_ = (self.t - self.start[2]) * 0.15
        return max(1, sum(1 for c in self.cum[1:] if c > s_ + 1e-9))

    def nav_result(self):
        return None if self.nav_state in ('PENDING', 'ACTIVE') else self.nav_state

    def nav_cancel(self):
        if self.goal is not None:
            self.cancels += 1
            self.goal, self.nav_state = None, 'CANCELED'

    def clear_costmaps(self):
        self.clears += 1

    def nav_active(self):
        return self.goal is not None and self.nav_state in ('PENDING', 'ACTIVE')

    # 비전
    def vision_enable(self, on):
        self.v_en_t = self.t if on else -9.0

    def vision_driving(self):
        return self.t - self.v_en_t < 1.0

    def vision_status(self):
        return self.v_text, self.t - self.v_t

    # 도킹
    def dock_enable(self, on, topic='dock'):
        self.dock_topics.add(topic)
        if on and not self.d_en and self.d_state in ('IDLE', 'DONE', 'FAIL'):
            self.d_req += 1
            self.d_state, self.d_start = 'APPROACH', self.t
        if not on and self.d_state not in ('IDLE', 'DONE', 'FAIL'):
            self.d_state = 'FAIL'
        self.d_en = on

    def dock_bay(self, name, topic='dock'):
        self.d_bay = name
        self.dock_bays_seen.append(name)

    def dock_status(self, topic='dock'):
        return f'{self.d_state} req={self.d_req} run=- bay={self.d_bay} dist=- lat=- yaw=- | ', 0.0

    def cmd(self, lin, ang):
        self.lin, self.ang = lin, ang

    def log(self, text):
        self.logs.append(f'{self.t:6.1f} {text}')

    def step(self):
        self.t += DT
        if self.nav_active():
            if self.n_goals == self.nav_fail_at and self.t > self.start[2] + 1.0:
                self.nav_state = 'ABORTED'
            elif self.t >= self.goal_t:
                self.x, self.y, self.yaw = self.goal
                self.nav_state = 'SUCCEEDED'
            else:
                self.nav_state = 'ACTIVE'
                s_ = min(self.cum[-1], (self.t - self.start[2]) * 0.15)
                k = max(i for i in range(len(self.cum)) if self.cum[i] <= s_ + 1e-12)
                if k >= len(self.pts) - 1:
                    self.x, self.y = self.pts[-1]
                else:
                    f = (s_ - self.cum[k]) / max(1e-9, self.cum[k + 1] - self.cum[k])
                    a, b = self.pts[k], self.pts[k + 1]
                    self.x, self.y = a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f
        if not self.nav_active() and not self.vision_driving():     # drive · align 은 /cmd_vel 직접
            self.yaw += self.ang * DT
            self.x += self.lin * DT * math.cos(self.yaw)
            self.y += self.lin * DT * math.sin(self.yaw)
        if self.vision_driving():
            self.x += 0.06 * DT * math.cos(self.yaw)
            self.y += 0.06 * DT * math.sin(self.yaw)
            self.v_text = 'DRIVING GO err=+0.00'
        else:
            self.v_text = 'PAUSED GO err=+0.00'
        self.v_t = self.t
        if self.d_state == 'APPROACH' and self.t - self.d_start > self.dock_secs:
            self.d_state = self.dock_result if self.dock_result != 'FAIL' else 'FAIL'
        if self.nav_active() and self.vision_driving():
            self.simul += 1


def run(runner, io, cmds, until=120.0):
    """cmds: [(시각, Cmd)] → 이벤트 [(시각, state 이름, cmd_no, node, message)]"""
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


def expect(name, cond, info=''):
    global fails
    print(('  OK   ' if cond else '  FAIL ') + name + (f'  {info}' if info else ''))
    if not cond:
        fails += 1


def short(ev):
    return [(s, n, node) for _, s, n, node, _ in ev]


# 설정: 실제 move_config.yaml + 가짜 비전 길 하나 (가짜 노드 V1 → V2)
cfg, bays = mc.load_config(os.path.join(HERE, 'move_config_1208.yaml'))
cfg['graph_nodes'] = {}   # 1~12 는 그래프 없이
cfg['vision_edges'][('V1', 'V2')] = dict(end_nav=True, segments=[dict(
    type='vision', name='가짜 통로', exit=[1.0, 0.5], exit_radius=0.05, end_on_no_path=False, timeout=40)])



def new(**kw):
    io = FakeIO(**kw)
    return mc.MoveRunner(cfg, bays, robot_id=4), io


def C(no, typ, pts=(), slot='', rid=4):
    names = [p[0] for p in pts]
    return mc.Cmd(no, typ, names, [p[1] for p in pts], [p[2] for p in pts], [p[3] if len(p) > 3 else 0.0 for p in pts],
                  slot, rid)


print('1) MOVE 노드 2개 → ACCEPTED, PASSED A, ARRIVED B')
r, io = new()
ev = run(r, io, [(0, C(1, mc.MOVE, [('A', 0.5, 0, 0), ('B', 1.0, 0, 0)]))])
expect('보고 순서', short(ev) == [('ACCEPTED', 1, ''), ('PASSED', 1, 'A'), ('ARRIVED', 1, 'B')], short(ev))
expect('B 에 섬', abs(io.x - 1.0) < 1e-6, f'x={io.x:.2f}')

print('2) MOVE 중 다음 MOVE → 취소 없이 이어서, 앞 명령 보고 없음')
r, io = new()
ev = run(r, io, [(0, C(1, mc.MOVE, [('A', 1.0, 0), ('B', 2.0, 0)])), (3.0, C(2, mc.MOVE, [('B', 2.0, 0), ('C', 3.0, 0)]))])
expect('보고', short(ev) == [('ACCEPTED', 1, ''), ('ACCEPTED', 2, ''), ('PASSED', 2, 'B'), ('ARRIVED', 2, 'C')], short(ev))
expect('Nav2 취소 0번', io.cancels == 0, f'cancels={io.cancels}')

print('3) 같은 cmd_no 다시 · 다른 robot_id → 무시')
r, io = new()
ev = run(r, io, [(0, C(5, mc.MOVE, [('A', 0.3, 0)])), (0.5, C(5, mc.MOVE, [('A', 0.3, 0)])), (0.6, C(6, mc.MOVE, [('Z', 9, 9)], rid=3))])
expect('보고 한 벌만', short(ev) == [('ACCEPTED', 5, ''), ('ARRIVED', 5, 'A')], short(ev))

print('4) 비전 길 V1 → V2: 비전 뒤 Nav2, 동시 주행 없음')
r, io = new()
ev = run(r, io, [(0, C(1, mc.MOVE, [('V1', 0.5, 0.5)])), (6.0, C(2, mc.MOVE, [('V2', 1.05, 0.5)]))])
kinds = [l for l in io.logs if 'move_cmd #2' in l]
expect('#2 구간 = vision → nav', bool(kinds) and 'vision:가짜 통로 → nav:V2' in kinds[0], kinds[:1])
expect('보고', short(ev)[-1] == ('ARRIVED', 2, 'V2'), short(ev))
expect('Nav2·비전 동시 0', io.simul == 0, f'{io.simul}')

print('5) DOCK_IN [S_F, S8] → PASSED S_F, 칸 앞 0.30m nav, 도킹 S8, DONE S8')
r, io = new()
io.x, io.y = 2.2, 1.9
ev = run(r, io, [(0, C(1, mc.DOCK_IN, [('S_F', 2.25, 1.93), ('S8', 2.512, 2.068)], slot='S8'))])
expect('보고', short(ev) == [('ACCEPTED', 1, ''), ('PASSED', 1, 'S_F'), ('DONE', 1, 'S8')], short(ev))
expect('도킹 노드에 S8', 'S8' in io.dock_bays_seen and io.d_req == 1)
sx, sy, _ = core.bay_stage(bays, 'S8', 0.30)
expect('칸 앞 목표 = stage 0.30', any(f'x={sx:.2f} y={sy:.2f}' in l for l in io.logs), f'({sx:.2f}, {sy:.2f})')

print('6) DOCK_IN 모르는 칸 PAD_3 → 접근 노드까지 가서 DONE')
r, io = new()
ev = run(r, io, [(0, C(1, mc.DOCK_IN, [('PAD_3F', 0.5, 0), ('PAD_3', 0.7, 0)], slot='PAD_3'))])
expect('보고', short(ev) == [('ACCEPTED', 1, ''), ('DONE', 1, 'PAD_3')], short(ev))
expect('메시지에 도킹 없음', '도킹 없음' in ev[-1][4], ev[-1][4])
expect('접근 노드에 섬', abs(io.x - 0.5) < 1e-6)

print('7) DOCK_OUT S8 → 도킹 노드 칸에서 나오기(S8@out) → S_F nav (지금 방향 그대로) → DONE')
r, io = new()
ev = run(r, io, [(0, C(1, mc.DOCK_OUT, [('S_F', 0.6, 0.0)], slot='S8'))])
expect('보고', short(ev) == [('ACCEPTED', 1, ''), ('DONE', 1, 'S_F')], ev)
expect('도킹 노드에 S8@out', 'S8@out' in io.dock_bays_seen, io.dock_bays_seen)
expect('그다음 S_F 로', abs(io.x - 0.6) < 1e-6, (io.x, io.y))

print('8) STOP → Nav2 취소, 보고 없음')
r, io = new()
ev = run(r, io, [(0, C(1, mc.MOVE, [('A', 3.0, 0)])), (2.0, C(2, mc.STOP))])
expect('보고', short(ev) == [('ACCEPTED', 1, '')], short(ev))
expect('취소 1번, 멈춤', io.cancels == 1 and not r.busy())

print('9) Nav2 실패 → FAILED (node = 마지막으로 지난 노드)')
r, io = new(nav_fail_at=1)       # 지나가기 한 번 (A 0.1m 를 지난 뒤 1초에 ABORTED)
ev = run(r, io, [(0, C(1, mc.MOVE, [('A', 0.1, 0), ('B', 1.0, 0)]))])
expect('보고', short(ev) == [('ACCEPTED', 1, ''), ('PASSED', 1, 'A'), ('FAILED', 1, 'A')], short(ev))
expect('이유에 ABORTED', 'ABORTED' in ev[-1][4], ev[-1][4])

print('10) 도킹 FAIL → FAILED, 다시 보낸 같은 구간(새 cmd_no) 은 처음부터')
r, io = new(dock_result='FAIL')
io.x, io.y = 2.2, 1.9
cmd = [('S_F', 2.25, 1.93), ('S8', 2.512, 2.068)]
ev = run(r, io, [(0, C(1, mc.DOCK_IN, cmd, 'S8'))])
expect('보고', short(ev)[-1][0] == 'FAILED' and short(ev)[-1][2] == 'S_F', short(ev))
io.dock_result = 'DONE'
ev = run(r, io, [(io.t + 2.0, C(2, mc.DOCK_IN, cmd, 'S8'))])
expect('다시 → DONE', short(ev)[-1] == ('DONE', 2, 'S8'), short(ev))

print('11) 도킹 중 새 MOVE → 도킹 멈춤(하트비트 끔) 뒤 주행')
r, io = new(dock_secs=20.0)
io.x, io.y = 2.2, 1.9
ev = run(r, io, [(0, C(1, mc.DOCK_IN, [('S_F', 2.25, 1.93), ('S8', 2.512, 2.068)], 'S8')),
                 (7.0, C(2, mc.MOVE, [('A', 2.0, 1.5)]))])
expect('도킹 노드 FAIL(중지)로', io.d_state == 'FAIL', io.d_state)
expect('보고 (#1 DONE 없음)', short(ev) == [('ACCEPTED', 1, ''), ('PASSED', 1, 'S_F'), ('ACCEPTED', 2, ''), ('ARRIVED', 2, 'A')], short(ev))

print('12) 잘못된 명령 (길이 다름) → FAILED 명령 오류')
r, io = new()
bad = mc.Cmd(1, mc.MOVE, ['A', 'B'], [0.1], [0.1], [0.0], '', 4)
ev = run(r, io, [(0, bad)])
expect('보고', short(ev) == [('FAILED', 1, '')] and '명령 오류' in ev[0][4], ev)

print('13) 실제 설정 + FM 그래프: R_1 → R_S 비전, S_E · S_F Nav2, DOCK_IN S8')
import json
g = json.load(open(os.path.join(HERE, 'robot_graph_1208.json'), encoding='utf-8'))
cfg2, bays2 = mc.load_config(os.path.join(HERE, 'move_config_1208.yaml'))
def gc(no, typ, names, slot=''):
    pts = []
    for i, n in enumerate(names):
        x, y = (g['nodes'][n] if n in g['nodes'] else (g['slots'][n]['x'], g['slots'][n]['y']))
        nx = names[i + 1] if i + 1 < len(names) else None
        if nx and nx in g['nodes']:
            yaw = math.atan2(g['nodes'][nx][1] - y, g['nodes'][nx][0] - x)
        elif i > 0:
            px, py = pts[-1][1], pts[-1][2]
            yaw = math.atan2(y - py, x - px)
        else:
            yaw = 0.0
        pts.append((n, x, y, yaw))
    return C(no, typ, pts, slot)
raw, marks = mc.plan(gc(1, mc.MOVE, ['R_1', 'R_S']), cfg2, bays2, 'B_E')
expect('B_E → R_1 은 Nav2 (설정 없음), R_1 → R_S 는 vision + nav', [r_['type'] for r_ in raw] == ['nav', 'vision', 'nav'], [r_['type'] for r_ in raw])
raw, marks = mc.plan(gc(2, mc.MOVE, ['R_1']), cfg2, bays2, 'R_S')
expect('R_S → R_1 은 align + vision (Nav2 없음)', [r_['type'] for r_ in raw] == ['align', 'vision'], [r_['type'] for r_ in raw])
raw, marks = mc.plan(gc(3, mc.DOCK_IN, ['S_F', 'S8'], 'S8'), cfg2, bays2, 'S_E')
segs = core.build_segments(raw, bays2)
expect('DOCK_IN S8 = nav S8 앞(S_F 옆, S_F 건너뜀) → 정렬 → dock S8', [s_.kind for s_ in segs] == ['nav', 'align', 'dock'] and segs[2].p['bay'] == 'S8'
       and marks == [(mc.PASSED, 'S_F', ''), None, (mc.DONE, 'S8', '')], [(s_.kind, s_.name) for s_ in segs])
d = math.hypot(segs[0].p['x'] - g['nodes']['S_F'][0], segs[0].p['y'] - g['nodes']['S_F'][1])
expect('S8 앞 지점이 S_F 에서 2cm 안 (그래프와 오늘 실측 일치)', d < 0.02, f'{d * 100:.1f}cm')
for slot in g['kinds']['shelf']:
    raw, _ = mc.plan(gc(9, mc.DOCK_IN, [g['slots'][slot]['approach'], slot], slot), cfg2, bays2, None)
    if not any(r_['type'] == 'dock' for r_ in core.expand_bays(raw, bays2)):
        expect(f'선반 칸 {slot} 도킹', False)
expect('선반 12칸 모두 bays.yaml 로 도킹', True)
raw, marks = mc.plan(gc(10, mc.DOCK_IN, ['PAD_3F', 'PAD_3'], 'PAD_3'), cfg2, bays2, None)
expect('충전 칸 PAD_3 = 접근 노드까지만', [r_['type'] for r_ in raw] == ['nav'] and marks[-1][0] == mc.DONE)

print('14) 켠 직후 지금 노드 = 그래프에서 15cm 안 가장 가까운 노드 → R_1 → R_S 비전')
r, io = new()
r.cfg = cfg2
io.x, io.y, io.yaw = 2.50, 2.81, math.radians(-156)
ev = run(r, io, [(0, gc(1, mc.MOVE, ['R_S']))], until=2.0)
expect('R_1 에서 출발로 봄 → 비전 구간', any('지금 노드 = R_1' in l for l in io.logs) and any('vision:' in l for l in io.logs),
       [l for l in io.logs if 'move_cmd' in l][:1])
r, io = new()
r.cfg = cfg2
io.x, io.y = 2.30, 2.50
run(r, io, [(0, gc(1, mc.MOVE, ['R_S']))], until=1.0)
expect('15cm 밖이면 모름 → Nav2', not any('지금 노드' in l for l in io.logs) and any('nav:R_S' in l for l in io.logs))

print('15) 새 지도 설정 (move_config.yaml, bays_mate2): DOCK_IN = 칸 앞(bay_stage, 12-15 0.21m) → 통로 방향 정렬 → 도킹')
cfg3, bays3 = mc.load_config(os.path.join(HERE, 'move_config.yaml'))
cfg3.update(obstacle_stop=False, obstacle_avoid=False, drive_mode='nav')   # 시험은 현장 설정(12-16 jiu 켬, 12-17 path)과 무관하게 — 가짜 로봇엔 감시 · 비전 · FollowPath 없음 (path 는 path_test)
cfg3l = dict(cfg3)                    # 12-14: 기본 = 충전 칸 V 라이다 도킹 (28). 18 ~ 27 은 지도 방식(map)으로 시험
cfg3['charger_mode'] = 'map'
expect('칸 14개(1-1~4-4), 재배지 비전 길 0 (12-16 지도 비전 구간 뺌), 그래프 노드 60', len(bays3) == 14 and '2-2' in bays3 and len(cfg3['vision_edges']) == 0 and len(cfg3['graph_nodes']) == 60)
for slot in bays3:
    ex, ey, oyaw = bays3[slot]
    c = mc.Cmd(1, mc.DOCK_IN, ['A', slot], [ex + 0.2 * math.cos(oyaw), 0], [ey + 0.2 * math.sin(oyaw), 0], [0, 0], slot, 4)
    raw, marks = mc.plan(c, cfg3, bays3, None)
    segs = core.build_segments(raw, bays3)
    d = math.hypot(segs[0].p['x'] - ex, segs[0].p['y'] - ey)
    if not ([s_.kind for s_ in segs] == ['nav', 'align', 'dock'] and abs(d - float(cfg3['bay_stage'])) < 0.002 and segs[1].p['either']):
        expect(f'{slot} 칸 앞 {cfg3["bay_stage"]} → 정렬 → 도킹', False, (d, [s_.kind for s_ in segs]))
expect(f'14칸 모두 칸 앞 {cfg3["bay_stage"]} → 정렬(가까운 쪽) → 도킹', True)

print('16) 재배지 (12-16 지도 비전 구간 뺌): F1M → [F1W, F2W, F2M] = 모두 Nav2 지나가기 한 번 (F1W·F2W 경유)')
N3 = json.load(open(os.path.join(HERE, 'robot_graph_mate2.json'), encoding='utf-8'))['nodes']
names = ['F1W', 'F2W', 'F2M']
c = mc.Cmd(1, mc.MOVE, names, [N3[n][0] for n in names], [N3[n][1] for n in names], [-1.57, 0, 0], '', 4)
raw, marks = mc.plan(c, cfg3, bays3, 'F1M')
expect('구간 = nav 하나, 경유 F1W · F2W', [r_['type'] for r_ in raw] == ['nav']
       and [v['name'] for v in raw[0].get('via', [])] == ['F1W', 'F2W'], [(r_['type'], [v['name'] for v in r_.get('via', [])]) for r_ in raw])
expect('보고 표시 (경유 PASSED 는 Nav2 피드백으로)', [m_ for m_ in marks if m_] == [(mc.ARRIVED, 'F2M', '')], marks)

print('17) 정렬 either: 통로 방향 90° 인데 로봇이 -85° 로 서 있으면 -90° 로 (180° 돌지 않음)')
io = FakeIO(); io.yaw = math.radians(-85)
seg = core.build_segments([dict(type='align', name='t', yaw=90, tol=3, either=True)])[0]
seg.start(io, 0.0)
expect('목표 -90°', abs(math.degrees(seg.target) + 90) < 1e-6, math.degrees(seg.target))

print('18) 충전 칸 DOCK_IN [N1, CA1, C1] → CA1 에 밖(-90°) 보고 → 정렬 → 줄 따라 앞으로 · 후진, base = C1 + 4.0cm (12-14 실측)')
G3 = cfg3['graph_nodes']


def CG(no, typ, names, slot):
    xy = [G3[n] if n in G3 else (cfg3['graph_slots'][n]['x'], cfg3['graph_slots'][n]['y']) for n in names]
    yaws = [math.atan2(xy[i + 1][1] - xy[i][1], xy[i + 1][0] - xy[i][0]) if i + 1 < len(xy) else math.pi / 2 for i in range(len(xy))]
    return mc.Cmd(no, typ, names, [a for a, _ in xy], [b for _, b in xy], yaws, slot, 4)


def new3(x, y, yawd):
    io = FakeIO()
    io.x, io.y, io.yaw = x, y, math.radians(yawd)
    return mc.MoveRunner(cfg3, bays3, robot_id=4), io


r, io = new3(2.04, 1.48, 90)
ev = run(r, io, [(0, CG(1, mc.DOCK_IN, ['N1', 'CA1', 'C1'], 'C1'))])
expect('보고', short(ev) == [('ACCEPTED', 1, ''), ('PASSED', 1, 'N1'), ('PASSED', 1, 'CA1'), ('DONE', 1, 'C1')], short(ev))
expect('C1 안 base (2.12, 2.411) -90°', abs(io.x - 2.12) < 0.005 and abs(io.y - 2.411) < 0.015 and abs(math.degrees(io.yaw) + 90) < 3,
       (round(io.x, 3), round(io.y, 3), round(math.degrees(io.yaw), 1)))

print('19) 충전 칸 DOCK_OUT [CA1] (C1 에 밖 보고) → 앞으로 8.1cm, Nav2 없음')
r, io = new3(2.12, 2.411, -90)
ev = run(r, io, [(0, CG(1, mc.DOCK_OUT, ['CA1'], 'C1'))])
expect('보고', short(ev) == [('ACCEPTED', 1, ''), ('DONE', 1, 'CA1')], short(ev))
expect('CA1 (y 2.33) 에, Nav2 목표 0', abs(io.y - 2.33) < 0.015 and io.n_goals == 0, (round(io.y, 3), io.n_goals))

print('20) 충전 칸 DOCK_OUT 인데 충전기를 보고 있음(+90°) → 뒤로 나옴 (예전엔 벽으로 15cm 직진)')
r, io = new3(2.12, 2.516, 90)
ev = run(r, io, [(0, CG(1, mc.DOCK_OUT, ['C1', 'CA1'], 'C1'))])
expect('보고 DONE CA1', short(ev)[-1] == ('DONE', 1, 'CA1'), short(ev))
expect('뒤로 와서 y 2.33', abs(io.y - 2.33) < 0.015, round(io.y, 3))

print('21) C3: CA3 에 Nav2 가 15° 틀어져 섬 → 벽 옆이라 돌지 않고 FAIL / 옆으로 12cm 벗어나면 후진 안 함')
io = FakeIO()
io.x, io.y, io.yaw = 2.29, 1.27, math.radians(105)
seg = core.build_segments([dict(type='align', yaw=90, tol=3, max_turn=10)])[0]
seg.start(io, 0.0)
expect('정렬 FAIL', seg.tick(io, 0.1) == core.FAIL, seg.note)
io.x, io.yaw = 2.20, math.radians(90)
seg = core.build_segments([dict(type='drive', to=[2.32, 1.114], max_dist=0.3, max_lat=0.05, yaw=90, max_yaw=8)])[0]
seg.start(io, 0.0)
expect('후진 FAIL', seg.tick(io, 0.1) == core.FAIL, seg.note)
r, io = new3(2.04, 1.27, 0)
ev = run(r, io, [(0, CG(1, mc.DOCK_IN, ['CA3', 'C3'], 'C3'))])
expect('C3 정상: base y 1.089, x 는 CA 줄 2.29 (칸 노드 2.32 아님, 지도상 통로 가운데)', short(ev)[-1] == ('DONE', 1, 'C3') and abs(io.y - 1.089) < 0.01 and abs(io.x - 2.29) < 0.005,
       (short(ev), round(io.x, 3), round(io.y, 3)))

print('22) 선반 칸 DOCK_OUT 1-1: 나오기(1-1@out) → W1 nav / bay_undock false 면 예전처럼 접근 노드 쪽으로 15cm (뒤로)')
r, io = new3(0.40, 0.965, 180)
ev = run(r, io, [(0, CG(1, mc.DOCK_OUT, ['W1'], '1-1'))])
expect('보고 DONE W1', short(ev) == [('ACCEPTED', 1, ''), ('DONE', 1, 'W1')], ev)
expect('도킹 노드에 1-1@out:90 (기록 없음 → 통로 W 입구 T1 쪽 = 북)', '1-1@out:90' in io.dock_bays_seen, io.dock_bays_seen[:1])
cfg4 = dict(cfg3, bay_undock=False)
io = FakeIO(); io.x, io.y, io.yaw = 0.40, 0.965, math.radians(180)
r = mc.MoveRunner(cfg4, bays3, robot_id=4)
ev = run(r, io, [(0, CG(1, mc.DOCK_OUT, ['W1'], '1-1'))])
lg = [l for l in io.logs if '나오기' in l and 'DONE' in l]
expect('예전: 뒤로 15cm', short(ev)[-1] == ('DONE', 1, 'W1') and bool(lg) and '-1' in lg[0], (ev, lg))
print('23) nav yaw_keep · skip_within')
io = FakeIO(); io.x, io.y, io.yaw = 0.59, 0.80, math.radians(-90)
seg = core.build_segments([dict(type='nav', x=0.59, y=0.79, yaw_keep=True, skip_within=0.10)])[0]
seg.start(io, 0.0)
expect('10cm 안 → Nav2 없이 DONE', seg.tick(io, 0.1) == core.DONE and io.n_goals == 0, seg.note)
seg = core.build_segments([dict(type='nav', x=0.59, y=1.13, yaw_keep=True, skip_within=0.10)])[0]
seg.start(io, 0.0)
expect('멀면 지금 방향(-90°)으로 Nav2', abs(seg.goal[2] - math.radians(-90)) < 1e-6, seg.goal)

print('24) 경유/목표 (nav_through): MOVE [A, B, C] → 지나가기 한 번 (A·B 에서 안 섬), PASSED 는 지날 때, C 에 ARRIVED')
r, io = new()
ev = run(r, io, [(0, C(1, mc.MOVE, [('A', 0.3, 0), ('B', 0.6, 0), ('C', 0.9, 0)]))])
expect('보고', short(ev) == [('ACCEPTED', 1, ''), ('PASSED', 1, 'A'), ('PASSED', 1, 'B'), ('ARRIVED', 1, 'C')], short(ev))
expect('Nav2 목표 1번 (NavigateThroughPoses)', io.n_goals == 1 and io.n_through == 1, (io.n_goals, io.n_through))
ta, tb, tc = ev[1][0], ev[2][0], ev[3][0]
expect('PASSED 시각 = 지나는 때 (A 2.0s · B 4.0s 근처, C 는 끝)', abs(ta - 2.0) < 0.3 and abs(tb - 4.0) < 0.3 and tc > tb + 1.5, (ta, tb, tc))
expect('C 에 섬', abs(io.x - 0.9) < 1e-6)
raw, marks = mc.plan(C(1, mc.MOVE, [('A', 0.3, 0), ('B', 0.6, 0)]), dict(cfg, nav_through=False), bays, None)
expect('nav_through false = 예전 (노드마다 NavigateToPose)', [r_.get('through') for r_ in raw] == [None, None] and len(raw) == 2)
r, io = new()
ev = run(r, io, [(0, C(1, mc.MOVE, [('A', 1.0, 0), ('B', 2.0, 0)])), (3.0, C(2, mc.MOVE, [('B', 2.0, 0), ('C', 3.0, 0)]))])
expect('MOVE → MOVE 선점 (같은 지나가기 액션) 취소 0번', io.cancels == 0 and io.n_through == 2, (io.cancels, io.n_through))
r, io = new3(2.04, 1.48, 90)
raw, marks = mc.plan(CG(1, mc.DOCK_IN, ['N1', 'CA1', 'C1'], 'C1'), cfg3, bays3, None)
expect('충전 DOCK_IN: N1 은 CA1 nav 의 경유 지점 → CA1 에 섬 → 정렬 → 줄 따라 앞으로 → 줄 따라 후진', [r_['type'] for r_ in raw] == ['nav', 'align', 'line', 'line']
       and [v['name'] for v in raw[0]['via']] == ['N1'], [r_['type'] for r_ in raw])
for bad in (dict(type='nav', x=0, y=0, yaw=0, via=[dict(name='a', x=0, y=0, yaw=0)]),
            dict(type='nav', x=0, y=0, axis=0, through=True)):
    try:
        core.build_segments([bad]); ok = False
    except ValueError:
        ok = True
    expect(f'잘못된 through/via 거절 {sorted(bad)}', ok)

print('25) 충전 칸 좌우 바로잡기 (line): CA 에서 옆으로 3cm · 5° 틀어져 있어도 칸 줄(CA 줄) 위로, 깊이 = 칸 노드 + 4.0cm')
for slot, ca in (('C1', 'CA1'), ('C2', 'CA2'), ('C3', 'CA3'), ('C4', 'CA4')):
    ch = cfg3['chargers'][slot]
    ux, uy = math.cos(ch['out']), math.sin(ch['out'])
    for lat in (-0.03, 0.03):
        io = FakeIO()
        io.x, io.y, io.yaw = ch['ax'] - uy * lat, ch['ay'] + ux * lat, ch['out'] + math.radians(5)
        raw, _ = mc.plan(CG(1, mc.DOCK_IN, [ca, slot], slot), cfg3, bays3, None)
        res = []
        for sg in core.build_segments([r_ for r_ in raw if r_['type'] == 'line']):
            sg.start(io, io.t)
            while (rr := sg.tick(io, io.t)) == core.RUNNING and io.t < 200:
                io.step()
            res.append(rr)
        e = -(io.x - ch['ax']) * uy + (io.y - ch['ay']) * ux
        depth = (io.x - ch['tx']) * ux + (io.y - ch['ty']) * uy
        good = res[-1] == core.DONE and abs(e) < 0.004 and abs(depth) < 0.008 and abs(math.degrees(core.wrap(io.yaw - ch['out']))) < 1.5
        expect(f'{slot} 옆 {lat * 100:+.0f}cm → 좌우 {e * 100:+.1f}cm 깊이 {depth * 100:+.1f}cm 방향 {math.degrees(core.wrap(io.yaw - ch["out"])):+.1f}°', good, res)

print('26) 칸에서 나와 볼 방향 (12-14 mate1 1-1: 남쪽을 보고 서서 북쪽 G1 으로 못 감) — 들어올 때 지나온 노드 쪽')
r, io = new3(0.59, 1.13, -90)
r.last_node = 'T1'
ev = run(r, io, [(0, CG(1, mc.DOCK_IN, ['W1', '1-1'], '1-1'))])
expect('T1 → W1 → 1-1 도킹: 들어온 쪽 T1 기억', r.came_from.get('1-1') == 'T1', r.came_from)
io.dock_bays_seen.clear()
ev = run(r, io, [(0, CG(2, mc.DOCK_OUT, ['W1'], '1-1'))])
expect('DOCK_OUT → 1-1@out:90 (북, T1 쪽)', io.dock_bays_seen and io.dock_bays_seen[0] == '1-1@out:90', io.dock_bays_seen[:1])
r, io = new3(0.59, 0.64, 90)
r.last_node = 'W3'
ev = run(r, io, [(0, CG(1, mc.DOCK_IN, ['W2', 'W1', '1-1'], '1-1'))])
expect('W3 → W2 → W1 (남쪽에서 옴): W2 기억', r.came_from.get('1-1') == 'W2', r.came_from)
io.dock_bays_seen.clear()
ev = run(r, io, [(0, CG(2, mc.DOCK_OUT, ['W1'], '1-1'))])
expect('DOCK_OUT → 1-1@out:-90 (남, W2 쪽)', io.dock_bays_seen and io.dock_bays_seen[0] == '1-1@out:-90', io.dock_bays_seen[:1])
for ap, want in (('W2', 90), ('W3', 90), ('E1', 90), ('E3', 90)):
    expect(f'기록 없음 {ap} → 통로 입구 쪽 {want}°', mc.undock_heading(cfg3, ap) == want, mc.undock_heading(cfg3, ap))
raw, _ = mc.plan(CG(1, mc.DOCK_OUT, ['W1'], '1-1'), dict(cfg3, undock_face='none'), bays3, None, 'T1')
expect("undock_face none = 예전 ('1-1@out')", raw[0]['bay'] == '1-1@out', raw[0])

print('27) 충전 칸 앞 정렬: 지도로 돌 자리 확인 (12-14 mate2 C2: CA2 에 -103.7° 로 섬 → 10° 한도로 FAIL, FM 재전송 30번 넘게)')
def ch_run(slot, x, y, yawd, c=None):
    c = c or cfg3
    io = FakeIO(); io.x, io.y, io.yaw = x, y, math.radians(yawd)
    raw, _ = mc.plan(CG(1, mc.DOCK_IN, [c['chargers'][slot]['approach'], slot], slot), c, bays3, None)
    out = []
    for sg in core.build_segments([r_ for r_ in raw if r_['type'] != 'nav']):
        sg.start(io, io.t)
        while (rr := sg.tick(io, io.t)) == core.RUNNING and io.t < 300:
            io.step()
        out.append((rr, sg.note))
        if rr != core.DONE:
            break
    return io, out
expect('지도 장애물 읽음 (mate2_clean)', len(cfg3['map_pts']) > 1000, len(cfg3['map_pts']))
io, out = ch_run('C2', 2.276, 2.293, -103.7)
expect('mate2 실제 자리: 제자리로 돌 여유 있음 → 칸 안 (2.295, 2.412)', out[-1][0] == core.DONE and '제자리 +14°' in out[0][1]
       and abs(io.x - 2.29) < 0.006 and abs(io.y - 2.412) < 0.01, (out, round(io.x, 3), round(io.y, 3)))
ch4 = cfg3['chargers']['C4']
io, out = ch_run('C4', ch4['ax'] + 0.03, ch4['ay'], math.degrees(ch4['out']) - 5)
expect('C4 옆 +3cm · -5°: 제자리 여유 1cm 안 됨 → 앞으로 빼서 돎 → 칸 안', out[-1][0] == core.DONE and '앞으로' in out[0][1]
       and abs(io.y - ch4['ty']) < 0.01, out[0])
io, out = ch_run('C2', 2.32, 2.33, -110)
expect('지도상 벽에 겹친 자리 → 움직이지 않고 FAIL', out[0][0] == core.FAIL and '겹침' in out[0][1]
       and abs(io.x - 2.32) < 1e-6, out[0])
cfg5 = dict(cfg3, map_pts=[])
io, out = ch_run('C2', 2.276, 2.293, -103.7, cfg5)
expect('지도 없으면 예전 ±10° 한도', out[0][0] == core.FAIL and '허용 10°' in out[0][1], out[0])

print('28) 충전 칸 라이다 V 도킹 (charger_mode lidar, 기본): CA → 정렬 → 줄 따라 V 에서 48cm 까지 앞으로 → cdock 노드에 도킹 요청')
expect('기본 설정이 lidar', cfg3l['charger_mode'] == 'lidar', cfg3l['charger_mode'])
for slot in ('C1', 'C2', 'C3', 'C4'):
    ch = cfg3l['chargers'][slot]
    raw, marks = mc.plan(CG(1, mc.DOCK_IN, [ch['approach'], slot], slot), cfg3l, bays3, None)
    kinds = [r_['type'] for r_ in raw]
    run_v = [r_ for r_ in raw if r_['type'] == 'line'][0]['to_s']
    s_t = (ch['tx'] - ch['ax']) * math.cos(ch['out']) + (ch['ty'] - ch['ay']) * math.sin(ch['out'])
    expect(f'{slot}: nav → align → line(앞으로 {run_v * 100:+.1f}cm) → dock(cdock)', kinds == ['nav', 'align', 'line', 'dock']
           and raw[-1]['topic'] == 'cdock' and abs(run_v - (s_t + 0.278)) < 1e-3 and marks[-1] == (mc.DONE, slot, ''), (kinds, raw[-1]))
io = FakeIO(); ch = cfg3l['chargers']['C2']
io.x, io.y, io.yaw = 2.276, 2.293, math.radians(-103.7)
r = mc.MoveRunner(cfg3l, bays3, robot_id=4)
ev = run(r, io, [(0, CG(1, mc.DOCK_IN, ['CA2', 'C2'], 'C2'))])
expect('mate2 C2 실제 자리 → 정렬 → V 앞(라이다–꼭짓점 48cm) → cdock 도킹 DONE', short(ev)[-1] == ('DONE', 1, 'C2')
       and io.dock_topics == {'cdock'} and abs(io.x - 2.29) < 0.005 and abs(io.y - (ch['ty'] - 0.278)) < 0.01, (short(ev), io.dock_topics, round(io.x, 3), round(io.y, 3)))


print('29) 칸 앞 Nav2: 목표가 15cm 안이면 지금 방향 쪽으로 (12-15 mate2 1-3: 5cm 지나쳐 선 뒤 재전송 → 반대로 돌아 나가 58초)')
st = core.bay_stage(bays3, '1-3', float(cfg3['bay_stage']))
for yawd, want in ((-90, -90), (90, 90)):
    r, io = new3(st[0] - 0.003, st[1] - 0.05, yawd)
    ev = run(r, io, [(0, CG(1, mc.DOCK_IN, ['W3', '1-3'], '1-3'))])
    sent = [l for l in io.logs if '1-3 앞' in l and '목표 전송' in l]
    expect(f'칸 앞 5cm 남쪽 · {yawd:+d}° → Nav2 목표 yaw {want:+d}° (돌아 나가지 않음)', sent and f'yaw={want}°' in sent[0] and short(ev)[-1] == ('DONE', 1, '1-3'), sent[:1])
r, io = new3(st[0], st[1] - 0.40, -90)            # 멀리서는 예전처럼 '목표 쪽'
ev = run(r, io, [(0, CG(1, mc.DOCK_IN, ['W3', '1-3'], '1-3'))])
sent = [l for l in io.logs if '1-3 앞' in l and '목표 전송' in l]
expect('40cm 남쪽 · -90° → 예전처럼 목표 쪽 +90°', sent and 'yaw=90°' in sent[0], sent[:1])

print('30) Nav2 가 목표 5cm · 20° 안에 0.5초 있으면 취소하고 끝 (40초 꼼지락 방지)')
io = FakeIO(); io.x, io.y, io.yaw = 0.0, 0.0, math.radians(75)
sg = core.build_segments([dict(type='nav', x=0.30, y=0.0, yaw=90, done_xy=0.05, done_yaw=20)])[0]
sg.start(io, 0.0); io.t = 0.0
while (rr := sg.tick(io, io.t)) == core.RUNNING and io.t < 30:
    io.step()
    if io.nav_active() and math.hypot(io.x - 0.30, io.y) < 0.002:
        io.goal_t = 1e9                              # 가짜 Nav2: 자리는 왔는데 각도를 못 맞춰 안 끝남
expect('DONE (취소 1번, 각도 15° 남음)', rr == core.DONE and io.cancels == 1 and '가까이 와서 끝' in sg.note, (rr, io.cancels, sg.note))
io = FakeIO(); io.x, io.y, io.yaw = 0.0, 0.0, math.radians(60)
sg = core.build_segments([dict(type='nav', x=0.30, y=0.0, yaw=90, done_xy=0.05, done_yaw=20, timeout=8)])[0]
sg.start(io, 0.0); io.t = 0.0
while (rr := sg.tick(io, io.t)) == core.RUNNING and io.t < 30:
    io.step()
    if io.nav_active() and math.hypot(io.x - 0.30, io.y) < 0.002:
        io.goal_t = 1e9
expect('30° 틀어져 있으면 끝내지 않음 (시간 초과)', rr == core.FAIL and '시간 초과' in sg.note, (rr, sg.note))

print('31) 도킹이 "옆 칸 로봇 → 이 방향에서는 못 돎" 으로 실패 → 다음 DOCK_IN 은 반대 방향으로 칸 앞에 섬')
class BlockIO(FakeIO):
    def __init__(self):
        super().__init__(dock_result='FAIL')
        self.d_msg = ''
    def dock_status(self, topic='dock'):
        m = self.d_msg if self.d_state == 'FAIL' else ''
        return f'{self.d_state} req={self.d_req} run=- bay={self.d_bay} dist=- lat=- yaw=- | {m}', 0.0
io = BlockIO(); io.x, io.y, io.yaw = G3['W2'][0], G3['W2'][1], math.radians(-90)
io.d_msg = '[1-3] 회전할 공간 없음 (가장 넓은 쪽 여유 -4.5cm). 옆 칸 1-2 에 로봇 → 이 방향에서는 못 돎 (반대쪽에서 들어오거나 그 로봇이 빠진 뒤)'
r = mc.MoveRunner(cfg3, bays3, robot_id=4)
ev = run(r, io, [(0, CG(1, mc.DOCK_IN, ['W3', '1-3'], '1-3'))])
expect('첫 번째 FAILED, 막힌 방향 -90° 기억', short(ev)[-1][0] == 'FAILED' and r.bay_block.get('1-3', (None,))[0] == -90.0, (short(ev), r.bay_block))
io.dock_result = 'DONE'; io.d_state = 'IDLE'; n0 = len(io.logs)
ev = run(r, io, [(io.t, CG(2, mc.DOCK_IN, ['W3', '1-3'], '1-3'))], until=io.t + 120)
logs = io.logs[n0:]
sent = [l for l in logs if '1-3 앞' in l and '목표 전송' in l]
expect('두 번째: 반대 +90° 로 칸 앞 → 정렬(반대쪽) → DONE, 기억 지움', any('반대 +90°' in l for l in logs) and sent and 'yaw=90°' in sent[0]
       and short(ev)[-1] == ('DONE', 2, '1-3') and '1-3' not in r.bay_block, (sent[:1], short(ev)[-2:], r.bay_block))
raw, _ = mc.plan(CG(3, mc.DOCK_IN, ['W3', '1-3'], '1-3'), cfg3, bays3, None, None, 90.0)
al = [x for x in raw if x['type'] == 'align'][0]
expect('plan flip: nav yaw 90 (axis 없음), align yaw 90 either 없음', raw[0].get('yaw') == 90.0 and 'axis' not in raw[0] and al['yaw'] == 90.0 and not al.get('either'), (raw[0], al))

print('32) move_continue (12-17, 050 D): CA2 → N3 가는 중 다음 MOVE 가 N3 를 빼고 CA3 부터 → N3 를 앞에 붙임')
import types as _ty
cfgm, baysm = mc.load_config(os.path.join(HERE, 'move_config.yaml'))
def _cont_runner(on=True, last='CA2', old_nodes=('CA1', 'CA2', 'N3'), kind='path', phase='driving'):
    c = dict(cfgm, move_continue=on)
    r = mc.MoveRunner(c, baysm, robot_id=4)
    xy = [cfgm['graph_nodes'][n] for n in old_nodes]
    r.cmd = mc.Cmd(5, mc.MOVE, list(old_nodes), [p[0] for p in xy], [p[1] for p in xy], [0.0] * len(xy), '', 4)
    r.mission = _ty.SimpleNamespace(cur=_ty.SimpleNamespace(kind=kind, phase=phase))
    r.last_node = last
    return r
def _cmd(no, names):
    xy = [cfgm['graph_nodes'][n] for n in names]
    return mc.Cmd(no, mc.MOVE, names, [p[0] for p in xy], [p[1] for p in xy], [0.0] * len(xy), '', 4)
adj = cfgm['graph_adj']
expect('그래프 전제: CA2-N3, N3-CA3 이웃 · CA2-CA3 아님', 'N3' in adj['CA2'] and 'CA3' in adj['N3'] and 'CA3' not in adj['CA2'], (adj.get('CA2'), adj.get('N3')))
c = _cont_runner()._continue_move(_cmd(6, ['CA3', 'R5']))
expect('켜면 [N3, CA3, R5] (N3 좌표 = 앞 MOVE 끝)', c.nodes == ['N3', 'CA3', 'R5'] and c.x[0] == cfgm['graph_nodes']['N3'][0] and c.cmd_no == 6, c.nodes)
for why, r, cm in [('끄면 그대로', _cont_runner(on=False), _cmd(6, ['CA3', 'R5'])),
                   ('번호가 이어지지 않으면 그대로', _cont_runner(), _cmd(8, ['CA3', 'R5'])),
                   ('nav 구간이면 그대로', _cont_runner(kind='nav'), _cmd(6, ['CA3', 'R5'])),
                   ('새 MOVE 에 N3 가 있으면 그대로', _cont_runner(), _cmd(6, ['N3', 'CA3'])),
                   ('아직 CA2 를 안 지났으면 그대로', _cont_runner(last='CA1'), _cmd(6, ['CA3', 'R5']))]:
    out = r._continue_move(cm) if r.cfg.get('move_continue') else cm
    expect(why, out is cm, out.nodes)
fs = [mc.fill_skipped(_cmd(6, ['CA3']), dict(cfgm, move_continue=True), 'CA2').nodes for _ in range(3)]
expect('켜면 fill_skipped 사이 노드 순서가 늘 같음', fs[0] == fs[1] == fs[2], fs)

print('\n결과: ' + ('모두 통과' if fails == 0 else f'{fails}개 실패'))
sys.exit(1 if fails else 0)
