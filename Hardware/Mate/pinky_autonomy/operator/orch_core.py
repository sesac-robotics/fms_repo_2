#!/usr/bin/env python3
"""
오케스트레이터 핵심 로직 — ROS 없음 (가짜 로봇으로 시험 가능)

경로 = 구간(segment) 목록. 한 번에 한 구간만 실행하고, 끝나면 다음 구간으로.
  nav    : Nav2 NavigateToPose 로 (x, y, yaw) 까지
  align  : 제자리 회전으로 yaw 맞추기 (Nav2 yaw 허용 오차가 커서 좁은 길 입구 앞 정렬용)
  vision : 비전 주행 노드(path_follow_onboard.py)에 하트비트를 보내 주행 → 출구 도착 시 끄기
  drive  : 방향 유지하며 짧게 직진/후진 (비전 주행 뒤 통로 빠져나오기용)
  dock   : 도킹 노드(dock.py --remote)에 하트비트를 보내 도킹 → DONE/FAIL 기다림
  wait   : N초 대기
  (나중에 dock 등은 Segment 를 하나 더 만들고 SEGMENT_TYPES 에 넣으면 됨)

규칙: Nav2 목표가 살아 있는 동안 비전을 켜지 않고, 비전 정지를 확인한 뒤에 Nav2 목표를 보냄
     (구간을 하나씩만 실행하므로 자동으로 지켜짐. twist_mux 없이도 /cmd_vel 을 둘이 동시에 쓰지 않음)

io 객체(ROS 노드 또는 시험용 가짜)가 가져야 할 메서드:
  pose() -> (x, y, yaw_rad) | None          map 기준 로봇 위치 (TF)
  nav_ready() -> bool                        Nav2 액션 서버 준비됨
  nav_send(x, y, yaw_rad)                    목표 전송
  nav_result() -> None | 'SUCCEEDED' | 'ABORTED' | 'CANCELED' | 'REJECTED' | ...   (None = 진행 중)
  nav_cancel()
  clear_costmaps()
  vision_enable(on: bool)                    /path_follow/enable 발행 (True = 하트비트 한 번)
  vision_status() -> (text | None, age_s)    마지막 /path_follow/status 문자열과 받은 뒤 지난 시간
  cmd(lin, ang)                              /cmd_vel 직접 발행 (align, 정지용)
  dock_enable(on: bool)                      /dock/enable 발행 (True = 하트비트 한 번)
  dock_status() -> (text | None, age_s)      마지막 /dock/status 문자열과 받은 뒤 지난 시간
  log(text)
"""
import math

import yaml

RUNNING, DONE, FAIL = 'RUNNING', 'DONE', 'FAIL'
REQ = object()   # 필수 항목 표시

# 비전 노드 상태 중 '멈춰 있음' 으로 보는 것 (오래 지속되면 실패)
VISION_STUCK_STATES = ('BLOCKED', 'OBSTACLE', 'TOO_NARROW', 'STALE')


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def parse_status(text):
    """/path_follow/status 문자열 → (mode, state).
    예: 'DRIVING GO err=+0.01 ...' → ('DRIVING', 'GO'),  'STALE (영상 없음)' → ('STALE', 'STALE')"""
    if not text:
        return None, None
    parts = text.split()
    if parts[0] == 'STALE':
        return 'STALE', 'STALE'
    return parts[0], (parts[1] if len(parts) > 1 else None)


class Segment:
    kind = ''
    DEFAULTS = {}

    def __init__(self, spec, idx):
        self.idx = idx
        self.p = spec
        self.name = spec.get('name') or f'{self.kind}{idx + 1}'
        self.t0 = None
        self.phase = ''
        self.note = ''

    def label(self):
        return f'[{self.idx + 1} {self.kind} {self.name}]'

    def start(self, io, now):
        self.t0 = now

    def tick(self, io, now):
        raise NotImplementedError

    def abort(self, io):
        pass


class NavSeg(Segment):
    kind = 'nav'
    DEFAULTS = dict(x=REQ, y=REQ, yaw=REQ, timeout=120.0, clear_costmaps=True, server_wait=5.0)

    def start(self, io, now):
        super().start(io, now)
        self.goal = (float(self.p['x']), float(self.p['y']), math.radians(float(self.p['yaw'])))
        if self.p['clear_costmaps']:
            io.clear_costmaps()            # 앞 구간(비전 등)에서 찍힌 벽·장애물 지우기
            self.phase, self.t_phase = 'clear', now
        else:
            self.phase, self.t_phase = 'connect', now

    def tick(self, io, now):
        p = self.p
        if self.phase == 'clear':
            if now - self.t_phase >= 0.3:  # 비우기 요청이 처리될 시간
                self.phase, self.t_phase = 'connect', now
            return RUNNING
        if self.phase == 'connect':
            if io.nav_ready():
                io.nav_send(*self.goal)
                self.phase, self.t_phase = 'driving', now
                io.log(f'{self.label()} 목표 전송 x={self.goal[0]:.2f} y={self.goal[1]:.2f} yaw={p["yaw"]:.0f}°')
            elif now - self.t_phase > p['server_wait']:
                self.note = 'Nav2 액션 서버(navigate_to_pose) 없음'
                return FAIL
            return RUNNING
        # driving
        r = io.nav_result()
        if r is None:
            if now - self.t0 > p['timeout']:
                io.nav_cancel()
                self.note = f'시간 초과 {p["timeout"]:.0f}s → 취소'
                return FAIL
            return RUNNING
        if r != 'SUCCEEDED':
            self.note = f'Nav2 결과 {r}'
            return FAIL
        pose = io.pose()
        if pose:
            dx, dy = pose[0] - self.goal[0], pose[1] - self.goal[1]
            self.note = (f'도착 오차 {math.hypot(dx, dy) * 100:.1f}cm, '
                         f'yaw {math.degrees(wrap(pose[2] - self.goal[2])):+.1f}°')
        return DONE

    def abort(self, io):
        if self.phase == 'driving':
            io.nav_cancel()


class AlignSeg(Segment):
    """제자리 회전으로 map 기준 yaw 맞추기. 단위: yaw·tol 은 도, k 는 rad/s per rad."""
    kind = 'align'
    DEFAULTS = dict(yaw=REQ, tol=3.0, settle=0.3, k=1.5, max_w=0.5, min_w=0.15, timeout=15.0)

    def start(self, io, now):
        super().start(io, now)
        self.target = math.radians(float(self.p['yaw']))
        self.settle_t = None
        self.no_pose_t = None
        self.phase = 'turn'

    def tick(self, io, now):
        p = self.p
        if now - self.t0 > p['timeout']:
            io.cmd(0.0, 0.0)
            self.note = f'시간 초과 {p["timeout"]:.0f}s'
            return FAIL
        pose = io.pose()
        if pose is None:
            io.cmd(0.0, 0.0)
            self.no_pose_t = self.no_pose_t or now
            if now - self.no_pose_t > 1.0:
                self.note = 'TF(map→base) 없음'
                return FAIL
            return RUNNING
        self.no_pose_t = None
        err = wrap(self.target - pose[2])
        if abs(err) <= math.radians(p['tol']):
            io.cmd(0.0, 0.0)
            self.settle_t = self.settle_t or now
            if now - self.settle_t >= p['settle']:
                self.note = f'yaw 오차 {math.degrees(err):+.1f}°'
                return DONE
            return RUNNING
        self.settle_t = None
        w = max(-p['max_w'], min(p['max_w'], p['k'] * err))
        if abs(w) < p['min_w']:
            w = math.copysign(p['min_w'], err)
        io.cmd(0.0, w)
        return RUNNING

    def abort(self, io):
        io.cmd(0.0, 0.0)


class VisionSeg(Segment):
    """비전 주행. 끝나는 조건:
      - exit 지점 반경 exit_radius 안 도착 → DONE
      - NO_PATH 가 no_path_hold 초 지속 (통로 끝 카펫) → exit 이 없거나 exit 에서 no_path_near 이내면 DONE
    실패: BLOCKED/OBSTACLE/TOO_NARROW/STALE 가 stuck_hold 초 지속, 비전 노드 응답 없음, 시간 초과"""
    kind = 'vision'
    DEFAULTS = dict(exit=None, exit_radius=0.10, end_on_no_path=True, no_path_hold=1.0, no_path_near=0.40,
                    start_grace=2.0, stuck_hold=5.0, status_timeout=1.5, timeout=60.0, stop_wait=1.5)

    def start(self, io, now):
        super().start(io, now)
        ex = self.p['exit']
        self.exit = None if ex is None else (float(ex[0]), float(ex[1]))
        self.state, self.state_t = None, now
        self.not_driving_t = None
        self.result = None
        self.phase = 'drive'
        io.vision_enable(True)
        io.log(f'{self.label()} 비전 주행 시작' + (f' → exit ({self.exit[0]:.2f}, {self.exit[1]:.2f})'
                                                   if self.exit else ' (exit 없음: NO_PATH 로 종료)'))

    def _finish(self, io, now, result, note):
        io.vision_enable(False)        # False 를 받으면 비전 노드는 바로 정지 명령을 보냄
        io.cmd(0.0, 0.0)
        self.result, self.note = result, note
        self.phase, self.stop_t = 'stopping', now
        return RUNNING

    def tick(self, io, now):
        if self.phase == 'stopping':
            return self._tick_stopping(io, now)
        p = self.p
        io.vision_enable(True)         # 하트비트
        elapsed = now - self.t0
        text, age = io.vision_status()
        if text is None or age > p['status_timeout']:
            if elapsed > p['status_timeout']:
                return self._finish(io, now, FAIL, '비전 노드 상태(/path_follow/status) 없음 — 실행 중인지 확인')
            return RUNNING
        mode, state = parse_status(text)
        if state != self.state:
            self.state, self.state_t = state, now
        hold = now - self.state_t

        pose = io.pose()
        d = None
        if self.exit and pose:
            d = math.hypot(pose[0] - self.exit[0], pose[1] - self.exit[1])
            if d <= p['exit_radius']:
                return self._finish(io, now, DONE, f'exit 도착 ({d * 100:.0f}cm)')

        if mode == 'TIMEOUT':
            return self._finish(io, now, FAIL, '비전 노드 --max-time 으로 정지 (오케스트레이터에선 --max-time 쓰지 말 것)')
        if mode not in ('DRIVING', 'STALE') and elapsed > p['start_grace']:
            self.not_driving_t = self.not_driving_t or now
            if now - self.not_driving_t > 1.0:
                return self._finish(io, now, FAIL, f'비전 노드가 주행 상태가 아님 ({mode}) — 하트비트 수신 확인')
        else:
            self.not_driving_t = None

        if state == 'NO_PATH' and p['end_on_no_path'] and elapsed > p['start_grace'] and hold >= p['no_path_hold']:
            if self.exit is None:
                return self._finish(io, now, DONE, '통로 끝 (NO_PATH)')
            if d is not None and d <= p['no_path_near']:
                return self._finish(io, now, DONE, f'통로 끝 (NO_PATH, exit 까지 {d * 100:.0f}cm)')
        if state == 'NO_PATH' and hold >= p['stuck_hold']:
            return self._finish(io, now, FAIL, f'NO_PATH {hold:.0f}s (exit 까지 '
                                + (f'{d * 100:.0f}cm)' if d is not None else '모름)'))
        if state in VISION_STUCK_STATES and hold >= p['stuck_hold']:
            return self._finish(io, now, FAIL, f'{state} {hold:.0f}s 지속')
        if elapsed > p['timeout']:
            return self._finish(io, now, FAIL, f'시간 초과 {p["timeout"]:.0f}s')
        return RUNNING

    def _tick_stopping(self, io, now):
        io.vision_enable(False)
        text, age = io.vision_status()
        if text is None:               # 비전 노드가 처음부터 없었음 → 확인할 것 없음
            return self.result
        mode, _ = parse_status(text)
        fresh = age < now - self.stop_t    # 끄기 요청 뒤에 받은 상태인지
        if fresh and mode != 'DRIVING':
            return self.result
        if now - self.stop_t > self.p['stop_wait']:
            io.cmd(0.0, 0.0)
            self.note += ' / 비전 정지 확인 못 함'
            return self.result
        return RUNNING

    def abort(self, io):
        io.vision_enable(False)
        io.cmd(0.0, 0.0)


class DriveSeg(Segment):
    """제자리 방향 유지하며 직진/후진 dist(m, + 앞 / − 뒤). TF 위치로 간 거리를 잼.
    용도: 비전 주행이 좁은 길 끝에서 멈춘 뒤, 통로를 완전히 빠져나와 Nav2 가 돌 수 있는 곳까지.
    장애물 검사 없음 → 짧은 거리(최대 0.5m)만."""
    kind = 'drive'
    DEFAULTS = dict(dist=REQ, speed=0.05, tol=0.01, k_head=1.5, timeout=10.0)

    def start(self, io, now):
        super().start(io, now)
        self.p0 = None
        self.no_pose_t = None
        self.phase = 'drive'

    def tick(self, io, now):
        p = self.p
        dist = float(p['dist'])
        pose = io.pose()
        if pose is None:
            io.cmd(0.0, 0.0)
            self.no_pose_t = self.no_pose_t or now
            if now - self.no_pose_t > 1.0:
                self.note = 'TF(map→base) 없음'
                return FAIL
            return RUNNING
        self.no_pose_t = None
        if self.p0 is None:
            self.p0 = pose
        x0, y0, yaw0 = self.p0
        went = (pose[0] - x0) * math.cos(yaw0) + (pose[1] - y0) * math.sin(yaw0)   # 처음 방향으로 간 거리
        if abs(went) >= abs(dist) - p['tol'] or (went * dist < 0 and abs(went) > 0.05):
            io.cmd(0.0, 0.0)
            self.note = f'{went * 100:+.1f}cm'
            return DONE
        if now - self.t0 > p['timeout']:
            io.cmd(0.0, 0.0)
            self.note = f'시간 초과 ({went * 100:+.1f}cm 감)'
            return FAIL
        ang = max(-0.3, min(0.3, p['k_head'] * wrap(yaw0 - pose[2])))
        io.cmd(math.copysign(p['speed'], dist), ang)
        return RUNNING

    def abort(self, io):
        io.cmd(0.0, 0.0)


def parse_dock_status(text):
    """'/dock/status' → (state, req, msg). 예: 'APPROACH req=3 run=12 dist=40.1 lat=+0.3 yaw=-1.0 | ' """
    if not text:
        return None, None, ''
    head, _, msg = text.partition('|')
    parts = head.split()
    req = None
    for p in parts[1:]:
        if p.startswith('req='):
            try:
                req = int(p[4:])
            except ValueError:
                pass
    return (parts[0] if parts else None), req, msg.strip()


class DockSeg(Segment):
    """도킹. dock.py --remote 가 떠 있어야 함.
    시작할 때 /dock/status 의 req 번호를 기억 → 하트비트(True) → req 가 올라가면 그 요청의 DONE/FAIL 을 기다림"""
    kind = 'dock'
    DEFAULTS = dict(target=None, timeout=90.0, status_timeout=1.5, start_wait=2.0)
    RUNNING_STATES = ('WAIT', 'APPROACH', 'ROTATE', 'FINAL', 'BACKOFF')   # WAIT = 요청 후 대상 찾는 중(최대 1초)

    def start(self, io, now):
        super().start(io, now)
        self.req0 = None
        self.req_seen_t = None
        self.phase = 'wait_node'
        self.last = ''
        io.dock_enable(False)      # 이전 하트비트 상태 초기화 (도킹 노드는 False 를 받아야 다음 True 를 새 요청으로 받음)

    def _end(self, io, result, note):
        for _ in range(3):
            io.dock_enable(False)
        self.note = note
        return result

    def tick(self, io, now):
        p = self.p
        text, age = io.dock_status()
        state, req, msg = parse_dock_status(text)
        fresh = text is not None and age <= p['status_timeout']
        if self.phase == 'wait_node':                      # 요청 전 req 번호 읽기
            if fresh and req is not None:
                self.req0 = req
                self.phase, self.t_phase = 'request', now
                io.log(f'{self.label()} 도킹 요청 (현재 req={req})')
            elif now - self.t0 > p['status_timeout']:
                return self._end(io, FAIL, '도킹 노드 상태(/dock/status) 없음 — dock.py --remote 실행 중인지 확인')
            return RUNNING
        io.dock_enable(True)                              # 하트비트
        if now - self.t0 > p['timeout']:
            return self._end(io, FAIL, f'시간 초과 {p["timeout"]:.0f}s')
        if not fresh:
            if now - self.t_phase > p['status_timeout']:
                return self._end(io, FAIL, '도킹 노드 응답 끊김')
            return RUNNING
        if req is None or req <= self.req0:                # 아직 요청을 안 받음
            if now - self.t_phase > p['start_wait']:
                return self._end(io, FAIL, '도킹 노드가 요청을 받지 않음 (하트비트 수신 확인)')
            return RUNNING
        self.phase = 'docking'
        self.t_phase = now
        self.last = text
        if state == 'DONE':
            return self._end(io, DONE, msg or 'DONE')
        if state == 'FAIL':
            return self._end(io, FAIL, f'도킹 FAIL: {msg}')
        if state not in self.RUNNING_STATES:
            return self._end(io, FAIL, f'도킹 노드 상태 이상: {state}')
        return RUNNING

    def abort(self, io):
        for _ in range(3):
            io.dock_enable(False)
        io.cmd(0.0, 0.0)


class WaitSeg(Segment):
    kind = 'wait'
    DEFAULTS = dict(sec=REQ)

    def tick(self, io, now):
        return DONE if now - self.t0 >= float(self.p['sec']) else RUNNING


SEGMENT_TYPES = {c.kind: c for c in (NavSeg, AlignSeg, VisionSeg, DriveSeg, DockSeg, WaitSeg)}


def build_segments(raw_list):
    """경로 파일의 segments 목록 → Segment 객체 목록. 오타·빠진 값은 여기서 바로 에러."""
    if not raw_list:
        raise ValueError('segments 가 비어 있음')
    out = []
    for i, raw in enumerate(raw_list):
        raw = dict(raw)
        kind = raw.pop('type', None)
        if kind not in SEGMENT_TYPES:
            raise ValueError(f'{i + 1}번 구간: type={kind!r} — 가능한 값 {list(SEGMENT_TYPES)}')
        cls = SEGMENT_TYPES[kind]
        name = raw.pop('name', None)
        unknown = set(raw) - set(cls.DEFAULTS)
        if unknown:
            raise ValueError(f'{i + 1}번 구간({kind}): 모르는 항목 {sorted(unknown)} — 가능한 항목 {sorted(cls.DEFAULTS)}')
        spec = {}
        for k, v in cls.DEFAULTS.items():
            if k in raw:
                spec[k] = raw[k]
            elif v is REQ:
                raise ValueError(f'{i + 1}번 구간({kind}): {k} 가 필요함')
            else:
                spec[k] = v
        if kind == 'drive' and not 0 < abs(float(spec['dist'])) <= 0.5:
            raise ValueError(f'{i + 1}번 구간(drive): dist 는 0 이 아니고 ±0.5m 이내 (장애물 검사 없음)')
        if kind == 'vision' and spec['exit'] is not None and len(spec['exit']) != 2:
            raise ValueError(f'{i + 1}번 구간(vision): exit 은 [x, y]')
        spec['name'] = name
        out.append(cls(spec, i))
    return out


def load_route(path):
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    frames = data.get('frames') or {}
    frames = dict(map=frames.get('map', 'map'), base=frames.get('base', 'base_footprint'))
    return frames, build_segments(data.get('segments'))


def describe(seg):
    p = seg.p
    if seg.kind == 'nav':
        return f'Nav2 → ({p["x"]:.2f}, {p["y"]:.2f}) yaw {p["yaw"]:.0f}°'
    if seg.kind == 'align':
        return f'제자리 회전 → yaw {p["yaw"]:.0f}° (±{p["tol"]:.0f}°)'
    if seg.kind == 'vision':
        ex = p['exit']
        return (f'비전 주행 → exit ({ex[0]:.2f}, {ex[1]:.2f}) ±{p["exit_radius"] * 100:.0f}cm' if ex
                else '비전 주행 → NO_PATH 까지') + f', 최대 {p["timeout"]:.0f}s'
    if seg.kind == 'drive':
        return f'{"직진" if float(p["dist"]) > 0 else "후진"} {abs(float(p["dist"])) * 100:.0f}cm (방향 유지)'
    if seg.kind == 'dock':
        return f'도킹{" " + str(p["target"]) if p["target"] else ""} (dock.py --remote), 최대 {p["timeout"]:.0f}s'
    if seg.kind == 'wait':
        return f'{float(p["sec"]):.1f}s 대기'
    return seg.kind


class Mission:
    """구간을 차례로 실행. tick() 을 일정 주기(10Hz)로 부르면 됨."""

    def __init__(self, segments, start_at=0):
        self.segs = segments
        self.i = start_at
        self.cur = None
        self.results = []      # (idx, kind, name, result, 걸린 시간, note)
        self.state = RUNNING

    def tick(self, io, now):
        if self.state != RUNNING:
            return self.state
        if self.cur is None:
            if self.i >= len(self.segs):
                self.state = DONE
                return DONE
            self.cur = self.segs[self.i]
            io.log(f'{self.cur.label()} 시작: {describe(self.cur)}')
            self.cur.start(io, now)
        r = self.cur.tick(io, now)
        if r == RUNNING:
            return RUNNING
        dt = now - self.cur.t0
        self.results.append((self.cur.idx, self.cur.kind, self.cur.name, r, dt, self.cur.note))
        io.log(f'{self.cur.label()} {r} ({dt:.1f}s) {self.cur.note}')
        self.cur = None
        if r == FAIL:
            self.state = FAIL      # v1: 실패하면 미션 중단 (재시도·우회는 나중에)
            return FAIL
        self.i += 1
        return self.tick(io, now) if self.i < len(self.segs) else self._end()

    def _end(self):
        self.state = DONE
        return DONE

    def abort(self, io):
        if self.cur is not None:
            self.cur.abort(io)
            self.results.append((self.cur.idx, self.cur.kind, self.cur.name, 'ABORT', 0.0, '사용자 중단'))
            self.cur = None
        self.state = 'ABORT'

    def status_text(self):
        if self.cur is None:
            return f'{self.state} {len(self.results)}/{len(self.segs)}'
        c = self.cur
        return f'{self.state} {c.label()} phase={c.phase} {c.note}'.strip()
