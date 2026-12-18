#!/usr/bin/env python3
"""
오케스트레이터 핵심 로직 — ROS 없음 (가짜 로봇으로 시험 가능)

경로 = 구간(segment) 목록. 한 번에 한 구간만 실행하고, 끝나면 다음 구간으로.
  nav    : Nav2 NavigateToPose 로 (x, y, yaw) 까지. through: true 면 NavigateThroughPoses 로 via(경유 지점, 서지 않음) → (x, y, yaw) 에 섬 (12-11)
  path   : 그래프 노드(via → x, y)를 이어 만든 경로(모퉁이 호, path_plan.py)를 Nav2 FollowPath 로 (12-16, won5 041 실주행 방식).
           첫 방향이 많이 다르면 먼저 제자리에서 천천히 돎. 라이다 정지 · 비켜 가기는 nav 와 같음
  align  : 제자리 회전으로 yaw 맞추기 (Nav2 yaw 허용 오차가 커서 좁은 길 입구 앞 정렬용)
  vision : 비전 주행 노드(path_follow_onboard.py)에 하트비트를 보내 주행 → 출구 도착 시 끄기
  drive  : 방향 유지하며 짧게 직진/후진 (비전 주행 뒤 통로 빠져나오기용)
  line   : 정해진 줄(점 + 방향)을 따라 직진/후진하며 좌우 오차를 바로잡음 (충전 칸 후진 도킹, 12-11)
  dock   : 도킹 노드(dock.py --remote)에 하트비트를 보내 도킹 → DONE/FAIL 기다림. bay: S11 이면 그 칸에 (12-09)
  bay    : 지정 칸 도킹 묶음 (12-09) — bays.yaml 의 칸 좌표로 '칸 앞(칸을 등진 방향) nav' [+ align] + 'dock bay' 로 펼침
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
  heading_check(since) -> None | 'wait' | (fix_rad | None, info)   set_heading(yaw_rad)   (path 구간, 없으면 확인 안 함)
                                             돈 뒤 라이다로 실제 방향 확인 · AMCL 방향 고치기 (turn_check)
  path_ready() / path_send([(x, y, yaw_rad), ...], controller)   (path 구간만) FollowPath 액션. 결과 · 취소는 nav_result / nav_cancel 그대로
  obstacle_watch(goal, path=[(x, y, yaw), ...])  (path 구간) 감시 경로를 Nav2 /plan 대신 이 경로로
  sweep_check(yaw_from, yaw_to, foot) -> None | 이유   (path 구간 제자리 회전, 없으면 지도만 봄) 몸이 쓸고 갈 자리의 라이다 점
  nav_ready(through=True) / nav_send_through([(x, y, yaw_rad), ...]) / nav_remaining() -> int | None
                                             NavigateThroughPoses (through 구간만. 남은 지점 수 = Nav2 피드백 number_of_poses_remaining)
  clear_costmaps()
  vision_enable(on: bool)                    /path_follow/enable 발행 (True = 하트비트 한 번)
  vision_warm(on: bool)                      (선택) /path_follow/warm 발행 — 비전 노드(--idle)가 추론만 미리 돌림, 주행은 안 함 (12-17 jiu)
  vision_status() -> (text | None, age_s)    마지막 /path_follow/status 문자열과 받은 뒤 지난 시간
  (12-16, nav obstacle: true 일 때만) 라이다 정지 감시 — won5 scan_monitor.ScanPathMonitor
  obstacle_watch(goal | None)               감시 시작 (Nav2 경로를 따라감, goal = 경로 받기 전 직선 대용) / None = 끝
  obstacle_check(now) -> str | None         멈출 이유 (None = 안전)
  obstacle_clear(now) -> bool               0.8초 계속 비었음 → 다시 가도 됨
  obstacle_is_object() -> bool              마지막 이유가 '진행 경로의 장애물' 인지 (라이다 지연 · 위치 미확인 이 아니라)
  cmd(lin, ang)                              /cmd_vel 직접 발행 (align, 정지용)
  dock_enable(on: bool)                      /dock/enable 발행 (True = 하트비트 한 번)
  dock_bay(name: str)                        /dock/bay 발행 (지정 칸 이름, 12-09)
  dock_status() -> (text | None, age_s)      마지막 /dock/status 문자열과 받은 뒤 지난 시간
  log(text)
"""
import math
import os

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
    if parts[0] == 'IDLE':                     # 12-17 jiu: 비전 노드 --idle 쉼 (준비 · 허가 신호 없음)
        return 'IDLE', 'IDLE'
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
    # axis (12-09): 주면 yaw 대신 '이 방향 또는 반대 방향 중 지금 위치에서 목표로 가는 쪽' (좁은 통로를 따라 들어가 그대로 서게)
    # yaw_keep (12-11): 목표 방향 = 지금 방향 (좁은 통로에서 나온 뒤 통로를 따라 그대로). skip_within: 이미 이 거리(m) 안이면 바로 DONE
    # through (12-11): NavigateThroughPoses. via = [{name, x, y, yaw(도)}, …] 경유 지점 (멈추지 않고 지나감) → 마지막 (x, y, yaw) 에 섬
    #   passed = 지난 경유 지점 수 (Nav2 피드백의 남은 지점 수로 셈, 성공하면 전부)
    # near_keep (12-15): axis 일 때 목표가 이 거리(m) 안이면 '목표 쪽' 대신 '지금 방향에 가까운 쪽' (칸 앞에서 몇 cm 지나쳐 다시 갈 때
    #   반대 방향을 목표로 줘서 Nav2 가 통로 끝까지 가서 돌아오던 것, 12-15 mate2 1-3 재전송 58초)
    # done_xy · done_yaw (12-15): Nav2 가 목표 done_xy(m) · done_yaw(도) 안에 done_hold 초 있으면 취소하고 DONE (뒤 정렬 구간이 마저 맞춤).
    #   제자리 회전이 없는 Nav2 는 도착 각도 허용(12.6°)을 맞추려고 앞뒤로 조금씩 40초 넘게 움직였음 (12-15 mate2 1-3, 72° → 77°)
    # obstacle (12-16): 라이다로 경로 앞 지도에 없는 물체를 보면 Nav2 를 취소하고 섬 → 0.8초 비면 목표 다시 보냄.
    #   avoid: obstacle_wait 초 지나도 막혀 있고 목표까지 avoid_min_left 넘게 남으면 비전 비켜 가기
    #   (path_follow_onboard.py --lidar-guard --avoid-planner) → DONE 이면 목표 다시 보냄. avoid_tries 번까지.
    #   obstacle_timeout 초 동안 못 가면 FAIL. 서 있던 · 비켜 가던 시간은 timeout 에서 뺌
    # 비켜 가기 끝을 오케스트레이터가 판단 (12-16 044, 025 온보드 주행처럼 DONE 을 안 보내는 비전 노드용. DONE 을 보내면 그것도 받음):
    #   기준선 = 막혔을 때 남은 경로 (path) 또는 지금 자리 → 목표 직선 (nav). 장애물 = 라이다 감시가 찾은 점 (io.obstacle_hit_xy)
    #   ① 기준선 위로 몸 뒤끝(avoid_rear)이 장애물 + avoid_pass_margin 을 지남 (장애물 위치를 모르면 avoid_clear_m 을 감)
    #   ② 기준선에서 옆 avoid_back_lat(m) · 방향 avoid_back_deg(도) 안  ③ 비전 상태 GO (앞이 빈 길) 가 avoid_go_hold 초
    #   셋 다 → 비전 끄고 목표 다시. 기준선 따라 avoid_max_m 을 넘게 가면 실패 (→ 다시 섬 → 비면 가고, 남은 횟수면 또 비켜 감)
    DEFAULTS = dict(x=REQ, y=REQ, yaw=None, axis=None, timeout=120.0, clear_costmaps=True, server_wait=5.0,
                    yaw_keep=False, skip_within=0.0, through=False, via=None,
                    near_keep=0.0, done_xy=0.0, done_yaw=0.0, done_hold=0.5,
                    obstacle=False, obstacle_wait=2.0, obstacle_timeout=30.0,
                    avoid=False, avoid_tries=2, avoid_timeout=45.0, avoid_min_left=0.30,
                    avoid_rear=0.177, avoid_pass_margin=0.05, avoid_clear_m=0.30, avoid_back_lat=0.05,
                    avoid_back_deg=15.0, avoid_go_hold=0.5, avoid_max_m=1.5,
                    avoid_end_left=0.30, avoid_side_ok=True, avoid_side_deg=6.0, avoid_merge_swing=0.01)
    # (12-16 19:28 mate4 F2 실주행) 좁은 줄(29.5cm)에서 025 는 벽 옆 1.6cm 로 지나간 뒤 바구니 끝(뒤 17.7cm)이 벽에 쓸려 가운데로 못 돎
    #   avoid_end_left: 지난 뒤 목표(경로 끝)까지 이만큼 안이면 비전 끄고 경로로 (줄 끝 벽까지 가서 서던 것)
    #   avoid_side_ok: 지났고 GO 이고 방향이 경로와 avoid_side_deg 안이면 옆으로 떨어져 있어도 넘김 → path 는 '지금 옆 거리 그대로 나란히
    #     → 바구니 끝 쓸림이 avoid_merge_swing(m) 안인 길이로 천천히 합류' 경로 (지도는 F 줄 벽이 1~2cm 안쪽이라 검사에 안 씀)

    def start(self, io, now):
        super().start(io, now)
        x, y = float(self.p['x']), float(self.p['y'])
        self.skip = False
        self.via = list(self.p['via'] or [])
        self.passed = 0
        pose = io.pose()
        if self.p['yaw_keep'] and pose is not None:
            self.p['yaw'] = round(math.degrees(pose[2]), 2)
        if pose is not None and float(self.p['skip_within']) > 0 and math.hypot(x - pose[0], y - pose[1]) <= float(self.p['skip_within']):
            self.skip = True
            self.note = f'이미 {math.hypot(x - pose[0], y - pose[1]) * 100:.1f}cm 안 → Nav2 안 씀'
            self.goal = (x, y, pose[2])
            return
        if self.p['yaw'] is None and self.p['axis'] is None:
            self.p['yaw'] = round(math.degrees(pose[2]), 2) if pose is not None else 0.0
        if self.p['axis'] is not None:
            a = math.radians(float(self.p['axis']))
            pose = io.pose()
            if (pose is not None and float(self.p['near_keep']) > 0
                    and math.hypot(x - pose[0], y - pose[1]) <= float(self.p['near_keep'])):
                if abs(wrap(a - pose[2])) > math.pi / 2:          # 가까우면 지금 방향에 가까운 쪽 (돌아 나가지 않게)
                    a = wrap(a + math.pi)
            elif pose is not None and (x - pose[0]) * math.cos(a) + (y - pose[1]) * math.sin(a) < 0:
                a = wrap(a + math.pi)
            self.p['yaw'] = round(math.degrees(a), 2)
        self.near_t = None
        self.goal = (x, y, math.radians(float(self.p['yaw'])))
        self.avoid_seg, self.avoids, self.block_t, self.block_why = None, 0, None, ''
        if self.p['clear_costmaps']:
            io.clear_costmaps()            # 앞 구간(비전 등)에서 찍힌 벽·장애물 지우기
            self.phase, self.t_phase = 'clear', now
        else:
            self.phase, self.t_phase = 'connect', now

    def tick(self, io, now):
        p = self.p
        if getattr(self, 'skip', False):
            return DONE
        if self.phase == 'clear':
            if now - self.t_phase >= 0.3:  # 비우기 요청이 처리될 시간
                self.phase, self.t_phase = 'connect', now
            return RUNNING
        if self.phase == 'connect':
            if p['through'] and not hasattr(io, 'nav_send_through'):
                self.note = 'through 구간인데 io 에 nav_send_through 없음'
                return FAIL
            if io.nav_ready(True) if p['through'] else io.nav_ready():
                if p['through']:
                    left = self.via[self.passed:]          # 장애물로 섰다가 다시 보낼 때는 지난 경유 지점 빼고
                    poses = [(float(v['x']), float(v['y']), math.radians(float(v['yaw']))) for v in left]
                    io.nav_send_through(poses + [self.goal])
                    io.log(f'{self.label()} 목표 전송 (지나가기) ' + ' → '.join(
                        [f'{v["name"]}({float(v["x"]):.2f}, {float(v["y"]):.2f})' for v in left]
                        + [f'{self.name}({self.goal[0]:.2f}, {self.goal[1]:.2f}) yaw={p["yaw"]:.0f}° 섬']))
                else:
                    io.nav_send(*self.goal)
                    io.log(f'{self.label()} 목표 전송 x={self.goal[0]:.2f} y={self.goal[1]:.2f} yaw={p["yaw"]:.0f}°')
                if p['obstacle']:
                    self._watch(io)
                self.phase, self.t_phase = 'driving', now
            elif now - self.t_phase > p['server_wait']:
                self.note = f'Nav2 액션 서버({"navigate_through_poses" if p["through"] else "navigate_to_pose"}) 없음'
                return FAIL
            return RUNNING
        if self.phase == 'blocked':
            return self._tick_blocked(io, now)
        if self.phase == 'avoid':
            return self._tick_avoid(io, now)
        # driving
        if p['obstacle'] and self.phase == 'driving':
            why = io.obstacle_check(now)
            if why:
                io.nav_cancel()
                io.cmd(0.0, 0.0)
                self.block_t, self.block_why, self.phase = now, why, 'blocked'
                io.log(f'{self.label()} 라이다 정지: {why} → Nav2 취소하고 섬')
                return RUNNING
        r = io.nav_result()
        if p['through'] and self.via and r is None:
            rem = io.nav_remaining()
            if rem is not None:     # 남은 지점 수 (마지막 목표 포함) → 지난 경유 지점 수
                self.passed = max(self.passed, min(len(self.via), len(self.via) + 1 - int(rem)))
        if r is None:
            if now - self.t0 > p['timeout']:
                io.nav_cancel()
                self.note = f'시간 초과 {p["timeout"]:.0f}s → 취소'
                if p['obstacle']:
                    io.obstacle_watch(None)
                return FAIL
            if float(p['done_xy']) > 0 and not p['through']:
                pose = io.pose()
                ok = False
                if pose is not None:
                    dxy = math.hypot(pose[0] - self.goal[0], pose[1] - self.goal[1])
                    dyaw = abs(math.degrees(wrap(pose[2] - self.goal[2])))
                    ok = dxy <= float(p['done_xy']) and dyaw <= float(p['done_yaw'])
                if not ok:
                    self.near_t = None
                elif self.near_t is None:
                    self.near_t = now
                elif now - self.near_t >= float(p['done_hold']):
                    io.nav_cancel()
                    self.note = f'가까이 와서 끝 (오차 {dxy * 100:.1f}cm, yaw {dyaw:.0f}° — 뒤 구간이 맞춤)'
                    return DONE
            return RUNNING
        if r == 'REJECTED' and not getattr(self, 'retried', False) and now - self.t_phase < 3.0:
            # 앞 목표가 다른 액션(가서 서기 ↔ 지나가기)이었으면 취소가 끝나기 전에 와서 거절될 수 있음 → 0.3초 뒤 한 번 더
            self.retried = True
            io.log(f'{self.label()} Nav2 가 목표 거절 → 0.3초 뒤 다시 보냄')
            self.phase, self.t_phase = 'clear', now
            return RUNNING
        if r != 'SUCCEEDED':
            self.note = f'Nav2 결과 {r}'
            if p['obstacle']:
                io.obstacle_watch(None)
            return FAIL
        self.passed = len(self.via)
        if p['obstacle']:
            io.obstacle_watch(None)
        pose = io.pose()
        if pose:
            dx, dy = pose[0] - self.goal[0], pose[1] - self.goal[1]
            self.note = (f'도착 오차 {math.hypot(dx, dy) * 100:.1f}cm, '
                         f'yaw {math.degrees(wrap(pose[2] - self.goal[2])):+.1f}°')
        return DONE

    def _watch(self, io):
        """라이다 감시 켜기 (감시 경로 = Nav2 /plan, 오기 전엔 다음 점까지 직선)"""
        io.obstacle_watch(self._next_target())

    def _next_target(self):
        """다음에 갈 점 (남은 경유 지점 또는 목표)"""
        if self.p['through'] and self.passed < len(self.via):
            v = self.via[self.passed]
            return float(v['x']), float(v['y']), math.radians(float(v['yaw']))
        return self.goal

    def _left(self, io):
        """목표까지 남은 직선 거리 (m, 경유 지점 거쳐서). 위치 모르면 None"""
        pose = io.pose()
        if pose is None:
            return None
        pts = [(float(v['x']), float(v['y'])) for v in (self.via[self.passed:] if self.p['through'] else [])]
        pts.append(self.goal[:2])
        d, (px, py) = 0.0, pose[:2]
        for x, y in pts:
            d += math.hypot(x - px, y - py)
            px, py = x, y
        return d

    def _skip_passed_via(self, io):
        """비켜 가다 지나친 경유 지점은 지난 것으로 (다시 보내면 Nav2 가 장애물 쪽으로 되돌아감, 12-16 시험 E).
        경유 지점 → 다음 점 방향으로 로봇이 그 점보다 앞에 있으면 지남"""
        pose = io.pose()
        if pose is None or not self.p['through']:
            return
        while self.passed < len(self.via):
            v = self.via[self.passed]
            vx, vy = float(v['x']), float(v['y'])
            nxt = self.via[self.passed + 1] if self.passed + 1 < len(self.via) else None
            nx, ny = (float(nxt['x']), float(nxt['y'])) if nxt else self.goal[:2]
            dx, dy = nx - vx, ny - vy
            n = math.hypot(dx, dy)
            if n < 1e-6 or ((pose[0] - vx) * dx + (pose[1] - vy) * dy) / n <= 0.0:
                break
            io.log(f'{self.label()} 경유 지점 {v.get("name", "?")} 은 비켜 가며 지남')
            self.passed += 1

    def _resume(self, io, now, why):
        self.t0 += now - self.block_t          # 서 있던 시간은 timeout 에서 뺌
        self.block_t, self.retried = None, False
        self._skip_passed_via(io)
        io.log(f'{self.label()} {why} → 목표 다시 보냄')
        if self.p['clear_costmaps'] or self.avoid_seg is not None:
            io.clear_costmaps()                # 비켜 간 장애물·비전 구간 흔적 지우기
            self.phase, self.t_phase = 'clear', now
        else:
            self.phase, self.t_phase = 'connect', now
        self.avoid_seg = None
        return RUNNING

    def _tick_blocked(self, io, now):
        p = self.p
        io.cmd(0.0, 0.0)
        if io.obstacle_clear(now):
            return self._resume(io, now, f'장애물 없어짐 ({now - self.block_t:.1f}s 섬)')
        waited = now - max(self.block_t, getattr(self, 'wait_t', None) or self.block_t)   # 비켜 가던 시간은 안 셈
        left = self._left(io)
        can_avoid = (p['avoid'] and self.avoids < int(p['avoid_tries']) and io.obstacle_is_object()
                     and left is not None and left >= float(p['avoid_min_left']))
        if can_avoid and hasattr(io, 'vision_warm'):
            io.vision_warm(True)    # 12-17 jiu: 기다리는 동안 비전 추론만 미리 (--idle 이면 평소엔 쉼) → 비켜 갈 때 바로 판단
        if can_avoid and waited >= float(p['obstacle_wait']):
            self.avoids += 1
            self._avoid_ref_start(io)         # 감시를 끄기 전에 (장애물 위치는 감시기가 앎)
            io.obstacle_watch(None)           # 비켜 가는 동안은 비전 노드의 lidar_guard 가 지킴
            spec = dict(VisionSeg.DEFAULTS, exit=None, end_on_no_path=False, timeout=float(p['avoid_timeout']),
                        name=f'{self.name} 비켜 가기 {self.avoids}')
            self.avoid_seg = VisionSeg(spec, self.idx)
            self.avoid_seg.start(io, now)
            self.phase = 'avoid'
            self.note = f'비켜 가기 {self.avoids}/{int(p["avoid_tries"])} (남은 {left * 100:.0f}cm)'
            return RUNNING
        if waited > float(p['obstacle_timeout']):
            self.note = (f'라이다 정지 {waited:.0f}s — {self.block_why}'
                         + (f' (비켜 가기 {self.avoids}번 실패)' if self.avoids else '')
                         + ('' if left is None or left >= float(p['avoid_min_left']) or not p['avoid']
                            else f' (목표까지 {left * 100:.0f}cm 라 비켜 가기 안 함)'))
            io.obstacle_watch(None)
            return FAIL
        return RUNNING

    def _avoid_ref(self, io):
        """비켜 간 뒤 돌아올 기준선 [(x, y, yaw)] — nav: 지금 자리 → 남은 경유 지점 → 목표 꺾은선 (2cm 간격)"""
        pose = io.pose()
        if pose is None:
            return []
        pts = [(float(v['x']), float(v['y'])) for v in (self.via[self.passed:] if self.p['through'] else [])]
        pts.append(self.goal[:2])
        out, (px, py) = [], pose[:2]
        for gx, gy in pts:
            d = math.hypot(gx - px, gy - py)
            if d < 0.02:
                continue
            n, yaw = int(d / 0.02) + 1, math.atan2(gy - py, gx - px)
            out += [(px + (gx - px) * i / n, py + (gy - py) * i / n, yaw) for i in range(0 if not out else 1, n + 1)]
            px, py = gx, gy
        return out

    def _avoid_ref_start(self, io):
        ref = self._avoid_ref(io)
        self.av_ref, self.av_cum = ref, [0.0]
        for a, b in zip(ref, ref[1:]):
            self.av_cum.append(self.av_cum[-1] + math.dist(a[:2], b[:2]))
        hit = getattr(io, 'obstacle_hit_xy', lambda: None)()
        self.av_obs = self._ref_at(hit)[0] if (hit is not None and ref) else None
        pose = io.pose()
        self.av_s0 = self._ref_at(pose[:2])[0] if (pose is not None and ref) else None
        self.av_go_t = None
        io.log(f'{self.label()} 비켜 가기 기준선 {self.av_cum[-1] if ref else 0:.2f}m, 장애물 '
               + (f'({hit[0]:.3f}, {hit[1]:.3f}) 기준선 {self.av_obs - (self.av_s0 or 0.0):+.2f}m' if self.av_obs is not None
                  else '위치 모름 → 지나간 거리로'))

    def _ref_at(self, xy):
        """기준선에서 xy 와 가장 가까운 곳: (기준선 거리 s, 옆 거리 +왼쪽, 그곳 방향)"""
        ref, cum = self.av_ref, self.av_cum
        if len(ref) == 1:
            return 0.0, math.dist(xy, ref[0][:2]), ref[0][2]
        best = None
        for i in range(len(ref) - 1):
            (x0, y0, _), (x1, y1, _) = ref[i], ref[i + 1]
            dx, dy = x1 - x0, y1 - y0
            L2 = dx * dx + dy * dy
            f = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, ((xy[0] - x0) * dx + (xy[1] - y0) * dy) / L2))
            px, py = x0 + dx * f, y0 + dy * f
            d2 = (xy[0] - px) ** 2 + (xy[1] - py) ** 2
            if best is None or d2 < best[0]:
                L = math.sqrt(L2)
                lat = 0.0 if L < 1e-9 else (dx * (xy[1] - y0) - dy * (xy[0] - x0)) / L
                best = (d2, cum[i] + f * L, lat, math.atan2(dy, dx) if L > 1e-9 else ref[i][2])
        return best[1], best[2], best[3]

    def _avoid_judge(self, io, now):
        """오케스트레이터 쪽 끝 판단 → None (계속) | (DONE|FAIL, 이유)"""
        p, v = self.p, self.avoid_seg
        pose = io.pose()
        if pose is None or not getattr(self, 'av_ref', None) or self.av_s0 is None:
            return None
        s, lat, ryaw = self._ref_at(pose[:2])
        moved = s - self.av_s0
        if moved > float(p['avoid_max_m']):
            return FAIL, f'기준선 따라 {moved * 100:.0f}cm 가도 못 끝냄 (avoid_max_m)'
        if self.av_obs is not None:
            passed = s - float(p['avoid_rear']) >= self.av_obs + float(p['avoid_pass_margin'])
            past_txt = f'몸 뒤끝이 장애물을 {(s - float(p["avoid_rear"]) - self.av_obs) * 100:.0f}cm 지남'
        else:
            passed = moved >= float(p['avoid_clear_m'])
            past_txt = f'{moved * 100:.0f}cm 감 (장애물 위치 모름)'
        left = self.av_cum[-1] - s
        at_end = left <= 0.02
        dyaw = math.degrees(wrap(pose[2] - ryaw))
        back = abs(lat) <= float(p['avoid_back_lat']) and abs(dyaw) <= float(p['avoid_back_deg'])
        go = v.state == 'GO'
        self.av_go_t = (self.av_go_t or now) if go else None
        self.av_side = None
        if at_end:          # 비켜 가다 목표(경로 끝)까지 옴 → 비전이 더 가지 않게 끄고, 남은 것은 경로가 맞춤
            return DONE, f'기준선 끝까지 옴 (경로선 옆 {lat * 100:+.1f}cm · {dyaw:+.0f}°)'
        if passed and left <= float(p['avoid_end_left']):
            self.av_side = lat if abs(lat) > float(p['avoid_back_lat']) else None
            return DONE, f'{past_txt}, 목표 {left * 100:.0f}cm 앞 (경로선 옆 {lat * 100:+.1f}cm · {dyaw:+.0f}°)'
        if passed and go and now - self.av_go_t >= float(p['avoid_go_hold']):
            if back:
                return DONE, f'{past_txt}, 경로선 옆 {lat * 100:+.1f}cm · {dyaw:+.0f}°, 비전 GO'
            if p['avoid_side_ok'] and abs(dyaw) <= float(p['avoid_side_deg']):
                self.av_side = lat
                return DONE, f'{past_txt}, 비전 GO, 경로선 옆 {lat * 100:+.1f}cm 그대로 나란히 ({dyaw:+.0f}°) → 천천히 합류'
        return None

    def _tick_avoid(self, io, now):
        if self.avoid_seg.phase != 'stopping':
            judged = self._avoid_judge(io, now)
            if judged is not None:
                self.avoid_seg._finish(io, now, judged[0], judged[1])
        r = self.avoid_seg.tick(io, now)
        if r == RUNNING:
            return RUNNING
        note = self.avoid_seg.note
        if r == DONE:
            pose = io.pose()
            tol = float(self.p.get('avoid_arrive_tol', 0.08))
            if (pose is not None and tol > 0 and math.dist(pose[:2], self.goal[:2]) <= tol
                    and self.av_ref and self._ref_at(pose[:2])[0] >= self.av_cum[-1] - tol):
                io.obstacle_watch(None)       # 비켜 가다 목표에 이미 옴 (옆 몇 cm) → 다시 보내지 않고 도착 (다시 보내면 옆 4cm 목표로 크게 돌려 함)
                self.avoid_seg = None
                self.passed = len(getattr(self, 'via', []) or [])
                self.note = f'비켜 가며 목표 도착 (오차 {math.dist(pose[:2], self.goal[:2]) * 100:.1f}cm, {note})'
                return DONE
            return self._resume(io, now, f'비켜 가기 끝 ({note})')
        io.log(f'{self.label()} 비켜 가기 실패: {note}')
        self.avoid_seg = None
        self.wait_t = now                 # obstacle_timeout 은 여기부터 다시 셈 (12-16: 비켜 간 30초가 대기로 세어져 바로 FAIL)
        self._watch(io)   # 다시 섬 → 비면 가고, 남은 횟수 있으면 또 비켜 감
        self.block_why, self.phase = f'비켜 가기 실패 ({note})', 'blocked'
        return RUNNING

    def abort(self, io):
        ph = getattr(self, 'phase', '')
        if ph == 'driving':
            io.nav_cancel()
        if ph == 'avoid' and self.avoid_seg is not None:
            self.avoid_seg.abort(io)
        if self.p.get('obstacle') and ph in ('driving', 'blocked', 'avoid', 'clear', 'connect'):
            io.obstacle_watch(None)


class PathSeg(NavSeg):
    """그래프 노드 경로 → FollowPath (12-16). via = [{name, x, y}] 지나갈 노드, (x, y) = 마지막 노드 (서는 곳).
    경로는 시작할 때 · 다시 보낼 때마다 지금 자리에서 남은 노드로 새로 만듦 (path_plan.plan).
    passed = 지난 via 수 (로봇이 그 노드를 지나 다음 노드 쪽으로 넘어가면 지남)
    turn_deg: 첫 방향(15cm 앞)이 이보다 크게 다르면 먼저 제자리에서 turn_w 로 돎 (RPP use_rotate_to_heading: false 라
              큰 각도를 앞으로 돌며 경로를 벗어남, 041 mate4 R6). 지도에서 돌 자리가 안 되면 돌지 않고 그대로 보냄
    end_tol: 경로 끝을 3cm 넘게 지나고 end_tol 안이면 도착 (RPP 가 끝을 살짝 지나면 되돌아오려다 서는 것, 041)"""
    kind = 'path'
    # turn_check: 돈 뒤 멈춰 라이다 스캔을 지도 벽에 맞춰 봐서 8° 넘게 덜/더 돌았으면 AMCL 방향을 고치고 남은 만큼 다시 돎
    #   (041 12-16 mate4: 바퀴가 미끄러져 AMCL 92° · 실제 약 60°). turn_checks 번까지
    # track_giveup: '경로상의 위치 미확인' · '지도 위치 급변' 으로 선 채 이만큼 지나면 FAIL (FM 이 다시 보냄, 041 8초)
    # foot: 몸 꼭짓점 [[x, y], …] (지도 검사용, 없으면 바구니형). 로봇마다 다름 → 제자리 회전 가능한 곳이 다름
    # charger_exit: 현재 방향에 이어지는 전진 경로를 두 차체 모델로 검사한다. 실패하면 정지한다.
    #   출차 중에는 비전 회피나 회피 경로 이어받기로 이 검사를 우회하지 않는다.
    # rev_exit: 예전 직접 작성한 path 구간 호환용. MoveRunner의 충전소 출차에서는 사용하지 않는다.
    DEFAULTS = dict(NavSeg.DEFAULTS, map=None, controller='FollowPathGraph', checker='general_goal_checker', arc_fit=True,
                    turn_deg=30.0, turn_w=0.2, turn_tol=3.0, turn_timeout=30.0, end_tol=0.14,
                    turn_check=True, turn_checks=2, track_giveup=8.0, foot=None,
                    rev_exit=False, rev_controller='FollowPathReverse', rev_checker='general_goal_checker',
                    charger_exit=False, exit_foot=None, exit_keepouts=None, exit_margin=0.01,
                    exit_heading_tolerance=3.0,
                    charger_approach=False, dock_yaw=0.0, dock_max_lat=0.05, dock_max_yaw=8.0,
                    moving=False, near_node=0.10, turn_guard=True, back_out=True, back_deg=120.0,
                    reroute=True, graph_nodes=None, graph_adj=None, here_r=0.15, creep_max=0.12, creep_v=0.03)
    # turn_guard (12-16 jiu): 제자리 회전 중 라이다로 몸이 쓸고 갈 자리를 봄 (io.sweep_check). 지도에 없는 점이 있으면 서서 기다리고,
    #   0.8초 비면 마저 돎. obstacle_timeout 초 넘게 막히면 FAIL. 기다린 시간은 turn_timeout · timeout 에서 뺌.
    #   감시기가 없으면(io 에 mon 없음) 예전처럼 지도(sweep_ok)만 봄
    # reroute (12-16 사용자): 가야 할 방향으로 지도상 돌 수 없을 때 지금 노드(here_r 안)에서 앞으로 갈 수 있는 이웃이 있으면
    #   움직이지 않고 FAILED 'REROUTE at=<노드> fwd=<이웃,…>' → 관제가 그 이웃으로 시작하는 길을 다시 줌 (README_followpath 7절).
    #   앞으로 갈 이웃이 없을 때만 back_out (곧은 줄 안 후진). 둘 다 안 되면 'REROUTE … fwd=' (사람 확인)
    # back_out (12-16 mate4 F1W): 가야 할 방향이 back_deg 넘게 뒤쪽이고 지도상 돌 자리가 없으면 (좁은 줄 막다른 곳)
    #   경로를 뒤로 따라가다 돌 수 있는 첫 노드에서 섬 (rev_controller) → 거기서 돌아 앞으로. 끝 노드까지 못 돌면 끝까지 후진
    # moving: 앞 명령의 경로를 달리는 중에 이어받음 (MoveRunner keep_nav) → 제자리 회전하지 않음 (가는 중이라 RPP 가 호로 이어 감).
    #   관제는 노드 10cm 앞(PASS_R)에서 다음 MOVE 를 보내므로, 모퉁이 바로 앞에서는 15cm 앞 방향이 이미 꺾여 있음
    # near_node: 첫 노드에서 이 거리 안이고 거기서 크게 꺾이면 그 노드로 되돌아가지 않고 지금 자리에서 돎 (041 12-16 mate4 R6 134°)

    def start(self, io, now):
        Segment.start(self, io, now)
        p = self.p
        if p['charger_exit'] or p['charger_approach']:
            p['avoid'] = False
        p['through'] = False                       # NavSeg 의 through 처리는 안 씀 (경유는 경로 위치로 셈)
        self.via = list(p['via'] or [])
        self.passed, self.skip, self.retried = 0, False, False
        self.goal = (float(p['x']), float(p['y']), math.radians(float(p['dock_yaw'])) if p['charger_approach'] else 0.0)
        self.avoid_seg, self.avoids, self.block_t, self.block_why = None, 0, None, ''
        self.poses, self.prog, self.kind_note = [], 0, ''
        self.via_base, self.via_idx = 0, []
        self.checks, self.expect_yaw = 0, None
        self.dock_turns = 0
        self.rev, self.rev_note = None, ''
        self.creep = None
        self.turn_block_t = self.turn_clear_t = None
        self.fit = None
        self.exit_fit = None
        if p['map']:
            import path_plan
            self.fit = path_plan.load_map(p['map'], p['foot'])
            if p['charger_exit'] or p['charger_approach']:
                self.exit_fit = path_plan.load_map(p['map'], p['exit_foot'] or p['foot'])
                if p['exit_keepouts']:
                    self.fit = self.fit.with_keepouts(p['exit_keepouts'])
                    self.exit_fit = self.exit_fit.with_keepouts(p['exit_keepouts'])
        self.phase, self.t_phase = 'connect', now
        if p['clear_costmaps']:
            io.clear_costmaps()
            self.phase = 'clear'
        old, self.adopt = getattr(self, 'adopt', None), None
        if old is not None and not (p['charger_exit'] or p['charger_approach']):
            self._adopt_avoid(io, now, old)

    def _adopt_avoid(self, io, now, old):
        """앞 명령이 비켜 가는 중에 새 MOVE 가 옴 (관제가 노드 10cm 앞에서 다음 명령을 보냄) → 비켜 가기를 끊지 않고 이어받음.
        (12-16 20:25 mate4 F1: 비켜 가다 F1M 근처에서 #7 이 와서 025 를 끄고 새 경로 → 라이다가 바로 다시 섬 → 2초 뒤 다시 비켜 감, 약 3초 멈칫)
        기준선 = 앞 구간 기준선 그대로 (장애물 위치 · 지나간 거리 유지) + 그 끝에서 새 노드들까지 이어 붙임"""
        self.avoid_seg, self.avoids = old.avoid_seg, old.avoids
        self.block_t, self.block_why = now, old.block_why     # 이 구간은 지금부터 (선 시간을 t0 에서 뺄 때 이 구간 시간만)
        self.wait_t = getattr(old, 'wait_t', None)
        ref = list(old.av_ref)
        cum = list(old.av_cum)
        self.av_ref, self.av_cum = ref, cum
        for gx, gy in self._nodes_left():
            if ref:
                s_, lat, _ = self._ref_at((gx, gy))
                if s_ < cum[-1] - 0.03 or math.dist((gx, gy), ref[-1][:2]) < 0.03:
                    continue                          # 앞 기준선 안의 노드 (이미 들어 있음)
            px, py = ref[-1][:2] if ref else (gx, gy)
            d = math.hypot(gx - px, gy - py)
            if d < 0.02:
                continue
            n, yaw = int(d / 0.02) + 1, math.atan2(gy - py, gx - px)
            for i in range(1, n + 1):
                q = (px + (gx - px) * i / n, py + (gy - py) * i / n, yaw)
                cum.append(cum[-1] + math.dist(ref[-1][:2], q[:2]))
                ref.append(q)
        self.av_obs, self.av_s0, self.av_go_t = old.av_obs, old.av_s0, old.av_go_t
        self.phase, self.t_phase = 'avoid', now
        self.note = old.note
        io.log(f'{self.label()} 앞 명령의 비켜 가기를 이어받음 (기준선 {cum[-1]:.2f}m 로 늘림, 비전은 그대로)')

    def _here(self, pose):
        """지금 자리에 가장 가까운 그래프 노드 (here_r 안일 때만)"""
        nodes = self.p.get('graph_nodes') or {}
        if not nodes or pose is None:
            return None
        n = min(nodes, key=lambda k: math.dist(nodes[k], pose[:2]))
        return n if math.dist(nodes[n], pose[:2]) <= float(self.p['here_r']) else None

    @staticmethod
    def _past(pose, a, b, d01, lat_max=0.08):
        """지금 자리가 노드 a 를 지나 a → b 선분 위에 있나: b 에 a 보다 가깝고 (041 prev 규칙) + 선분 쪽으로 나가 있고 (t > 0)
        + 선분에서 옆으로 lat_max 안 (12-17: E1 북서 13cm 에서 TM 이 T2 보다 가깝다고 T2 를 뺌 → 모퉁이를 대각선으로 지름)"""
        if d01 < 1e-6 or math.dist(pose[:2], b) > d01 - 0.01:
            return False
        ux, uy = (b[0] - a[0]) / d01, (b[1] - a[1]) / d01
        dx, dy = pose[0] - a[0], pose[1] - a[1]
        return dx * ux + dy * uy > 0 and abs(dy * ux - dx * uy) <= lat_max

    def _nodes_left(self):
        return [(float(v['x']), float(v['y'])) for v in self.via[self.passed:]] + [self.goal[:2]]

    def _plan_charger_approach(self, io):
        """Reverse a checked departure, preserving the final docking heading."""
        import path_plan
        pose = io.pose()
        self.rev, self.creep = None, None
        if pose is None or self.fit is None or self.exit_fit is None:
            self.rev_note = '충전소 후진 접근: 현재 위치 또는 지도 없음'
            return None
        remaining = self.via[self.passed:]
        escape_nodes = [(float(v['x']), float(v['y'])) for v in reversed(remaining)] + [pose[:2]]
        forward = path_plan.plan_forward_exit(self.goal, escape_nodes, self.exit_fit, extra_fit=self.fit,
                                              margin=float(self.p['exit_margin']),
                                              via_radius=max(0.0, min(0.09, float(self.p['near_node']) - 0.01)))
        if forward is None:
            self.rev_note = '충전소 후진 접근 경로를 확보하지 못함 — CA 앞 회전·전진 우회 없이 정지'
            return None
        poses = list(reversed(forward[0]))
        heading = poses[0][2]
        error = wrap(heading - pose[2])
        count = max(1, math.ceil(abs(error) / math.radians(2)))
        sweep = [(pose[0], pose[1], wrap(pose[2] + error * k / count)) for k in range(count + 1)]
        fits = (self.fit, self.exit_fit)
        if (not all(f.fits_path(sweep) for f in fits)
                or min(f.clearance(sweep) for f in fits) < float(self.p['exit_margin'])):
            self.rev_note = '충전소 후진 접근 시작 방향을 안전하게 맞출 공간이 없음'
            return None
        self.poses, self.prog, self.via_base, self.via_idx = poses, 0, self.passed, []
        index = 0
        for v in remaining:
            index = min(range(index, len(poses)), key=lambda k: math.dist(poses[k][:2], (v['x'], v['y'])))
            if math.dist(poses[index][:2], (v['x'], v['y'])) > float(self.p['near_node']):
                self.rev_note = '충전소 후진 접근 경로가 예약된 경유 노드에서 벗어남'
                return None
            self.via_idx.append(index)
        self.rev = dict(path=poses, ix=len(self.via), name=self.name, goal_xy=self.goal[:2])
        self.kind_note = f'충전소 후진 접근 {len(poses)}점 {path_plan.length(poses):.2f}m · 도킹 방향 {math.degrees(self.goal[2]):.0f}°'
        if abs(math.degrees(error)) > float(self.p['turn_tol']):
            self.dock_turns += 1
            if self.dock_turns > 2:
                self.rev_note = '충전소 후진 접근 시작 방향 재정렬 한도 초과'
                return None
            return heading
        return None

    def _replan(self, io):
        """지금 자리 → 남은 노드. 반환: 먼저 돌 방향(rad) 또는 None"""
        if self.p['charger_approach']:
            return self._plan_charger_approach(io)
        import path_plan
        pose = io.pose()
        self.rev = None
        left = list(range(self.passed, len(self.via) + 1))          # 남은 노드 번호 (len(via) = 목표)
        pts = self._nodes_left()
        full_pts, full_left, skipped_past = list(pts), list(left), False
        if pose is not None:
            while len(pts) > 1:
                d0, d01 = math.dist(pose[:2], pts[0]), math.dist(pts[0], pts[1])
                if d0 < 0.03:
                    why = None                       # 바로 앞 노드 위
                elif self._past(pose, pts[0], pts[1], d01):
                    why = '이미 지남'                 # 그 노드를 지나 다음 노드 쪽 선분 위에 있음 → 되돌아가지 않음 (041 prev 규칙)
                    skipped_past = True
                elif (d0 <= float(self.p['near_node']) and not self.p['moving'] and float(self.p['turn_deg']) > 0
                      and abs(wrap(math.atan2(pts[1][1] - pose[1], pts[1][0] - pose[0]) - pose[2]))
                      > math.radians(float(self.p['turn_deg']))):
                    why = f'{d0 * 100:.0f}cm 앞, 거기서 꺾임 → 지금 자리에서 돎'
                else:
                    break
                if why:
                    nm = self.via[left[0]].get('name', '?') if left[0] < len(self.via) else self.name
                    io.log(f'{self.label()} {nm} 를 경로에서 뺌 ({why})')
                pts, left = pts[1:], left[1:]
            pts = [pose[:2]] + pts
        side, self.av_merge = getattr(self, 'av_merge', None), None
        merged = None
        if side is not None and pose is not None and not self.p['charger_exit']:
            merged = path_plan.side_merge(side['ref'], pose, side['lat'], float(self.p['avoid_rear']),
                                          float(self.p['avoid_merge_swing']))
        if merged is not None:
            self.poses, mnote = merged
            kind, corners = mnote, []
            self.prog = 0
            self.via_base, self.via_idx, k = self.passed, [], 0
            for v in self.via[self.passed:]:
                k = min(range(k, len(self.poses)), key=lambda j: math.dist(self.poses[j][:2], (float(v['x']), float(v['y']))))
                self.via_idx.append(k)
            self.kind_note = f'경로 {len(self.poses)}점 {path_plan.length(self.poses):.2f}m ({kind})'
            return None                            # 나란히 서 있음 → 제자리 회전 안 함
        self.poses, kind, corners = path_plan.plan(pts, self.fit, bool(self.p['arc_fit']))
        if kind == 'old' and skipped_past and pose is not None:
            # 12-17 mate1 E1 → [T2, TM]: T2 를 '지남' 으로 빼서 E1 → TM 대각선이 선반 모서리에 걸림 (Nav2 collision ahead × 6).
            # 뺀 노드를 다시 넣어 지도에 맞으면 그 길로
            p2, k2, c2 = path_plan.plan([pose[:2]] + full_pts, self.fit, bool(self.p['arc_fit']))
            if k2 != 'old':
                io.log(f'{self.label()} 뺀 노드를 빼면 지도에 안 맞음 ({kind}) → 다시 넣음 ({k2})')
                pts, left = [pose[:2]] + full_pts, full_left
                self.poses, kind, corners = p2, k2, c2
        if self.p['charger_exit']:
            forward = path_plan.plan_forward_exit(
                pose, pts[1:], self.exit_fit, extra_fit=self.fit,
                via_radius=max(0.0, min(0.09, float(self.p['near_node']) - 0.01)),
                margin=float(self.p['exit_margin']), heading_tolerance=float(self.p['exit_heading_tolerance']))
            if forward is None or self.fit is None or not self.fit.fits_path(forward[0]):
                self.poses = []
                self.rev_note = '충전소 전진 출차 경로를 확보하지 못함 — 후진 우회 없이 정지'
                return None
            self.poses, kind = forward
            corners = []
        self.prog = 0
        self.via_base, self.via_idx, k = self.passed, [], 0     # 남은 경유 노드마다 경로 점 번호 (앞으로만 찾음)
        for v in self.via[self.passed:]:
            k = min(range(k, len(self.poses)), key=lambda j: math.dist(self.poses[j][:2], (float(v['x']), float(v['y']))))
            self.via_idx.append(k)
        names = [v.get('name', '?') for v in self.via[self.passed:]] + [self.name]
        cn = ' '.join(f'{names[i - 1] if 0 < i <= len(names) else "?"}:{r}cm/{m}' for i, r, m in corners)
        self.kind_note = f'경로 {len(self.poses)}점 {path_plan.length(self.poses):.2f}m ({kind}{" " + cn if cn else ""})'
        if self.p['charger_exit']:
            return None                           # 출발 방향에 이어지는 전진 경로. 제자리 회전·후진 분기로 넘기지 않음
        if pose is None or len(self.poses) < 2 or float(self.p['turn_deg']) <= 0 or self.p['moving']:
            return None
        target = path_plan.start_heading(self.poses)
        err = wrap(target - pose[2])
        if abs(math.degrees(err)) <= float(self.p['turn_deg']):
            return None
        if not path_plan.sweep_ok(self.fit, pose[0], pose[1], pose[2], target):
            d = path_plan.creep_spot(self.fit, pose, target, float(self.p['creep_max'])) if float(self.p['creep_max']) > 0 else None
            if d is not None:                        # 몇 cm 앞이면 돌 수 있음 → 앞으로 가서 돎 (12-16 F2W 6cm 앞에 서서 '돌지 않고 보냄' → 벽 쪽으로 돎)
                self.creep = dict(d=d, x0=pose[0], y0=pose[1])
                io.log(f'{self.label()} 첫 방향 {math.degrees(err):+.0f}° 인데 여기서는 지도상 돌 자리 없음 → '
                       f'앞으로 {d * 100:.0f}cm 가서 돎')
                return None
            here = self._here(pose)
            fwd = (path_plan.forward_options(self.fit, pose, here, self.p['graph_nodes'], self.p['graph_adj'],
                                             float(self.p['turn_deg'])) if here and self.p['reroute'] and not self.p['rev_exit'] else [])
            if fwd:                                  # 앞으로 갈 수 있는 이웃이 있음 → 움직이지 않고 관제에 길을 다시 달라고 (FAILED REROUTE)
                nm = self.via[left[0]].get('name', '?') if left[0] < len(self.via) else self.name
                self.rev_note = (f'REROUTE at={here} fwd={",".join(fwd)} — {nm} 쪽은 {math.degrees(err):+.0f}° 돌아야 하는데 '
                                 f'지도상 돌 자리 없음. 앞으로 갈 수 있는 노드로 길을 다시 주세요')
                return None
            if self.p['back_out'] and abs(math.degrees(err)) >= float(self.p['back_deg']):
                ix = path_plan.node_index(self.poses, pts[1:])
                bk = path_plan.plan_back(self.poses, ix, self.fit)
                if bk is not None:
                    j, back = bk
                    nm = self.via[left[j]].get('name', '?') if left[j] < len(self.via) else self.name
                    self.rev = dict(path=back, ix=left[j], name=nm, goal_xy=pts[j + 1], back=True)
                    self.poses = back
                    self.kind_note = f'줄 따라 후진 {len(back)}점 {path_plan.length(back):.2f}m → {nm}'
                    io.log(f'{self.label()} 첫 방향 {math.degrees(err):+.0f}° 인데 지도상 돌 자리 없음 → {self.kind_note}'
                           + ('' if left[j] >= len(self.via) else ' (거기서 돌아 앞으로)'))
                    return None
            if self.p['rev_exit']:
                ex = path_plan.plan_exit(pose, pts[1], self.fit)
                nm = self.via[left[0]].get('name', '?') if left[0] < len(self.via) else self.name
                if ex is None:
                    self.rev_note = f'첫 방향 {math.degrees(err):+.0f}° — 제자리 회전도 후진 호도 지도상 안 됨 ({nm} 쪽)'
                    return None
                self.rev = dict(ex, ix=left[0], name=nm, goal_xy=pts[1])
                self.poses = ex['path']
                self.kind_note = f'후진 호 {len(self.poses)}점 {path_plan.length(self.poses):.2f}m → {nm} (먼저 {ex["turn_deg"]:+.0f}°)'
                io.log(f'{self.label()} 첫 방향 {math.degrees(err):+.0f}° 인데 지도상 돌 자리 없음 → {self.kind_note}')
                if abs(math.degrees(wrap(ex['turn_to'] - pose[2]))) > float(self.p['turn_tol']):
                    return ex['turn_to']
                return None
            if here and self.p['reroute'] and not self.p['rev_exit']:   # 앞으로 갈 이웃도, 곧은 후진 길도 없음
                self.rev_note = (f'REROUTE at={here} fwd= — 앞으로 갈 이웃도 곧은 줄 후진 길도 없음 '
                                 f'(첫 방향 {math.degrees(err):+.0f}°). 사람 확인 필요')
                return None
            io.log(f'{self.label()} 첫 방향 {math.degrees(err):+.0f}° 인데 지도상 돌 자리 없음 → 돌지 않고 보냄')
            return None
        return target

    def tick(self, io, now):
        p = self.p
        if self.phase == 'clear':
            if now - self.t_phase >= 0.3:
                self.phase, self.t_phase = 'connect', now
            return RUNNING
        if self.phase == 'connect':
            self.rev_note = ''
            self.turn_to = self._replan(io)
            if self.rev_note:
                if p['charger_exit'] or p['charger_approach']:
                    io.nav_cancel()
                    io.cmd(0.0, 0.0)
                self.note = self.rev_note
                return FAIL
            if self.creep is not None:
                io.nav_cancel()
                self.phase, self.t_phase = 'creep', now
                return RUNNING
            if self.turn_to is not None:
                pose = io.pose()
                io.nav_cancel()                      # 앞 경로가 아직 살아 있으면 먼저 멈춤 (돌면서 달리지 않게)
                io.log(f'{self.label()} 먼저 제자리 회전 {math.degrees(pose[2]):.0f}° → {math.degrees(self.turn_to):.0f}°')
                self.phase, self.t_phase = 'turn', now
                return RUNNING
            self.phase, self.t_phase = 'send', now
        if self.phase == 'creep':                    # 보는 방향 그대로 천천히 앞으로 d (돌 자리까지)
            pose = io.pose()
            c = self.creep
            moved = math.dist(pose[:2], (c['x0'], c['y0'])) if pose is not None else 0.0
            v = float(p['creep_v'])
            if moved >= c['d'] or now - self.t_phase > c['d'] / v + 4.0:
                io.cmd(0.0, 0.0)
                io.log(f'{self.label()} 앞으로 {moved * 100:.1f}cm 감 → 다시 봄')
                self.creep = None
                self.phase, self.t_phase = 'connect', now
                return RUNNING
            if p['obstacle'] and hasattr(io, 'sweep_check') and pose is not None:
                why = io.sweep_check(pose[2], pose[2], p['foot'])
                if why:
                    io.cmd(0.0, 0.0)
                    if now - self.t_phase > float(p['obstacle_timeout']):
                        self.note = f'돌 자리로 앞으로 가다 막힘 — {why}'
                        return FAIL
                    return RUNNING
            io.cmd(v, 0.0)
            return RUNNING
        if self.phase == 'turn':
            pose = io.pose()
            if pose is None:
                io.cmd(0.0, 0.0)
                return RUNNING
            err = wrap(self.turn_to - pose[2])
            if abs(math.degrees(err)) <= float(p['turn_tol']):
                io.cmd(0.0, 0.0)
                self.turn_block_t = self.turn_clear_t = None
                self.phase, self.t_phase = 'settle', now
                return RUNNING
            if p['turn_guard'] and hasattr(io, 'sweep_check'):
                why = io.sweep_check(pose[2], self.turn_to, p['exit_foot'] if p['charger_approach'] else p['foot'])
                if why or self.turn_block_t is not None:
                    r = self._turn_wait(io, now, why)
                    if r is not None:
                        return r
            if now - self.t_phase > float(p['turn_timeout']):
                io.cmd(0.0, 0.0)
                self.note = f'제자리 회전 {p["turn_timeout"]:.0f}s 안에 못 함 (남은 {math.degrees(err):+.0f}°)'
                return FAIL
            w_max = float(p['turn_w'])
            w = math.copysign(max(min(w_max, 0.1), min(w_max, 1.2 * abs(err))), err)
            io.cmd(0.0, w)
            return RUNNING
        if self.phase == 'settle':
            io.cmd(0.0, 0.0)
            if now - self.t_phase < 0.5:
                return RUNNING
            if p['turn_check'] and self.checks < int(p['turn_checks']) and hasattr(io, 'heading_check'):
                self.phase = 'check'                 # t_phase = 멈춘 시각 그대로 (그 뒤 스캔을 씀)
            else:
                return self._after_turn(io, now)
        if self.phase == 'check':
            io.cmd(0.0, 0.0)
            try:
                r = io.heading_check(self.t_phase)
            except Exception as e:                   # 확인이 안 되면 고치지 않고 감
                io.log(f'{self.label()} 방향 확인 계산 실패: {e}')
                r = None
            if r == 'wait':
                if now - self.t_phase > 3.0:
                    io.log(f'{self.label()} 방향 확인: 새 라이다 스캔 없음 → 그대로 감')
                    return self._after_turn(io, now)
                return RUNNING
            if r is None:
                return self._after_turn(io, now)
            fix, info = r
            self.checks += 1
            pose = io.pose()
            if fix is None or pose is None:
                io.log(f'{self.label()} 방향 확인 {self.checks}: 맞음 ({info})')
                return self._after_turn(io, now)
            self.expect_yaw = wrap(pose[2] + fix)
            io.set_heading(self.expect_yaw)
            io.log(f'{self.label()} 방향 확인 {self.checks}: 실제는 {math.degrees(fix):+.0f}° 다름 ({info}) '
                   f'→ AMCL 방향 {math.degrees(pose[2]):.0f}° → {math.degrees(self.expect_yaw):.0f}° 로 고치고 다시 돎')
            self.note = f'방향 고침 {math.degrees(fix):+.0f}°'
            self.phase, self.t_phase = 'amcl', now
            return RUNNING
        if self.phase == 'amcl':
            io.cmd(0.0, 0.0)
            pose = io.pose()
            if (pose is not None and abs(wrap(pose[2] - self.expect_yaw)) < math.radians(4)) or now - self.t_phase > 3.0:
                self.phase, self.t_phase = 'turn', now   # AMCL 이 고친 방향으로 → 같은 목표 방향까지 남은 만큼 다시 돎
            return RUNNING
        if self.phase == 'send':
            if not hasattr(io, 'path_send'):
                self.note = 'io 에 path_send 없음'
                return FAIL
            if io.path_ready():
                if self.rev:
                    io.path_send(self.poses, str(p['rev_controller']), str(p['rev_checker']))
                    io.log(f'{self.label()} FollowPathReverse 전송 · {self.kind_note}')
                    if p['obstacle']:
                        self._watch(io)
                    self.phase, self.t_phase = 'driving', now
                    return RUNNING
                io.path_send(self.poses, str(p['controller']), str(p['checker']))
                io.log(f'{self.label()} FollowPath 전송 ' + ' → '.join(
                    [v.get('name', '?') for v in self.via[self.passed:]] + [self.name]) + f' · {self.kind_note}')
                if p['obstacle']:
                    self._watch(io)
                self.phase, self.t_phase = 'driving', now
            elif now - self.t_phase > p['server_wait']:
                self.note = 'Nav2 액션 서버(follow_path) 없음'
                return FAIL
            return RUNNING
        if self.phase == 'driving' and self.rev:
            if p['charger_approach']:
                pose = io.pose()
                if pose is not None:
                    import path_plan
                    self.prog = path_plan.progress(self.poses, pose[0], pose[1], self.prog)
                    self._skip_passed_via(io)
            if p['obstacle']:
                why = io.obstacle_check(now)
                if why:
                    io.nav_cancel()
                    io.cmd(0.0, 0.0)
                    self.block_t, self.block_why, self.phase = now, why, 'blocked'
                    io.log(f'{self.label()} 후진 중 라이다 정지: {why} → 취소하고 섬')
                    return RUNNING
            r = io.nav_result()
            if r is None:
                if now - self.t0 > p['timeout']:
                    io.nav_cancel()
                    self.note = f'시간 초과 {p["timeout"]:.0f}s (후진 호) → 취소'
                    return FAIL
                return RUNNING
            if r != 'SUCCEEDED':
                self.note = f'후진 호 → {self.rev["name"]}: Nav2 결과 {r}'
                if p['obstacle']:
                    io.obstacle_watch(None)
                return FAIL
            if p['obstacle']:
                io.obstacle_watch(None)
            ix, nm = self.rev['ix'], self.rev['name']
            if p['charger_approach']:
                pose = io.pose()
                yaw = self.goal[2]
                lateral = (abs(-(pose[0] - self.goal[0]) * math.sin(yaw)
                               + (pose[1] - self.goal[1]) * math.cos(yaw)) if pose is not None else math.inf)
                error = abs(math.degrees(wrap(pose[2] - yaw))) if pose is not None else math.inf
                if (pose is None or self.passed != len(self.via)
                        or lateral > float(p['dock_max_lat']) or error > float(p['dock_max_yaw'])
                        or math.dist(pose[:2], self.goal[:2]) > 0.06
                        or not self.fit.fits_path([pose]) or not self.exit_fit.fits_path([pose])
                        or min(self.fit.clearance([pose]), self.exit_fit.clearance([pose])) < float(p['exit_margin'])):
                    io.nav_cancel()
                    io.cmd(0.0, 0.0)
                    self.note = (f'충전소 후진 접근 인계 조건 미달 — 옆 {lateral * 100:.1f}cm 방향 {error:.1f}°'
                                 f' 경유 {self.passed}/{len(self.via)}')
                    return FAIL
            self.rev = None
            if ix >= len(self.via):
                pose = io.pose()
                self.passed = len(self.via)
                self.note = (f'후진 호로 도착 (오차 {math.dist(pose[:2], self.goal[:2]) * 100:.1f}cm)' if pose else '후진 호로 도착')
                return DONE
            self.passed = ix + 1
            io.log(f'{self.label()} 후진으로 {nm} 도착 → 남은 경로')
            self.phase, self.t_phase = 'connect', now
            return RUNNING
        if self.phase == 'driving':
            pose = io.pose()
            if pose is not None and self.poses:
                import path_plan
                self.prog = path_plan.progress(self.poses, pose[0], pose[1], self.prog)
                self._skip_passed_via(io)
                if self._past_end(pose):
                    io.nav_cancel()
                    if p['obstacle']:
                        io.obstacle_watch(None)
                    self.passed = len(self.via)
                    self.note = f'경로 끝을 살짝 지나 도착으로 봄 ({math.dist(pose[:2], self.goal[:2]) * 100:.1f}cm)'
                    return DONE
        r = NavSeg.tick(self, io, now)
        if r == DONE and not self.note.startswith('경로'):
            pose = io.pose()
            if pose:
                self.note = f'도착 오차 {math.dist(pose[:2], self.goal[:2]) * 100:.1f}cm · {self.kind_note}'
        return r

    def _turn_wait(self, io, now, why):
        """제자리 회전 자리가 막힘 → 서서 기다림 (12-16 jiu). 반환 None = 비었으니 마저 돎, 아니면 RUNNING · FAIL"""
        if why:
            io.cmd(0.0, 0.0)
            self.turn_clear_t = None
            if self.turn_block_t is None:
                self.turn_block_t = now
                io.log(f'{self.label()} 제자리 회전 중 라이다 정지: {why} → 섬')
            self.block_why = why
            if now - self.turn_block_t > float(self.p['obstacle_timeout']):
                self.note = f'제자리 회전 자리가 {now - self.turn_block_t:.0f}s 막힘 — {why}'
                self.turn_block_t = None
                return FAIL
            return RUNNING
        if self.turn_clear_t is None:
            self.turn_clear_t = now
        if now - self.turn_clear_t < 0.8:
            io.cmd(0.0, 0.0)
            return RUNNING
        waited = now - self.turn_block_t
        self.t_phase += waited                       # 기다린 시간은 회전 시간 · 전체 시간에서 뺌
        self.t0 += waited
        io.log(f'{self.label()} 회전 자리 비었음 ({waited:.1f}s 섬) → 마저 돎')
        self.turn_block_t = self.turn_clear_t = None
        return None

    def _after_turn(self, io, now):
        if self.p['charger_approach']:
            self.turn_to = self._replan(io)
            if self.rev_note:
                io.nav_cancel()
                io.cmd(0.0, 0.0)
                self.note = self.rev_note
                return FAIL
            self.phase, self.t_phase = ('turn' if self.turn_to is not None else 'send'), now
            return RUNNING
        if self.rev is not None:                     # 후진 호 앞 작은 회전을 마침 → 다시 찾지 않고 (반대쪽으로 또 돌게 됨) 지금 자리에서 호만 다시
            import path_plan
            pose = io.pose()
            ex = path_plan.plan_exit(pose, self.rev['goal_xy'], self.fit, max_turn_deg=0) if pose is not None else None
            if ex is not None:
                self.poses = self.rev['path'] = ex['path']
            self.turn_to, self.phase, self.t_phase = None, 'send', now
            return RUNNING
        self.turn_to = self._replan(io)              # 돈 뒤 다시 (아직 많이 틀리면 한 번 더 돎)
        self.phase, self.t_phase = ('turn', now) if self.turn_to is not None else ('send', now)
        return RUNNING

    def _tick_blocked(self, io, now):
        why = self.block_why or ''
        if self.rev:                                  # 후진 중에는 비켜 가지 않고 기다리기만
            io.cmd(0.0, 0.0)
            if io.obstacle_clear(now):
                return self._resume(io, now, f'장애물 없어짐 ({now - self.block_t:.1f}s 섬)')
            if now - self.block_t > float(self.p['obstacle_timeout']):
                io.obstacle_watch(None)
                self.note = f'후진 중 라이다 정지 {now - self.block_t:.0f}s — {why}'
                return FAIL
            return RUNNING
        if (('경로상의 위치 미확인' in why or '지도 위치 급변' in why) and float(self.p['track_giveup']) > 0
                and now - self.block_t > float(self.p['track_giveup'])):
            io.cmd(0.0, 0.0)
            io.obstacle_watch(None)
            self.note = f'경로 위치를 {now - self.block_t:.0f}s 못 찾음 — {why}'
            return FAIL
        return NavSeg._tick_blocked(self, io, now)

    def _past_end(self, pose):
        """경로 마지막 구간 방향으로 끝을 3cm 넘게 지났고 end_tol 안 (041 PATH_END_OVERSHOOT)"""
        if len(self.poses) < 2 or self.prog < len(self.poses) - 3:
            return False
        (x0, y0, _), (x1, y1, _) = self.poses[-2], self.poses[-1]
        L = math.hypot(x1 - x0, y1 - y0) or 1.0
        ahead = ((pose[0] - x1) * (x1 - x0) + (pose[1] - y1) * (y1 - y0)) / L
        return ahead > 0.03 and math.dist(pose[:2], (x1, y1)) <= float(self.p['end_tol'])

    def _next_target(self):
        return self.goal

    def _avoid_ref(self, io):
        """path: 기준선 = 보낸 경로의 남은 부분 (막힌 자리 조금 뒤부터)"""
        if not self.poses or self.rev:
            return NavSeg._avoid_ref(self, io)
        return list(self.poses[max(0, self.prog - 5):])

    def _watch(self, io):
        """감시 경로 = 보낸 경로의 남은 부분 (FollowPath 는 /plan 을 안 냄)"""
        if self.rev:
            io.obstacle_watch(self.goal, path=self.poses, reverse=True)
        else:
            io.obstacle_watch(self.goal, path=self.poses[self.prog:] or None)

    def _left(self, io):
        import path_plan
        pose = io.pose()
        if pose is None:
            return None
        if self.poses:
            return math.dist(pose[:2], self.poses[min(self.prog, len(self.poses) - 1)][:2]) + path_plan.length(self.poses, self.prog)
        return NavSeg._left(self, io)

    def _skip_passed_via(self, io):
        """경유 노드 = 보낸 경로에서 그 노드와 가장 가까운 점 (모퉁이면 호 가운데). 로봇이 그 점까지 오면 지남"""
        while self.passed < len(self.via) and self.passed - self.via_base < len(self.via_idx):
            if self.prog < self.via_idx[self.passed - self.via_base]:
                break
            if self.p['charger_approach']:
                pose, waypoint = io.pose(), self.via[self.passed]
                if pose is None or math.dist(pose[:2], (waypoint['x'], waypoint['y'])) > float(self.p['near_node']):
                    break
            self.passed += 1

    def _resume(self, io, now, why):
        self.t0 += now - self.block_t
        self.block_t, self.retried = None, False
        self.p['moving'] = False                       # 섰다가 다시 가는 것 → 필요하면 제자리 회전
        side = getattr(self, 'av_side', None) if self.avoid_seg is not None else None
        self.av_side = None
        self.av_merge = dict(lat=side, ref=list(self.av_ref)) if (side is not None and getattr(self, 'av_ref', None)) else None
        pose = io.pose()
        if pose is not None and self.poses:
            import path_plan
            self.prog = path_plan.progress(self.poses, pose[0], pose[1], self.prog)
            self._skip_passed_via(io)
        io.log(f'{self.label()} {why} → 남은 경로 다시 만들어 보냄')
        self.avoid_seg = None
        io.clear_costmaps()
        self.phase, self.t_phase = 'clear', now
        return RUNNING

    def abort(self, io):
        if getattr(self, 'phase', '') in ('turn', 'settle', 'check', 'amcl'):
            io.cmd(0.0, 0.0)
        NavSeg.abort(self, io)


class AlignSeg(Segment):
    """제자리 회전으로 map 기준 yaw 맞추기. 단위: yaw·tol 은 도, k 는 rad/s per rad."""
    kind = 'align'
    # either (12-11): yaw 또는 반대 방향(+180°) 중 지금 방향에 가까운 쪽으로 (좁은 통로에서 '통로 방향'으로만 바로 세울 때)
    DEFAULTS = dict(yaw=REQ, tol=3.0, settle=0.3, k=1.5, max_w=0.5, min_w=0.15, timeout=15.0, either=False,
                    max_turn=None, room=None)
    # max_turn (12-11): 돌아야 할 각도가 이보다 크면 돌지 않고 FAIL (벽 옆이라 꼬리가 닿는 곳, 예: 충전 칸 앞 CA2~CA4 ±10°)
    # room (12-14): 지도 장애물 점으로 돌 자리를 직접 확인 (있으면 max_turn 대신).
    #   dict(pts=[[x, y], …] 지도 장애물 (m), fp=[앞, 뒤, 반폭] (m, base 기준), margin=0.015, steps=[0.05, …] 앞으로 뺄 거리, speed=0.05)
    #   제자리에서 도는 동안 몸이 장애물에서 margin 넘게 떨어져 있으면 그냥 돎. 아니면 지금 방향으로 steps 만큼 앞으로 나가
    #   (가는 길 · 거기서 도는 동안 모두 margin 넘게) 돎. 어디서도 안 되면 움직이지 않고 FAIL
    #   12-14 mate2 C2: Nav2 가 CA2 에 15° 틀어져 섬 (Nav2 허용 26°) → 10° 한도로 FAIL, FM 재전송 30번 넘게

    def start(self, io, now):
        super().start(io, now)
        self.target = math.radians(float(self.p['yaw']))
        pose = io.pose()
        if self.p['either']:
            if pose is not None and abs(wrap(self.target - pose[2])) > math.pi / 2:
                self.target = wrap(self.target + math.pi)
        self.too_far = None
        self.esc, self.esc_from, self.room_note = 0.0, None, ''
        rm = self.p['room']
        if rm and pose is not None:
            self.plan_room(pose, rm)
        elif self.p['max_turn'] is not None and pose is not None:
            e = math.degrees(wrap(self.target - pose[2]))
            if abs(e) > float(self.p['max_turn']):
                self.too_far = e
        self.settle_t = None
        self.no_pose_t = None
        self.phase = 'escape' if self.esc > 0 else 'turn'

    @staticmethod
    def clearance(pts, x, y, th, fp):
        """몸(base 기준 앞 fp[0], 뒤 fp[1](음수), 반폭 fp[2]) 과 장애물 점들 사이 가장 짧은 거리 (m, 겹치면 음수)"""
        c, s = math.cos(th), math.sin(th)
        f, r, w = fp
        best = 9.0
        for px, py in pts:
            dx, dy = px - x, py - y
            bx, by = c * dx + s * dy, -s * dx + c * dy
            ex = max(r - bx, bx - f, 0.0)
            ey = max(abs(by) - w, 0.0)
            d = math.hypot(ex, ey) if (ex > 0 or ey > 0) else -1.0
            if d < best:
                best = d
        return best

    def sweep(self, pts, x, y, th0, th1, fp):
        n = max(2, int(abs(wrap(th1 - th0)) / math.radians(1.0)) + 2)
        return min(self.clearance(pts, x, y, th0 + wrap(th1 - th0) * k / (n - 1), fp) for k in range(n))

    def plan_room(self, pose, rm):
        x, y, th = pose
        fp = [float(v) for v in rm.get('fp', (0.04, -0.17, 0.056))]
        mg = float(rm.get('margin', 0.015))
        pts = [(float(a), float(b)) for a, b in rm['pts'] if math.hypot(a - x, b - y) < 0.6]
        e = math.degrees(wrap(self.target - th))
        c0 = self.sweep(pts, x, y, th, self.target, fp)
        if c0 >= mg:
            self.room_note = f'제자리 {e:+.0f}° (여유 {c0 * 100:.1f}cm)'
            return
        cs = self.clearance(pts, x, y, th, fp)              # 지금 자리 (Nav2 가 세운 곳) 여유
        if cs < 0:
            self.too_far = e
            self.room_note = '지도상 몸이 이미 벽에 겹침 → 움직이지 않음 (AMCL 위치 확인)'
            return
        need = min(mg, cs) - 0.002                          # 가는 길: margin 또는 지금보다 나빠지지만 않으면
        for d in rm.get('steps', (0.05, 0.10, 0.15, 0.20)):
            d = float(d)
            k = max(2, int(d / 0.01) + 1)
            path = min(self.clearance(pts, x + math.cos(th) * d * i / (k - 1), y + math.sin(th) * d * i / (k - 1), th, fp)
                       for i in range(1, k))
            if path < need:
                break                                       # 더 가면 더 막힘
            c = self.sweep(pts, x + math.cos(th) * d, y + math.sin(th) * d, th, self.target, fp)
            if c >= mg:
                self.esc, self.esc_from = d, (x, y)
                self.room_note = f'제자리는 여유 {c0 * 100:.1f}cm → 앞으로 {d * 100:.0f}cm 가서 {e:+.0f}° (여유 {c * 100:.1f}cm)'
                return
        self.too_far = e
        self.room_note = f'돌 자리 없음: 제자리 여유 {c0 * 100:.1f}cm, 앞으로 빼도 {mg * 100:.1f}cm 못 넘음'

    def tick(self, io, now):
        p = self.p
        if self.too_far is not None:
            io.cmd(0.0, 0.0)
            self.note = (f'돌 각도 {self.too_far:+.0f}° — {self.room_note}' if self.room_note else
                         f'돌 각도 {self.too_far:+.0f}° > 허용 {float(p["max_turn"]):.0f}° (벽 옆이라 제자리 회전 안 함)')
            return FAIL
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
        if self.phase == 'escape':
            gone = math.hypot(pose[0] - self.esc_from[0], pose[1] - self.esc_from[1])
            if gone < self.esc:
                io.cmd(float((p['room'] or {}).get('speed', 0.05)), 0.0)
                return RUNNING
            io.cmd(0.0, 0.0)
            self.phase = 'turn'
        err = wrap(self.target - pose[2])
        if abs(err) <= math.radians(p['tol']):
            io.cmd(0.0, 0.0)
            self.settle_t = self.settle_t or now
            if now - self.settle_t >= p['settle']:
                self.note = f'yaw 오차 {math.degrees(err):+.1f}°' + (f' · {self.room_note}' if self.room_note else '')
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
        if mode == 'DONE':          # 12-16 --avoid-planner: 장애물 지나 가운데로 옴 (노드가 스스로 섬)
            return self._finish(io, now, DONE, '비켜 가기 끝 (비전 노드 DONE)')
        if mode == 'LIMIT':
            return self._finish(io, now, FAIL, '비켜 가기 최대 거리 (비전 노드 LIMIT, --avoid-max-m)')
        if mode not in ('DRIVING', 'STALE', 'WAITING') and elapsed > p['start_grace']:   # WAITING: 025 빈틈 기다림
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
        if fresh and mode not in ('DRIVING', 'WAITING'):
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
    장애물 검사 없음 → 짧은 거리(최대 0.5m)만.

    to (12-11): [x, y] 를 주면 앞/뒤를 지금 방향에서 정함 (그 점이 앞이면 직진, 뒤면 후진).
      dist 없으면 그 점까지(지금 방향 줄 위로 투영한 거리), dist 있으면 |dist| 만큼(그 점을 넘지 않게)
      max_dist: (dist 없을 때) 그 점이 이보다 멀면 FAIL. max_lat: 그 점이 방향 줄에서 옆으로 이보다 멀면 FAIL (곧게 못 들어감)
      yaw · max_yaw: 지금 방향이 yaw(도)에서 max_yaw 보다 틀어져 있으면 FAIL (충전 칸 후진 등)
    """
    kind = 'drive'
    DEFAULTS = dict(dist=None, to=None, max_dist=0.5, max_lat=None, yaw=None, max_yaw=None,
                    speed=0.05, tol=0.01, k_head=1.5, timeout=10.0)

    def start(self, io, now):
        super().start(io, now)
        self.p0 = None
        self.no_pose_t = None
        self.phase = 'drive'
        self.dist = None if self.p['dist'] is None else float(self.p['dist'])

    def _plan_to(self, pose):
        """to 가 있을 때 처음 위치에서 갈 거리를 정함. 반환: 실패 이유 또는 None"""
        p = self.p
        x0, y0, yaw0 = pose
        if p['yaw'] is not None and p['max_yaw'] is not None:
            e = math.degrees(wrap(math.radians(float(p['yaw'])) - yaw0))
            if abs(e) > float(p['max_yaw']):
                return f'방향 {math.degrees(yaw0):.0f}° 가 {float(p["yaw"]):.0f}° 에서 {e:+.0f}° 틀어짐 (허용 {float(p["max_yaw"]):.0f}°)'
        if p['to'] is None:
            return None
        dx, dy = float(p['to'][0]) - x0, float(p['to'][1]) - y0
        along = dx * math.cos(yaw0) + dy * math.sin(yaw0)
        lat = -dx * math.sin(yaw0) + dy * math.cos(yaw0)
        self.lat = lat
        if p['max_lat'] is not None and abs(lat) > float(p['max_lat']):
            return f'목표점이 옆으로 {lat * 100:+.1f}cm (허용 {float(p["max_lat"]) * 100:.0f}cm)'
        if self.dist is None and abs(along) > float(p['max_dist']):     # dist 를 주면 |dist| 만 감 (방향만 to 로)
            return f'목표점까지 {along * 100:+.1f}cm > 최대 {float(p["max_dist"]) * 100:.0f}cm'
        self.dist = along if self.dist is None else math.copysign(min(abs(self.dist), abs(along)), along)
        return None

    def tick(self, io, now):
        p = self.p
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
            why = self._plan_to(pose)
            if why:
                io.cmd(0.0, 0.0)
                self.note = why
                return FAIL
            if abs(self.dist) <= p['tol']:
                io.cmd(0.0, 0.0)
                self.note = f'이미 목표점 ({self.dist * 100:+.1f}cm)'
                return DONE
        dist = self.dist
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


class LineSeg(Segment):
    """줄 따라가기 (12-11, 충전 칸). 줄 = 점 (x, y) 를 지나고 방향 yaw(도) — 로봇은 yaw 를 보고 섬.
    s = 점에서 줄 방향으로 잰 위치 (m, + = 로봇이 보는 쪽), e = 줄에서 옆으로 벗어난 거리 (+ = 왼쪽).
    to_s 까지 직진(to_s > 지금 s) 또는 후진하며, 방향을 줄에서 atan(k_lat·e) 만큼(최대 max_ang°) 틀어 e 를 0 으로.
    곧게 후진(drive)은 Nav2 가 남긴 좌우 오차(≤4cm)를 칸 안까지 그대로 가져감 → 이것으로 바꿈.
    시작 때 |e| > max_lat 또는 방향이 max_yaw° 넘게 틀어졌으면 움직이지 않고 FAIL. 끝 note = 좌우 · 방향 오차"""
    kind = 'line'
    DEFAULTS = dict(x=REQ, y=REQ, yaw=REQ, to_s=REQ, k_lat=12.0, max_ang=6.0, k_head=2.0, max_w=0.3,
                    speed=0.04, tol=0.005, max_lat=0.05, max_yaw=10.0, timeout=20.0)

    def start(self, io, now):
        super().start(io, now)
        a = math.radians(float(self.p['yaw']))
        self.u = (math.cos(a), math.sin(a))
        self.a = a
        self.dir = None
        self.no_pose_t = None
        self.phase = 'line'

    def se(self, pose):
        dx, dy = pose[0] - float(self.p['x']), pose[1] - float(self.p['y'])
        return dx * self.u[0] + dy * self.u[1], -dx * self.u[1] + dy * self.u[0]

    def tick(self, io, now):
        p = self.p
        pose = io.pose()
        if pose is None:
            io.cmd(0.0, 0.0)
            self.no_pose_t = self.no_pose_t or now
            if now - self.no_pose_t > 1.0:
                self.note = 'TF(map→base) 없음'
                return FAIL
            return RUNNING
        self.no_pose_t = None
        s, e = self.se(pose)
        d = wrap(pose[2] - self.a)                       # 줄 방향에서 틀어진 각 (+ = 왼쪽으로)
        rest = float(p['to_s']) - s
        if self.dir is None:
            if abs(e) > float(p['max_lat']):
                io.cmd(0.0, 0.0)
                self.note = f'줄에서 옆으로 {e * 100:+.1f}cm (허용 {float(p["max_lat"]) * 100:.0f}cm)'
                return FAIL
            if abs(math.degrees(d)) > float(p['max_yaw']):
                io.cmd(0.0, 0.0)
                self.note = f'방향이 줄에서 {math.degrees(d):+.0f}° 틀어짐 (허용 {float(p["max_yaw"]):.0f}°)'
                return FAIL
            if abs(rest) <= p['tol']:
                io.cmd(0.0, 0.0)
                self.note = f'이미 그 자리 · 좌우 {e * 100:+.1f}cm, 방향 {math.degrees(d):+.1f}°'
                return DONE
            self.dir = 1.0 if rest > 0 else -1.0
            self.e0 = e
        if rest * self.dir <= p['tol']:
            io.cmd(0.0, 0.0)
            self.note = f'좌우 {self.e0 * 100:+.1f} → {e * 100:+.1f}cm, 방향 {math.degrees(d):+.1f}°'
            return DONE
        if now - self.t0 > p['timeout']:
            io.cmd(0.0, 0.0)
            self.note = f'시간 초과 (남은 {rest * 100:+.1f}cm, 좌우 {e * 100:+.1f}cm)'
            return FAIL
        # 옆 속도 = v·sin(d) → e 를 줄이려면 d = -sign(v)·atan(k·e)
        lim = math.radians(float(p['max_ang']))
        want = max(-lim, min(lim, -self.dir * math.atan(float(p['k_lat']) * e)))
        w = max(-p['max_w'], min(p['max_w'], p['k_head'] * wrap(want - d)))
        v = self.dir * min(float(p['speed']), max(0.015, abs(rest) * 1.5))
        io.cmd(v, w)
        return RUNNING

    def abort(self, io):
        io.cmd(0.0, 0.0)


def dock_status_bay(text):
    """'/dock/status' 의 bay=… (지정 칸 도킹 노드만 보냄, 없으면 None, 이름을 아직 못 받았으면 '-')"""
    if not text:
        return None
    for p in text.partition('|')[0].split():
        if p.startswith('bay='):
            return p[4:]
    return None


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
    시작할 때 /dock/status 의 req 번호를 기억 → 하트비트(True) → req 가 올라가면 그 요청의 DONE/FAIL 을 기다림
    bay (12-09): 지정 칸 이름. /dock/bay 로 보내고, 도킹 노드 상태에 bay=<이름> 이 보인 뒤에 요청 (다른 칸 위치로 시작하지 않게)"""
    kind = 'dock'
    DEFAULTS = dict(target=None, bay=None, timeout=90.0, status_timeout=1.5, start_wait=2.0, topic='dock', aligned_only=False)
    # topic (12-14): 어느 도킹 노드에 (dock = 칸 도킹 dock.py --target bay, cdock = 충전 V dock.py --target park --topic cdock)
    # WAIT = 요청 후 대상 찾는 중(최대 1초). TURN90·SLIDE·SHIFT = 복도 모드(--corridor) 상태 (12-09 추가: 빠져 있어 '상태 이상' FAIL 이었음)
    # LANE_T1·LANE_GO·LANE_T2 = 칸에서 비켜서기 (12-11 dock.py 추가. 빠져 있어 mate5 2-2 에서 '상태 이상: LANE_T1' → 중지 요청 FAIL)
    # OUT = 칸에서 나오기 (12-11, bay '<칸>@out')
    RUNNING_STATES = ('WAIT', 'APPROACH', 'ROTATE', 'FINAL', 'BACKOFF', 'TURN90', 'SLIDE', 'SHIFT',
                      'LANE_T1', 'LANE_GO', 'LANE_T2', 'OUT')

    def start(self, io, now):
        super().start(io, now)
        self.req0 = None
        self.req_seen_t = None
        self.phase = 'wait_node'
        self.last = ''
        self._call(io, 'dock_enable', False)   # 이전 하트비트 상태 초기화 (도킹 노드는 False 를 받아야 다음 True 를 새 요청으로 받음)

    def _call(self, io, name, *a):
        tp = self.p['topic']
        return getattr(io, name)(*a) if tp == 'dock' else getattr(io, name)(*a, topic=tp)

    def _end(self, io, result, note):
        for _ in range(3):
            self._call(io, 'dock_enable', False)
        self.note = note
        return result

    def tick(self, io, now):
        p = self.p
        text, age = self._call(io, 'dock_status')
        state, req, msg = parse_dock_status(text)
        fresh = text is not None and age <= p['status_timeout']
        if self.phase == 'wait_node':                      # 요청 전 req 번호 읽기
            if fresh and req is not None:
                self.req0 = req
                if p['bay']:
                    self.phase, self.t_phase = 'bay', now
                    self._call(io, 'dock_bay', str(p['bay']))
                    io.log(f'{self.label()} 칸 {p["bay"]} 알림 (현재 req={req})')
                else:
                    self.phase, self.t_phase = 'request', now
                    io.log(f'{self.label()} 도킹 요청 (현재 req={req})')
            elif now - self.t0 > p['status_timeout']:
                return self._end(io, FAIL, f'도킹 노드 상태(/{p["topic"]}/status) 없음 — dock.py --remote 실행 중인지 확인')
            return RUNNING
        if p['bay']:
            self._call(io, 'dock_bay', str(p['bay']))      # 칸 이름은 계속 (노드가 늦게 켜져도)
        if self.phase == 'bay':                            # 도킹 노드가 그 칸으로 바꿨는지 상태로 확인한 뒤 요청
            b = dock_status_bay(text) if fresh else None
            if b == str(p['bay']):
                self.phase, self.t_phase = 'request', now
                io.log(f'{self.label()} 도킹 요청 (칸 {b})')
            elif now - self.t_phase > p['start_wait']:
                why = ('도킹 노드가 칸 이름을 안 보냄 — dock.py --remote --target bay 인지 확인' if b is None
                       else f'도킹 노드의 bays.yaml 에 {p["bay"]} 없음' if b == '!' + str(p['bay'])
                       else f'도킹 노드 칸이 {b} (요청 {p["bay"]}) — 도킹 중이라 못 바꿈')
                return self._end(io, FAIL, why)
            return RUNNING
        self._call(io, 'dock_enable', True)               # 하트비트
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
        if p['bay'] and dock_status_bay(text) != str(p['bay']):
            return self._end(io, FAIL, f'도킹 노드가 다른 칸({dock_status_bay(text)})으로 도킹 중 — 중지')
        self.phase = 'docking'
        self.t_phase = now
        self.last = text
        if state == 'DONE':
            return self._end(io, DONE, msg or 'DONE')
        if state == 'FAIL':
            return self._end(io, FAIL, f'도킹 FAIL: {msg}')
        if p['aligned_only'] and state not in ('WAIT', 'APPROACH', 'FINAL'):
            io.cmd(0.0, 0.0)
            return self._end(io, FAIL, f'정렬된 충전소 인계에서 금지된 동작: {state}')
        if state not in self.RUNNING_STATES:
            return self._end(io, FAIL, f'도킹 노드 상태 이상: {state}')
        return RUNNING

    def abort(self, io):
        for _ in range(3):
            self._call(io, 'dock_enable', False)
        io.cmd(0.0, 0.0)


class WaitSeg(Segment):
    kind = 'wait'
    DEFAULTS = dict(sec=REQ)

    def tick(self, io, now):
        return DONE if now - self.t0 >= float(self.p['sec']) else RUNNING


SEGMENT_TYPES = {c.kind: c for c in (NavSeg, PathSeg, AlignSeg, VisionSeg, DriveSeg, LineSeg, DockSeg, WaitSeg)}

# 지정 칸 도킹 묶음 (12-09). stage = 칸 입구 가운데 → 로봇 중심(base_footprint) 거리 [m] (0.20 = 통로(약 38cm) 가운데)
#   heading: along (기본) = 통로를 따라 들어온 방향 그대로 칸 정면에 섬 → 도킹 노드가 감시하며 90° 돌아 후진
#            out = 칸을 등진 방향으로 섬 (Nav2 가 통로 안에서 돌아야 함 — 12-09 실물 run 13: 38cm 통로에서 돌다
#                  'collision ahead' → 'Start occupied' 로 ABORTED)
BAY_DEFAULTS = dict(bay=REQ, stage=0.20, heading='along', align=False, nav_timeout=120.0, dock_timeout=120.0)


def load_bays(path):
    """bays.yaml → {이름: (입구 x, 입구 y, 열린 방향 rad)}"""
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    return {str(k): (float(v['entry'][0]), float(v['entry'][1]), float(v['open_yaw']))
            for k, v in (data.get('bays') or {}).items()}


def bay_stage(bays, name, stage):
    """칸 앞 Nav2 목표 (x, y, yaw 도): 입구 가운데에서 열린 방향으로 stage, 로봇 앞이 열린 방향"""
    ex, ey, oy = bays[name]
    return ex + stage * math.cos(oy), ey + stage * math.sin(oy), math.degrees(oy)


def expand_bays(raw_list, bays):
    """type: bay 구간 → nav(칸 앞) [+ align] + dock(bay). 다른 구간은 그대로"""
    out = []
    for i, raw in enumerate(raw_list):
        raw = dict(raw)
        if raw.get('type') != 'bay':
            out.append(raw)
            continue
        raw.pop('type')
        name = raw.pop('name', None)
        unknown = set(raw) - set(BAY_DEFAULTS)
        if unknown:
            raise ValueError(f'{i + 1}번 구간(bay): 모르는 항목 {sorted(unknown)} — 가능한 항목 {sorted(BAY_DEFAULTS)}')
        spec = {k: raw.get(k, v) for k, v in BAY_DEFAULTS.items()}
        if spec['bay'] is REQ:
            raise ValueError(f'{i + 1}번 구간(bay): bay 가 필요함 (예: S11)')
        b = str(spec['bay'])
        if bays is None:
            raise ValueError(f'{i + 1}번 구간(bay): 경로 파일 맨 위에 bays: <bays.yaml 경로> 가 필요함')
        if b not in bays:
            raise ValueError(f'{i + 1}번 구간(bay): {b} 가 bays.yaml 에 없음 (있는 칸: {", ".join(bays)})')
        x, y, yaw = bay_stage(bays, b, float(spec['stage']))
        nm = name or b
        if spec['heading'] not in ('along', 'out'):
            raise ValueError(f'{i + 1}번 구간(bay): heading 은 along 또는 out')
        if spec['heading'] == 'along':
            out.append(dict(type='nav', name=f'{nm} 앞', x=round(x, 4), y=round(y, 4), axis=round(yaw + 90.0, 2),
                            timeout=spec['nav_timeout']))
            if spec['align']:
                raise ValueError(f'{i + 1}번 구간(bay): align 은 heading: out 일 때만')
        else:
            out.append(dict(type='nav', name=f'{nm} 앞', x=round(x, 4), y=round(y, 4), yaw=round(yaw, 2),
                            timeout=spec['nav_timeout']))
            if spec['align']:
                out.append(dict(type='align', name=f'{nm} 정렬', yaw=round(yaw, 2)))
        out.append(dict(type='dock', name=f'{nm} 도킹', target=b, bay=b, timeout=spec['dock_timeout']))
    return out


def build_segments(raw_list, bays=None):
    """경로 파일의 segments 목록 → Segment 객체 목록. 오타·빠진 값은 여기서 바로 에러.
    bays: load_bays() 결과 (type: bay 구간을 펼칠 때, dock 구간 bay 이름 검사)"""
    if not raw_list:
        raise ValueError('segments 가 비어 있음')
    raw_list = expand_bays(raw_list, bays)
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
        if kind == 'drive':
            if spec['dist'] is None and spec['to'] is None:
                raise ValueError(f'{i + 1}번 구간(drive): dist 또는 to 가 필요함')
            if spec['dist'] is not None and not 0 < abs(float(spec['dist'])) <= 0.5:
                raise ValueError(f'{i + 1}번 구간(drive): dist 는 0 이 아니고 ±0.5m 이내 (장애물 검사 없음)')
            if spec['to'] is not None and len(spec['to']) != 2:
                raise ValueError(f'{i + 1}번 구간(drive): to 는 [x, y]')
            if not 0 < float(spec['max_dist']) <= 0.5:
                raise ValueError(f'{i + 1}번 구간(drive): max_dist 는 0~0.5m')
        if kind == 'nav' and not spec['yaw_keep'] and (spec['yaw'] is None) == (spec['axis'] is None):
            raise ValueError(f'{i + 1}번 구간(nav): yaw 또는 axis 중 하나가 필요함')
        if kind == 'nav' and spec['via']:
            if not spec['through']:
                raise ValueError(f'{i + 1}번 구간(nav): via 는 through: true 일 때만')
            for v in spec['via']:
                if not isinstance(v, dict) or any(k not in v for k in ('x', 'y', 'yaw')):
                    raise ValueError(f'{i + 1}번 구간(nav): via 항목은 {{name, x, y, yaw}}')
        if kind == 'nav' and spec['through'] and (spec['yaw'] is None or spec['axis'] is not None or spec['yaw_keep']
                                                  or float(spec['skip_within']) > 0):
            raise ValueError(f'{i + 1}번 구간(nav): through 는 yaw 를 준 보통 목표만 (axis · yaw_keep · skip_within 안 됨)')
        if kind == 'vision' and spec['exit'] is not None and len(spec['exit']) != 2:
            raise ValueError(f'{i + 1}번 구간(vision): exit 은 [x, y]')
        if (kind == 'dock' and spec['bay'] is not None and bays is not None
                and str(spec['bay']).partition('@')[0] not in bays):            # '<칸>@out' = 나오기 (12-11)
            raise ValueError(f'{i + 1}번 구간(dock): bay {spec["bay"]} 가 bays.yaml 에 없음')
        spec['name'] = name
        out.append(cls(spec, i))
    return out


def load_route(path):
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    frames = data.get('frames') or {}
    frames = dict(map=frames.get('map', 'map'), base=frames.get('base', 'base_footprint'))
    bays = None
    if data.get('bays'):
        # bays: 칸 좌표 파일 (경로 파일 기준 상대 경로 가능, 예: ../dock/bays.yaml)
        bp = os.path.join(os.path.dirname(os.path.abspath(path)), os.path.expanduser(str(data['bays'])))
        if not os.path.exists(bp):
            raise ValueError(f'bays 파일 없음: {bp}')
        bays = load_bays(bp)
    return frames, build_segments(data.get('segments'), bays)


def describe(seg):
    p = seg.p
    if seg.kind == 'nav':
        if p.get('axis') is not None:
            return f'Nav2 → ({p["x"]:.2f}, {p["y"]:.2f}) 통로 방향 {p["axis"]:.0f}° 또는 반대 (들어오는 쪽)'
        if p.get('yaw_keep'):
            sk = f', {float(p["skip_within"]) * 100:.0f}cm 안이면 생략' if p.get('skip_within') else ''
            return f'Nav2 → ({p["x"]:.2f}, {p["y"]:.2f}) 지금 방향 그대로{sk}'
        if p.get('via'):
            vs = ' → '.join(f'{v.get("name", "?")}({float(v["x"]):.2f}, {float(v["y"]):.2f})' for v in p['via'])
            return f'Nav2 지나가기 {vs} → ({p["x"]:.2f}, {p["y"]:.2f}) yaw {p["yaw"]:.0f}° 에 섬'
        return f'Nav2{" (through)" if p.get("through") else ""} → ({p["x"]:.2f}, {p["y"]:.2f}) yaw {p["yaw"]:.0f}°'
    if seg.kind == 'align':
        lim = f', {float(p["max_turn"]):.0f}° 넘게 틀어졌으면 FAIL' if p.get('max_turn') is not None else ''
        return f'제자리 회전 → yaw {p["yaw"]:.0f}° (±{p["tol"]:.0f}°{lim})'
    if seg.kind == 'vision':
        ex = p['exit']
        return (f'비전 주행 → exit ({ex[0]:.2f}, {ex[1]:.2f}) ±{p["exit_radius"] * 100:.0f}cm' if ex
                else '비전 주행 → NO_PATH 까지') + f', 최대 {p["timeout"]:.0f}s'
    if seg.kind == 'drive':
        if p.get('to') is not None:
            how = f'최대 {abs(float(p["dist"])) * 100:.0f}cm' if p['dist'] is not None else '그 점까지'
            return f'방향 유지 직진/후진 → ({float(p["to"][0]):.2f}, {float(p["to"][1]):.2f}) 쪽 {how}'
        return f'{"직진" if float(p["dist"]) > 0 else "후진"} {abs(float(p["dist"])) * 100:.0f}cm (방향 유지)'
    if seg.kind == 'line':
        return (f'줄 따라 → 줄 위치 {float(p["to_s"]) * 100:+.1f}cm '
                f'(줄 ({float(p["x"]):.3f}, {float(p["y"]):.3f}) 방향 {float(p["yaw"]):.0f}°, 좌우 바로잡기 최대 {float(p["max_ang"]):.0f}°)')
    if seg.kind == 'dock':
        return (f'도킹{" " + str(p["target"]) if p["target"] else ""}{" (칸 " + str(p["bay"]) + ")" if p["bay"] else ""}'
                f' (dock.py --remote), 최대 {p["timeout"]:.0f}s')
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
