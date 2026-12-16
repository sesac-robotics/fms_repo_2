"""026: 운전팀 도킹 노드(dock.py --remote)를 관제에서 부르는 약속.

운전팀 오케스트레이터의 DockSeg(driving_backup ba56def, operator/orch_core.py)와 같은 순서로 주고받는다.
035: main d60d840 의 DockSeg(farmmate_mission/core/orch_core.py) · dock.py 와 다시 맞춤 (12-16, 상태 이름 · 토픽 약속 같음).

  /<ns>/<topic>/status (String)  "<상태> req=<번호> run=<번호> bay=<칸> ... | <메시지>"  도킹 노드가 10Hz 로 보냄
  /<ns>/<topic>/bay    (String)  칸 이름. '1-1' = 들어가기, '1-1@out:<지도 방향°>' = 나와서 그 방향을 보고 섬
  /<ns>/<topic>/enable (Bool)    True 를 계속 보내는 동안만 도킹. 1초 끊기면 도킹 노드가 멈춤(FAIL)

topic: dock = 선반 칸 (dock.py --target bay), cdock = 충전 V (dock.py --target park --topic cdock)
순서: status 의 req 번호를 기억 → (칸이면) bay 를 보내고 status 에 그 칸이 보일 때까지 → enable True 계속
      → req 가 올라간 뒤 DONE / FAIL 을 기다림 → 끝나면 enable False 를 몇 번 보냄 (다음 요청을 받을 수 있게)
ROS 없이 시험할 수 있게 시각과 상태 문자열만 받아 다음에 보낼 값을 돌려준다.
"""

from __future__ import annotations

from dataclasses import dataclass, field

RUNNING_STATES = ('WAIT', 'APPROACH', 'ROTATE', 'FINAL', 'BACKOFF', 'TURN90', 'SLIDE', 'SHIFT',
                  'LANE_T1', 'LANE_GO', 'LANE_T2', 'OUT')


def parse_status(text: str | None) -> tuple[str | None, int | None, str | None, str]:
    """'APPROACH req=3 run=12 bay=1-1 dist=40.1 | 메시지' → (상태, req, bay, 메시지)."""
    if not text:
        return None, None, None, ''
    head, _, msg = text.partition('|')
    parts = head.split()
    req = bay = None
    for p in parts[1:]:
        if p.startswith('req='):
            try:
                req = int(p[4:])
            except ValueError:
                pass
        elif p.startswith('bay='):
            bay = p[4:]
    return (parts[0] if parts else None), req, bay, msg.strip()


@dataclass
class Step:
    enable: bool | None = None          # 이번에 enable 로 보낼 값 (None = 안 보냄)
    bay: str | None = None              # 이번에 bay 로 보낼 값
    result: tuple[bool, str] | None = None   # 끝났으면 (성공, 설명)


@dataclass
class DockJob:
    topic: str                          # dock | cdock
    bay: str | None                     # 칸 도킹이면 칸 이름 ('1-1', '1-1@out:90'), 충전 V 면 None
    started: float
    timeout: float = 120.0
    status_timeout: float = 1.5
    start_wait: float = 2.0
    phase: str = 'wait_node'
    req0: int | None = None
    t_phase: float = 0.0
    last: str = ''
    released: int = field(default=0)

    def __post_init__(self):
        self.t_phase = self.started

    def _end(self, ok: bool, why: str) -> Step:
        self.phase = 'end'
        return Step(enable=False, result=(ok, why))

    def abort(self) -> Step:
        self.phase = 'end'
        return Step(enable=False)

    def tick(self, now: float, text: str | None, age: float) -> Step:
        if self.phase == 'end':
            return Step()
        state, req, bay_now, msg = parse_status(text)
        fresh = text is not None and age <= self.status_timeout
        if fresh:
            self.last = text
        if self.phase == 'wait_node':
            if fresh and req is not None:
                self.req0 = req
                if self.bay:
                    self.phase, self.t_phase = 'bay', now
                    return Step(enable=False, bay=self.bay)
                self.phase, self.t_phase = 'request', now
                return Step(enable=False)
            if now - self.started > self.status_timeout:
                return self._end(False, f'도킹 노드 상태(/{self.topic}/status) 없음. 로봇에서 도킹 노드가 켜져 있는지 확인')
            first, self.released = self.released == 0, self.released + 1
            return Step(enable=False if first else None)   # 이전 하트비트 상태 초기화는 처음 한 번만
        if self.phase == 'bay':
            if fresh and bay_now == self.bay:
                self.phase, self.t_phase = 'request', now
                return Step(enable=True, bay=self.bay)
            if now - self.t_phase > self.start_wait:
                if not fresh or bay_now is None:
                    why = '도킹 노드가 칸 이름을 안 보냄 (dock.py --target bay --remote 인지 확인)'
                elif bay_now == '!' + self.bay.split('@')[0]:
                    why = f'도킹 노드의 칸 좌표 파일에 {self.bay} 없음'
                else:
                    why = f'도킹 노드 칸이 {bay_now} (요청 {self.bay}). 다른 도킹 중이라 못 바꿈'
                return self._end(False, why)
            return Step(bay=self.bay)
        # request / docking: 하트비트를 계속 보낸다
        step = Step(enable=True, bay=self.bay)
        if now - self.started > self.timeout:
            return self._end(False, f'도킹 시간 초과 {self.timeout:.0f}s')
        if not fresh:
            if now - self.t_phase > self.status_timeout:
                return self._end(False, '도킹 노드 응답 끊김')
            return step
        if req is None or self.req0 is None or req <= self.req0:
            if now - self.t_phase > self.start_wait:
                return self._end(False, '도킹 노드가 요청을 받지 않음 (enable 수신 확인)')
            return step
        if self.bay and bay_now != self.bay:            # 035: 팀 DockSeg 처럼 bay= 가 없어도 중지 (d60d840)
            return self._end(False, f'도킹 노드가 다른 칸({bay_now})으로 도킹 중. 중지')
        self.phase, self.t_phase = 'docking', now
        if state == 'DONE':
            return self._end(True, msg or 'DONE')
        if state == 'FAIL':
            return self._end(False, f'도킹 실패: {msg}')
        if state not in RUNNING_STATES:
            return self._end(False, f'도킹 노드 상태 이상: {state}')
        return step


def skip_charger_exit(poses, home_xy, *, near=0.12, out=0.10):
    """충전 V 도킹으로 지도 충전 자리보다 깊이 들어간 로봇이 전진으로 나갈 때, 지도 벽 검사에서 뺄 앞부분.

    시작점이 충전 자리 near(m) 안이면, 시작점에서 out(m) 멀어질 때까지의 점은 검사하지 않는다
    (들어올 때 지나온 V 안쪽이라 지도에는 벽으로 그려져 있다). 검사할 점들을 돌려준다.
    """
    if not poses or home_xy is None:
        return poses
    x0, y0 = poses[0][0], poses[0][1]
    if (x0 - home_xy[0]) ** 2 + (y0 - home_xy[1]) ** 2 > near * near:
        return poses
    for i, p in enumerate(poses):
        if (p[0] - x0) ** 2 + (p[1] - y0) ** 2 > out * out:
            return poses[i:]
    return []
