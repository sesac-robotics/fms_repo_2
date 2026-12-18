"""
오퍼레이터 상태 → 로봇 LED (pinky_led led_server) (2026-12-18)

  대기 (명령 없음)                      무지개
  명령 실패 (다음 명령이 올 때까지)     꺼짐
  주행                                  초록
  장애물 · 라이다로 섬                  빨강
  비켜 가기 (025 비전)                  빨강 (반짝이게 하려면 COLORS 의 fill → blink)
  도킹 준비 (앞 정렬 · 줄 맞추기)       노랑 점멸 (0.5초 켜짐 · 0.5초 꺼짐)
  도킹 (칸 · 충전소 들어가기 · 나오기)  노랑

led_state() 는 ROS 없이 판단만 (led_test.py 로 시험). LedOut 이 /<ns>/set_led 를 부름.
끌 때는 led_server 가 스스로 LED 를 끔.
LED 는 표시일 뿐이라 서버가 없거나 실패해도 주행에는 영향이 없고, 기다리지도 않음.
"""
IDLE, FAILED, DRIVE, OBSTACLE, AVOID = 'idle', 'failed', 'drive', 'obstacle', 'avoid'
DOCK_PREP, DOCK = 'dock_prep', 'dock'

# 상태 → (set_led command, r, g, b)
COLORS = {
    IDLE: ('rainbow', 0, 0, 0),
    FAILED: ('clear', 0, 0, 0),
    DRIVE: ('fill', 0, 255, 0),
    OBSTACLE: ('fill', 255, 0, 0),
    AVOID: ('fill', 255, 0, 0),
    DOCK_PREP: ('blink', 255, 180, 0),
    DOCK: ('fill', 255, 180, 0),
}


def led_state(runner):
    """MoveRunner → 상태 이름"""
    import move_core as mc
    import orch_core as core
    m = runner.mission
    if m is None:
        # 추종 중이거나, 추종 값 되돌리는 동안 미뤄 둔 이동 명령이 있으면 주행으로 봄
        # (추종이 없는 예전 버전에는 follow · pending 이 없음)
        follow = getattr(runner, 'follow', None)
        if (follow is not None and follow.active()) or getattr(runner, 'pending', None) is not None:
            return DRIVE
        return FAILED if runner.failed else IDLE
    cur = m.cur
    if cur is None:
        return DRIVE
    phase = getattr(cur, 'phase', '')
    if cur.kind in ('nav', 'path'):
        if phase == 'avoid':
            return AVOID
        # blocked = 주행 · 후진 중, turn_block_t = 제자리 회전 중, creep_block = 돌 자리로 조금 나가는 중
        if (phase == 'blocked' or getattr(cur, 'turn_block_t', None) is not None
                or (phase == 'creep' and getattr(cur, 'creep_block', None))):
            return OBSTACLE
        return DRIVE
    if cur.kind == 'vision' and getattr(cur, 'state', None) in ('BLOCKED', 'OBSTACLE', 'TOO_NARROW'):
        return OBSTACLE
    if cur.kind == 'dock':
        return DOCK
    # 도킹 명령 안의 정렬 · 줄 맞추기 (칸 앞까지 가는 nav · path 는 위에서 주행)
    #   들어가기의 마지막 구간 = 실제로 들어감 (V 라이다 도킹을 안 쓰면 마지막이 line 후진), 그 앞은 준비
    if cur.kind in ('align', 'line', 'drive'):
        if runner.cmd.type == mc.DOCK_OUT:
            return DOCK
        if runner.cmd.type == mc.DOCK_IN:
            return DOCK if cur is m.segs[-1] else DOCK_PREP
    return DRIVE


class LedOut:
    """상태가 바뀌면 set_led 를 한 번 부름. 실패하면 retry 초 뒤 다시, 성공해도 refresh 초마다 다시 (LED 서버가 다시 켜졌을 때)"""

    def __init__(self, node, ns, log, retry=2.0, refresh=10.0):
        self.log, self.retry, self.refresh = log, retry, refresh
        self.shown, self.next_t, self.no, self.warned = None, 0.0, 0, None
        self.result = None            # (요청 번호, 성공, 이유) — ROS 콜백 스레드가 씀
        try:
            from pinky_interfaces.srv import SetLed
        except ImportError:
            self.client = None
            log('pinky_interfaces 없음 → LED 표시 끔')
            return
        self.SetLed = SetLed
        self.client = node.create_client(SetLed, f'/{ns}/set_led' if ns else 'set_led')

    def _warn(self, why):
        if why != self.warned:
            self.warned = why
            self.log(f'LED: {why} (주행에는 영향 없음)')

    def update(self, runner, now):
        """임무 노드가 매 주기 부름. 판단이 잘못돼도 임무 노드를 멈추지 않음"""
        try:
            state = led_state(runner)
        except Exception as e:      # noqa: BLE001
            self._warn(f'상태 판단 실패 — {e}')
            return
        self.tick(state, now)

    def tick(self, state, now):
        if self.client is None:
            return
        res, self.result = self.result, None
        if res is not None and res[0] == self.no:
            if res[1]:
                self.warned = None
                self.next_t = now + self.refresh
            else:
                self._warn(f'set_led 실패 — {res[2]}')
        if state == self.shown and now < self.next_t:
            return
        self.shown, self.next_t = state, now + self.retry
        try:
            self._send(*COLORS[state])
        except Exception as e:      # noqa: BLE001 — Ctrl+C 로 ROS 가 먼저 닫히면 여기서 예외 → 정지 처리를 막지 않게
            self._warn(f'set_led 못 보냄 — {e}')

    def _send(self, command, r, g, b):
        if not self.client.service_is_ready():
            self._warn(f'{self.client.srv_name} 서비스 없음 — pinky_led led_server 확인')
            return
        self.no += 1
        req = self.SetLed.Request()
        req.command, req.r, req.g, req.b = command, int(r), int(g), int(b)
        self.client.call_async(req).add_done_callback(lambda fut, no=self.no: self._done(fut, no))

    def _done(self, fut, no):
        try:
            res = fut.result()
            self.result = (no, bool(res.success), str(res.message))
        except Exception as e:      # noqa: BLE001 — LED 실패가 주행 노드를 죽이지 않게
            self.result = (no, False, str(e))
