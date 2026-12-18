"""Select a truthful display when the FM heartbeat or a temporary message expires."""


class DisplayState:
    def __init__(self, timeout=6.0, notice_seconds=4.0):
        self.timeout, self.notice_seconds = timeout, notice_seconds
        self.state, self.state_at = '', None
        self.notice, self.notice_at = '', None

    def update_state(self, text, now):
        self.state, self.state_at = text.strip(), now

    def update_notice(self, text, now):
        self.notice, self.notice_at = text.strip(), now

    def current(self, now):
        if self.state_at is None or not 0 <= now - self.state_at <= self.timeout:
            return '관제 연결 확인 중'
        # Never hide a safety or connection indication behind a routine notice.
        if self.state in ('비상 정지', '주행 실패', '장애물 대기', '차량 연결 대기', '위치 확인 중'):
            return self.state
        if self.notice and self.notice_at is not None and 0 <= now - self.notice_at < self.notice_seconds:
            return self.notice
        return self.state or '상태 확인 중'
