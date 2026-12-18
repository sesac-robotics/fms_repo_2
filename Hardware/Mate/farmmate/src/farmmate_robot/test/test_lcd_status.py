from farmmate_robot.lcd_status import DisplayState


def test_status_expires_and_is_not_replaced_by_stale_notice():
    screen = DisplayState()
    assert screen.current(10) == '관제 연결 확인 중'
    screen.update_state('순찰 이동 중', 10)
    screen.update_notice('인식 완료', 11)
    assert screen.current(12) == '인식 완료'
    assert screen.current(15) == '순찰 이동 중'
    assert screen.current(17) == '관제 연결 확인 중'


def test_failure_and_estop_override_routine_notices():
    screen = DisplayState()
    screen.update_notice('인식 완료', 1)
    for text in ('비상 정지', '주행 실패', '장애물 대기', '위치 확인 중'):
        screen.update_state(text, 2)
        assert screen.current(3) == text
