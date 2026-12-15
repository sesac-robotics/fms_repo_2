# [ME] 로봇 이벤트 — 로봇 → FM, /mate{N}/robot_event, 일이 생길 때
uint8 READY=1                      # 부팅 · Nav2 준비 끝 (FM 이 초기 위치 MA 를 보냄)
uint8 BATTERY_LOW=2                # 배터리 30% 이하로 내려감
uint8 BATTERY_OK=3                 # 배터리 80% 이상으로 올라감
uint8 ESTOP_ON=4                   # 비상 정지 걸림
uint8 ESTOP_OFF=5                  # 비상 정지 풀림

uint8   robot_id
uint8   event                      # 위 상수
float32 battery                    # 그때 배터리 (%)
builtin_interfaces/Time stamp
