# [MB] 배터리 상태 — 로봇 → FM, /mate{N}/battery_status, 1초마다
# 핑키 토픽 battery/percent + battery/voltage 를 묶은 것. 값은 로봇에서 5초마다 바뀐다
# 충전 중인지는 핑키에 값이 없어 FM 이 충전소 도착으로 판단한다
uint8   robot_id                   # 1 ~ 4 (mate{N} 의 N)
float32 percent                    # 배터리 잔량 (%)
float32 voltage                    # 전압 (V). 아직 못 받았으면 0
builtin_interfaces/Time stamp
