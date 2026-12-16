# [MF] 추종 명령 — FM → 로봇, /mate{N}/follow_cmd
# START 뒤 UPDATE 를 0.2초마다. 로봇은 θ 방향으로 돌고 LiDAR 로 거리를 재며 따라간다. 0.6초 넘게 안 오면 선다
uint8 START=1                      # 추종 시작 (대상 등록 끝)
uint8 UPDATE=2                     # 추종자 위치
uint8 PAUSE=3                      # 멈춤 (놓침 · 작업자 중단)
uint8 STOP=4                       # 추종 끝

uint8 REASON_NONE=0
uint8 REASON_LOST=1                # 추종자 놓침 (AT 5프레임 연속 못 찾음)
uint8 REASON_PAUSED=2              # 작업자가 [잠깐 멈춤]
uint8 REASON_FOUND=3               # 다시 찾음
uint8 REASON_RESUMED=4             # 작업자가 [다시 따라오기]
uint8 REASON_YIELD=5               # 다른 로봇에 양보 (PAUSE: 제자리 멈춤 · START: 다시 따라감)

uint8   robot_id
uint8   action                     # 위 START ~ STOP
uint8   reason                     # PAUSE · START 의 이유 (로그용)
string  person_id                  # AI 가 준 추종자 ID
float32 theta_deg                  # 방위각 (°, 정면 0, 왼쪽 +)
float32 distance_m                 # 거리 (m, 카메라 추정)
builtin_interfaces/Time stamp
