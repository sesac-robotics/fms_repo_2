# FarmMate ROS2 인터페이스 (관제 ↔ 로봇 · 농장 장치)

인터페이스 정의서 v5 의 "2. ROS2" 부분만 뽑은 것. 메시지 패키지: `Shared/API/farmmate_msgs` (관제와 로봇이 같은 버전을 빌드).

| 공통 약속 | 값 |
|---|---|
| 이름표 | 로봇마다 `/mate{N}` (N = 1 ~ 4), 농장 장치는 `/farm{N}` |
| 도메인 | 관제와 로봇이 같은 `ROS_DOMAIN_ID` (지금 시험 로봇은 11), `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` |
| robot_id | 메시지 안 `robot_id` = N |
| 좌표 | m, frame `map`, 원점 = 테스트베드 울타리 남서쪽 모서리, 방향 rad |

## 토픽 · 액션 · 서비스 목록

| ID | 종류 | 이름 | 주소 (N = 로봇 번호) | 타입 | 방향 | 시점 · 주기 | QoS |
| --- | --- | --- | --- | --- | --- | --- | --- |
| MB | Topic | 배터리 상태 | `/mate{N}/battery_status` | farmmate_msgs/BatteryStatus | 로봇 → FM | 1초 | Best Effort |
| ME | Topic | 로봇 이벤트 | `/mate{N}/robot_event` | farmmate_msgs/RobotEvent | 로봇 → FM | 일이 생길 때 | Reliable |
| MP | Topic | 현재 로봇 위치 | `/mate{N}/robot_pose` | farmmate_msgs/RobotPose | 로봇 → FM | 0.2초 | Best Effort |
| MA | Topic | 초기 위치 | `/mate{N}/initialpose` | geometry_msgs/PoseWithCovarianceStamped | FM → 로봇 | 켤 때 · 위치를 잃었을 때 | Reliable |
| MF | Topic | 추종 명령 | `/mate{N}/follow_cmd` | farmmate_msgs/FollowCommand | FM → 로봇 | 추종 중 0.2초 | Reliable |
| MD | Topic | LCD · LED 표시 | `/mate{N}/display` | farmmate_msgs/LcdDisplay | FM → 로봇 | 바뀔 때 | Reliable |
| FS | Topic | 농장 장치 상태 | `/farm{N}/status` | farmmate_msgs/FarmStatus | 농장 보드 → FM | 1초 | Best Effort |
| FD | Topic | 농장 표시 상태 (지붕 · 에어컨 · 히터) | `/farm{N}/display_state` | farmmate_msgs/FarmDisplayState | FM → 농장 보드 | 1초 | Reliable |
| FC | Topic | 농장 장치 명령 | `/farm{N}/command` | farmmate_msgs/FarmCommand | FM → 농장 보드 | FA를 받을 때 | Reliable |
| MN | Action | 주행 (그래프 노드 1 ~ 2개) | `/mate{N}/navigate_through_poses` | nav2_msgs/action/NavigateThroughPoses | FM → 로봇 (Nav2) | 구간마다 | 기본 |
| MK | Action | 도킹 (시작 · 완료) | `/mate{N}/dock` | farmmate_msgs/action/Dock | FM → 로봇 (도킹할 곳), 로봇 → FM (시작 · 완료) | 칸 앞에 섰을 때 | 기본 |
| MX | Service | 비상 정지 | `/mate{N}/emergency_stop` | std_srvs/srv/SetBool | FM → 로봇 | 관리자가 누를 때 | 기본 |

### [MB] BatteryStatus.msg

```
uint8   robot_id                   # 1 ~ 4 (mate{N} 의 N)
float32 percent                    # 배터리 잔량 (%)   ← 로봇 battery/percent
float32 voltage                    # 전압 (V)          ← 로봇 battery/voltage
builtin_interfaces/Time stamp
```

로봇이 1초마다 보낸다 (값은 로봇에서 5초마다 바뀐다). 배터리만 담는다: 위치는 MP, 준비 · 배터리 부족 · 비상 정지 같은 일은 ME, 지금 상태(13개)는 FM이 정한다. Pinky에는 충전 중인지 알려 주는 값이 없어 충전은 **충전소에 도착했는지**로 FM이 판단한다. 3초 넘게 안 오면 FM은 그 로봇을 끊김으로 보고 배정에서 뺀다.

### [ME] RobotEvent.msg

```
uint8 READY=1                      # 부팅 · Nav2 준비 끝 (FM 이 초기 위치 MA 를 보냄)
uint8 BATTERY_LOW=2                # 배터리 30% 이하로 내려감
uint8 BATTERY_OK=3                 # 배터리 80% 이상으로 올라감
uint8 ESTOP_ON=4                   # 비상 정지 걸림
uint8 ESTOP_OFF=5                  # 비상 정지 풀림

uint8   robot_id
uint8   event                      # 위 상수
float32 battery                    # 그때 배터리 (%)
builtin_interfaces/Time stamp
```

로봇만 아는 일을 알린다. READY → FM이 MA로 초기 위치를 보내고, MP의 localized가 true가 되면 배정 후보에 넣음. BATTERY_LOW → 작업이 끝나면 충전소로. BATTERY_OK → 충전 중이면 작업 대기로 + DB “충전 완료”. ESTOP_ON → 그 로봇의 MN · MK를 취소하고 ST ALERT. DB “충전 시작”은 FM이 충전소 도착을 확인했을 때 남긴다.

### [MP] RobotPose.msg

```
uint8   robot_id                   # 1 ~ 4
bool    localized                  # 지도에서 위치를 잡았으면 true
float32 x                          # 지도 위치 (m, map)     ← 로봇 tf (map → base_footprint)
float32 y
float32 yaw                        # 바라보는 방향 (rad)
float32 speed                      # 지금 속도 (m/s)       ← 로봇 odom
builtin_interfaces/Time stamp
```

로봇이 지도 위치를 계산해 0.2초마다 보낸다. FM은 그대로 쓰고, 노드에서 0.10 m 안이면 “지났다”고 본다.

### [MA] 초기 위치 — 표준 타입

```
# /mate{N}/initialpose — geometry_msgs/PoseWithCovarianceStamped
std_msgs/Header header                  # frame_id = "map"
geometry_msgs/PoseWithCovariance pose   # pose.position.x · y (m), pose.orientation (yaw → 쿼터니언), covariance[36]
```

켤 때 충전소 C{N} 좌표(예: mate1 = x 1.758, y 2.790, yaw −1.571)를 공분산 0.01로 보낸다.

### [MF] FollowCommand.msg

```
uint8 START=1                      # 추종 시작 (대상 등록 끝)
uint8 UPDATE=2                     # 추종자 위치
uint8 PAUSE=3                      # 멈춤 (놓침 · 작업자 중단)
uint8 STOP=4                       # 추종 끝

uint8 REASON_NONE=0
uint8 REASON_LOST=1                # 추종자 놓침 (AT 5프레임 연속 못 찾음)
uint8 REASON_PAUSED=2              # 작업자가 [잠깐 멈춤]
uint8 REASON_FOUND=3               # 다시 찾음
uint8 REASON_RESUMED=4             # 작업자가 [다시 따라오기]

uint8   robot_id
uint8   action                     # 위 START ~ STOP
uint8   reason                     # PAUSE · START 의 이유 (로그용)
string  person_id                  # AI 가 준 추종자 ID
float32 theta_deg                  # 방위각 (°, 정면 0, 왼쪽 +)
float32 distance_m                 # 거리 (m, 카메라 추정)
builtin_interfaces/Time stamp
```

추종(FOLLOWING)은 로봇 안에서 돈다: FM은 AI(AT)가 찾은 추종자 방향 · 거리만 0.2초마다 UPDATE로 보내고, 로봇이 그 방향으로 돌며 LiDAR로 거리를 잰다. 0.6초 넘게 UPDATE가 없으면 로봇은 선다.

### [MD] LcdDisplay.msg

```
uint8 COLOR_WHITE=0
uint8 COLOR_GREEN=1
uint8 COLOR_YELLOW=2
uint8 COLOR_RED=3

uint8   robot_id
string  text                       # "상차 대기 #2", "하차 대기 #2", "인식 완료"
uint8   color                      # 글자 색 (COLOR_*)
uint8   led                        # LED 색 (COLOR_*)
```

\#2는 로봇 번호다. 작업자는 이 번호를 SD의 robot_no로 보낸다.

### [FS] FarmStatus.msg

```
uint8   farm_id
float32 temperature                # 온도 (°C)
float32 humidity                   # 습도 (%)
float32 illuminance                # 조도 (lux), Light 가 센서일 때
bool    light_on                   # 조명 켜짐, Light 가 조명일 때
int16   servo1_deg                 # 서보 1 각도 (0 ~ 180)
int16   servo2_deg                 # 서보 2 각도 (0 ~ 180)
builtin_interfaces/Time stamp
```

농장 보드가 1초마다 보낸다. 3초 넘게 없으면 끊김.

재배지 IO(`Hardware/Farm/farmmate_io`)에서는 브리지(`farmmate_bridge.py --enable-fms`)가 보낸다. 온도 · 습도 · 조도가 모두 있을 때만 보내므로 센서 보드가 꺼지면 FM 은 3초 뒤 끊김으로 본다. `illuminance` 는 CdS 에서 계산한 **추정 lux (보정 전)**. 조명 장치가 없어 `light_on` 은 늘 false, 지붕 서보가 잠겨 있는 동안 `servo1_deg` · `servo2_deg` 는 0.

### [FC] FarmCommand.msg

```
uint8 TARGET_LIGHT=1
uint8 TARGET_SERVO1=2
uint8 TARGET_SERVO2=3

uint8   farm_id
uint8   target                     # 위 상수 (FA 의 light · servo1 · servo2)
int16   value                      # LIGHT: 0 끄기 / 1 켜기, SERVO: 각도 0 ~ 180
```

### [FD] FarmDisplayState.msg

```
uint8 UNKNOWN=0                    # 모름 (LCD 에 "?")
uint8 OFF=1                        # 꺼짐 · 지붕 닫힘
uint8 ON=2                         # 켜짐 · 지붕 열림
uint8 MOVING=3                     # 지붕 움직이는 중 (roof_state 만)

uint8   farm_id
uint8   roof_state                 # UNKNOWN · OFF(닫힘) · ON(열림) · MOVING
uint8   ac_state                   # UNKNOWN · OFF · ON   (에어컨)
uint8   heater_state               # UNKNOWN · OFF · ON   (히터, 에어컨과 동시에 ON 이 아님)
builtin_interfaces/Time stamp
```

FM 이 판단한 지붕 · 에어컨 · 히터 상태를 1초마다 보낸다 (바뀌지 않아도). 재배지 IO 브리지가 받아 농장 LCD 아랫줄에 `ROOF:ON  AC:ON` · `ROOF:OFF HT:ON` · `ROOF:OFF A/H:OFF` 처럼 띄운다. 5초 넘게 없으면 LCD 는 `?`. 실제 에어컨 · 히터 장치는 없고 표시만 한다.

### [MN] NavigateThroughPoses.action (Nav2 Jazzy)

```
# Goal
geometry_msgs/PoseStamped[] poses  # 예약된 노드 1 ~ 2개 (frame "map", 방향 = 다음 노드를 보는 쪽)
string behavior_tree               # "" = Nav2 기본
---
# Result
uint16 error_code                  # 0 = 성공
string error_msg
---
# Feedback
geometry_msgs/PoseStamped current_pose
builtin_interfaces/Duration navigation_time
builtin_interfaces/Duration estimated_time_remaining
int16   number_of_recoveries
float32 distance_remaining         # (m)
int16   number_of_poses_remaining
```

FM이 로봇의 Nav2 액션을 직접 부른다. 새 goal을 보내면 앞 goal은 중단으로 끝나므로, goal마다 번호를 매겨 옛 goal의 결과는 무시한다. 실패하면 2초 뒤 같은 구간을 다시 보낸다. 와이파이가 끊겨도 로봇은 받은 노드까지 가서 선다.

### [MK] Dock.action

```
# Goal (도킹 시작)
uint8 IN=1                         # 칸에 들어가기
uint8 OUT=2                        # 칸에서 나오기

uint8   robot_id
uint8   direction                  # IN · OUT
string  slot_id                    # 칸 이름 (WH_LOAD_1, DK_S1 …)
---
# Result (도킹 완료)
bool    success                    # 끝났으면 true
string  message                    # 실패 이유 (성공이면 "")
---
# Feedback 없음
```

FM은 시작(goal 수락)과 완료(result)만 안다. 칸을 찾고 맞추는 방법(카메라)은 로봇이 알아서 한다. `IN`이 끝나면 FM은 상하차 대기로 바꾸고 MD “상차 대기 #2”를 보낸다.

### [MX] SetBool.srv (std_srvs)

```
# Request
bool data                          # true = 정지 (모터 0, 하던 MN · MK 취소), false = 풀기
---
# Response
bool   success
string message
```
