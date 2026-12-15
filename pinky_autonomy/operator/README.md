# operator — 오케스트레이터

경로 파일(YAML)의 구간을 하나씩 실행합니다. 한 번에 한 구간만 돌기 때문에 Nav2·비전·도킹이 `/cmd_vel`을 동시에 쓰지 않습니다.
**이 폴더가 원본**입니다. 고칠 때는 여기서 고치고, 로봇(`~/orchestrator`)이나 시뮬(`~/pinky/sim_farm`)에는 여기서 복사해 갑니다.
(2026-12-01 `~/pinky/sim_farm` 의 11-30 버전을 가져옴 — dock 구간 포함. 로봇에 남아 있는 `~/orchestrator` 는 11-27 옛 버전)

## 파일

| 파일 | 내용 |
| --- | --- |
| `orch_core.py` | 판단 로직 (ROS 없음): 경로 파일 검사, 구간 실행기 |
| `orchestrator.py` | ROS 노드: Nav2 액션, TF 위치, 비전·도킹 하트비트, costmap 비우기, 기록. `--sim` = Gazebo 시계 |
| `route_sim.yaml` | Gazebo 스마트팜 경로 11구간 (G1 문 → 통로2 위로 → 통로3 아래로 → 복귀) |
| `route_dock.yaml` | Gazebo 충전소 C2 도킹 경로 (준비 지점 → 정렬 → 도킹 → 대기 → 빠져나오기 → 복귀) |
| `orch_runs.csv`, `orch_trace/` | 실행 기록 (회차 요약 / 0.1초마다 위치·구간·상태). 지금까지 12회, 모두 Gazebo |

두 경로 파일의 좌표는 **Gazebo 월드(도면) 기준**이라 실제 로봇 맵에는 그대로 못 씀. 실제 경로는 맵에서 좌표를 재서 새로 만들 것.

## 구간 종류

| type | 하는 일 | 주요 값 |
| --- | --- | --- |
| `nav` | Nav2로 (x, y, yaw) 이동. 시작 전 costmap 비움. `through: true` + `via` = 경유 지점은 서지 않고 지나감 (NavigateThroughPoses) | x, y (m), yaw (도), through, via |
| `align` | 제자리 회전으로 방향 맞추기 | yaw, tol (기본 3°) |
| `vision` | `/path_follow/enable` 하트비트 → 비전 주행, exit 근처 도착·NO_PATH 면 끝 | exit, exit_radius, timeout |
| `drive` | 방향 유지 짧은 직진·후진 (±0.5m, 장애물 검사 없음) | dist (m) |
| `line` | 줄(점 + 방향)을 따라 직진·후진하며 좌우 오차를 바로잡음 (충전 칸 후진 도킹, 장애물 검사 없음) | x, y, yaw, to_s (m), max_ang |
| `dock` | `/dock/enable` 하트비트 → `dock.py --remote` 의 DONE/FAIL 기다림 | target, timeout (기본 90s) |
| `wait` | 대기 | sec |

## 실행

```bash
cd operator          # 이 저장소의 pinky_autonomy/operator
python3 orchestrator.py route.yaml --check        # 연결 확인 (TF 위치, Nav2, 비전/도킹 노드 — 경로에 있는 것만)
python3 orchestrator.py route.yaml                # 계획 출력 → Enter 로 시작, Ctrl+C 로 중단
python3 orchestrator.py route.yaml --start-at 3   # 3번 구간부터
python3 orchestrator.py route_dock.yaml --sim     # Gazebo
```
기록(`orch_runs.csv`, `orch_trace/`)은 **실행한 폴더**에 쌓입니다.

미리 띄워 둘 것
- 비전 구간: 로봇 `cd ~/path_follow && python3 path_follow_onboard.py --model path_v4.onnx --scan-front-deg 180 --robot-half-width 0.05` (`--max-time` 없이, pc_monitor 에서 Space 누르지 않기). Gazebo 에서는 `~/pinky/sim_farm/fake_path_follow.py`
- 도킹 구간: `cd ../dock && python3 dock.py --target charger --remote` (Gazebo: `--yaw-bias 0 --scan-timeout 1.0` 추가)
- Gazebo 는 터미널마다 `export ROS_DOMAIN_ID=75; source ~/pinky/install/setup.bash` (실제 로봇과 다른 ID로. 각자 PC에 `~/sim.sh` 로 만들어 두면 편함)

## 필요한 것

- ROS 2 Jazzy + `nav2_msgs`, `tf2_ros` (오케스트레이터 노드), PyYAML
- Nav2는 로봇에서 실행: `ros2 launch pinky_navigation bringup_launch.xml map:=<맵>.yaml` 후 초기 위치 지정
- 실제 로봇 Nav2 도착 허용 오차가 xy 0.25m / yaw 0.25rad 로 커서, 좁은 길 입구 앞에서는 `align` 구간으로 방향을 다시 맞춤

## 시험

- Gazebo 월드가 필요한 시험(`sim_route_test.py`, `fake_vision_test.py`, `dock/`)은 `~/pinky/sim_farm` 에 그대로 있음 (월드·맵·가짜 비전 노드를 같이 씀)
- 실제 로봇에서는 아직 한 번도 안 돌림

## 지정 칸 도킹 — mate4 실물 (2026-12-09)

경로 파일에 칸 이름만 쓰면 **칸 앞까지 Nav2 → 그 칸에 도킹**.

```yaml
bays: ../dock/bays.yaml     # 칸 좌표 (지도 1208.3edit)
segments:
  - type: bay               # = nav(칸 앞) + dock(bay: S11)
    bay: S11
    # stage: 0.20           칸 입구 가운데 → 로봇 중심 (m). 0.20 = 통로 가운데
    # heading: along        통로를 따라 들어온 방향 그대로 칸 정면에 섬 (기본). out = 칸을 등지고 섬
    # align: false          heading: out 일 때 nav 뒤 제자리 회전 (감시 없음)
```
- `dock` 구간에 `bay: S11` 를 직접 써도 됨 (칸 앞 이동 없이 도킹만)
- 도킹 노드에 `/<ns>/dock/bay` 로 칸 이름을 보내고, 노드 상태에 `bay=S11` 이 보인 뒤에 요청 (다른 칸 위치로 시작하지 않게). 노드 bays.yaml 에 없는 이름이면 요청 전에 FAIL
- 도킹 중 상태 TURN90·SLIDE·SHIFT(복도 모드)도 '진행 중'으로 봄 (예전엔 '상태 이상' FAIL)
- `--ns mate4`: Nav2 액션 `/mate4/navigate_to_pose`, costmap 서비스, `/mate4/tf`·`tf_static`(직접 구독), `/mate4/dock/…`, `/mate4/cmd_vel`, `/mate4/orch/status`

### 실행 순서 (PC 터미널 3개, 모두 `export ROS_DOMAIN_ID=14`)
```bash
# 로봇: ~/mate4/start.sh (브링업+Nav2), RViz 에서 위치 확인
# ① 도킹 노드 (칸은 요청마다 받음)
cd ~/pinky_pro/dock && python3 dock.py --target bay --remote --ns mate4 --corridor 40
# ② 연결 확인 → 실행
cd ~/pinky_pro/operator && python3 orchestrator.py route_bay.yaml --ns mate4 --check
python3 orchestrator.py route_bay.yaml --ns mate4
# ③ 비상 정지 (필요할 때)
ros2 topic pub -r 10 /mate4/cmd_vel geometry_msgs/msg/Twist "{}"
```
- 시험: `python3 orch_test.py` (가짜 로봇, 13번 = 지정 칸). dock.py 원격 칸 전환은 창고 시뮬로 S4·S11·S2 차례로 요청 → 모두 맞는 칸 DONE, 없는 이름은 시작 안 함
- 주의: S1~S4 ↔ S10~S12 사이 통로 약 38cm. 칸을 바꿀 땐 통로 밖 지점을 nav 로 거쳐 가는 게 안전
- 12-09 13:35 실물 run 13: heading 이 '칸을 등짐'이던 때 Nav2 가 38cm 통로 입구(S12 앞)에서 돌려다 RPP 'collision ahead' → 다시 계획 'Start occupied' → ABORTED (5.8s).
  → 기본을 heading: along 으로 (nav 의 `axis`: 통로 방향 또는 반대 중 지금 위치에서 목표로 가는 쪽, 구간 시작 때 정함). 90° 회전은 도킹 노드가 회전 감시하며 함
- Nav2 로그 경고: 전역 costmap inflation 0.15 < 외접 반지름 0.18 (SE2 충돌 검사 최적화 못 씀) — 실패 원인은 아님

## FM 명령 실행 — move_node (2026-12-10 ~ 12-14)

관제(FM)가 `/mateN/move_cmd`(farmmate_msgs/MoveCommand)로 노드 1~2개씩 보내면, 위 구간들로 바꿔 실행하고 `/mateN/move_status`로 ACCEPTED · PASSED · ARRIVED · DONE · FAILED 를 보고합니다. 로봇에서는 [`../farmmate_mission`](../farmmate_mission) 패키지로 실행합니다.

| 파일 | 내용 |
| --- | --- |
| `move_core.py` | 명령 → 구간 계획 (ROS 없음). MOVE = Nav2(비전 길이면 vision) — 마지막 노드만 서고 앞 노드는 지나감(`nav_through`), DOCK_IN = 칸 앞 nav → 정렬 → 라이다 도킹, 충전 칸은 밖 보고 정렬 → CA 줄을 따라 앞으로 나갔다가 후진하며 좌우 바로잡기(`line`), DOCK_OUT = 접근 노드 쪽으로 짧게 (앞/뒤 자동) |
| `move_node.py` | ROS 노드 (`--check` 연결 확인). 기록 `move_events.csv`, `move_trace/` |
| `move_config.yaml` | 새 지도 mate2 (칸 앞 0.175m, 정렬, 충전 칸, 재배지 비전 길 12개). `move_config_1208.yaml` = 예전 지도 |
| `robot_graph_mate2.json` | FM 그래프 (노드 · 칸 · 충전 칸). `graph_on_clean_map.png` 그림 |
| `fm_sim.py` | FM 없이 혼자 시험: `home C1`, `trip C1 1-1 --step`, `move`, `in`, `out`, `stop`, `--dry` |
| `pose_set.py` | AMCL 초기 위치 숫자 지정 · `--nudge` 키보드 미세 조정 |
| `move_test.py` | 가짜 로봇 시험 25개 (ROS 없음) — 고친 뒤 `python3 move_test.py` |
| `FM_request_charger_2026-12-11.md` | FM 쪽 수정 요청 (충전 칸 노드 = 몸 가운데 → 초기 위치 +6.5cm 등) |

### 충전 칸 좌우 바로잡기 (12-11)

예전: CA 에 Nav2 로 서서(좌우 오차 ≤4cm) 곧게 후진 → 그 오차가 칸 안까지 그대로. 이제 `line` 구간 둘:

1. CA 줄(CA 를 지나는 칸 방향 줄)을 따라 앞으로 — 후진 거리가 `charger_line_len`(0.30m)이 되게 (C1 · C2 24cm, C3 14cm, C4 11cm)
2. 줄을 따라 후진하며 좌우를 바로잡고(줄에서 최대 8°) 칸 노드 + 6.5cm 깊이에 섬

- 줄은 칸 노드가 아니라 CA 줄: C3 · C4 칸 노드 x(2.32)가 CA(2.29)보다 3cm 옆인데, 지도상 칸 통로 가운데는 CA 쪽
- 가짜 로봇 + 지도: CA 에서 ±3cm · 5° 틀어져 시작해도 좌우 0.1cm, 방향 1° 안, 벽까지 1.6cm 이상 (`move_test.py` 25)
- 시작 때 줄에서 5cm 넘게 벗어났거나 8° 넘게 틀어져 있으면 움직이지 않고 FAILED
- 설정: `charger_line_len`, `charger_line_k`, `charger_line_max_ang`

### 경유 · 목표 (12-11)

`MoveCommand` 에 경유/목표 표시는 따로 없고 위치로 정합니다: MOVE 의 마지막 노드 = 목표(서고 ARRIVED), 그 앞 = 경유(지나가며 PASSED).
DOCK_IN 은 앞쪽 접근 노드가 경유, 칸이 목표입니다.

- 이어진 Nav2 노드는 NavigateThroughPoses 한 번으로 묶음 → 경유 노드에서 서지 않음. 비전 길 · 정렬 · 도킹 앞에서는 묶음이 끊김
- 경유 PASSED 는 Nav2 피드백 `number_of_poses_remaining` 가 줄 때 보냄
- 주행 중 새 MOVE 는 같은 액션이면 취소 없이 이어서 (가서 서기 ↔ 지나가기가 바뀌면 앞 것 취소 뒤 시작, 거절되면 0.3초 뒤 한 번 더)
- Nav2 BT 반경도 같이 바꿔야 함: [`../nav2_bt`](../nav2_bt) (`RemovePassedGoals radius` 0.15, 매 틱)
- 예전처럼 노드마다 서기: `move_config.yaml` 에 `nav_through: false`

### 충전 칸 라이다 V 도킹 (12-14 오후)

지도(AMCL) 만으로 칸 안까지 가면 AMCL · 그래프 좌표 오차가 그대로 남음 (12-14: AMCL 기준 0.4cm 인데 실제 2.5cm 덜 들어감).
충전 칸마다 붙어 있는 V(12-07 park 시험에 쓴 V, 고정) 를 라이다로 보고 들어감 (`charger_mode: lidar`, 기본).

- DOCK_IN `[…, CAn, Cn]`: Nav2 → CA → 정렬(지도로 돌 자리 확인) → CA 줄을 따라 V 꼭짓점에서 48cm 까지 앞으로 (좌우도 맞춤) → **cdock 노드**에 도킹 요청
- cdock 노드 (`mission.launch.py` 가 같이 켬): `dock.py --target park --remote --topic cdock --pick-lat 9 --idle-skip --d-stop <charger_stop>`
  - 바로 뒤 V (옆 오차가 가장 작은 빈 V, 9cm 넘게 옆 · 30° 넘게 틀어진 V 는 버림) → 12-07 실물 3/3 DONE 인 park 도킹 그대로
  - 토픽 `/<ns>/cdock/enable · status`, 기록 `pdock_runs.csv`. 대기 중엔 인식 계산 안 함 (요청 받으면 새로)
  - **정지 거리 `charger_stop`** (라이다 → V 꼭짓점, 기본 20.5cm = 12-07 '바구니가 V 에 닿기 1cm 전'): 충전 단자가 닿는 거리로 실측해서 정할 것
- 시뮬 (가짜 라이다, V 3개 17.5cm 간격, 잡음 1.5mm): 시작 옆 ±4cm × 방향 ±8° 25곳 모두 맞는 V 에 DONE, 끝 옆 0.2cm · 방향 1.8° 안. 옆 칸에 다른 로봇 있어도 맞는 V. 지정 V 안에 물체 → 시작 안 함. 옆 10cm 넘게 벗어나면 옆 V 를 고를 수 있음 (줄 따라 앞으로가 먼저 좌우를 맞춤)
- 예전처럼 지도만: `charger_mode: map`
- 시험: `move_test.py` 28

### 충전 칸 깊이 · 앞 정렬 (12-14)

- **깊이**: base = 칸 노드에서 **4.0cm** 바깥 (`charger_back`, 예전 6.5cm). 손으로 꽂아 둔 로봇 4번(mate1 C1 ×2, mate2 C2 ×2)의 AMCL 평균이 노드에서 4.0cm → 예전엔 2.5cm 덜 들어감. `fm_sim home` 초기 위치도 같이. C3 · C4 는 실측 없음 (다르면 `charger_back_slots: {C3: 0.065}`)
- **앞 정렬**: 예전 CA2 ~ CA4 ±10° 고정 한도 → Nav2(도착 각도 26° 까지 인정)가 15° 틀어져 서면 FAIL (12-14 mate2 C2, FM 재전송 30번 넘게).
  이제 `map`(mate2_clean) 장애물로 몸이 도는 동안의 여유를 직접 계산: 1cm 넘으면 제자리에서 돎, 아니면 지금 방향으로 5 ~ 20cm 앞으로 빼서 돎 (가는 길도 확인), 어디서도 안 되면 FAIL
  - mate2 실제 자리 (2.276, 2.293, −103.7°): 제자리 +14° 여유 2.9cm → 칸 안 좌우 0.1cm
  - 가짜 로봇 + 지도, C1 ~ C4 × 옆 −3 · 0 · +3cm × 방향 ±25°: Nav2 가 설 수 있는 시작 114곳 모두 DONE (앞으로 빼서 돈 것 3곳), 몸-벽 최소 0.8cm
  - `map` 을 지우면 예전 한도(`charger_turn`)
- 시험: `move_test.py` 18 · 19 · 21 · 25 · 27

### 칸에서 나와 볼 방향 (12-14)

12-14 mate1: 1-1 DOCK_OUT 뒤 W1 에서 남쪽(−92°)을 보고 섬 → 다음 MOVE [T1, G1] 은 북쪽 → 35cm 통로에서 Nav2 로 못 돌아 ABORTED 반복.
DOCK_OUT 명령엔 접근 노드 하나만 와서 다음 갈 곳을 모름 → 도킹 노드에 나와서 볼 지도 방향을 같이 보냄 (`<칸>@out:<도>`, 도킹 노드는 12-11 부터 받음).

- 방향 = 그 칸에 들어올 때 접근 노드 바로 앞 노드 쪽 (T1 → W1 → 1-1 이면 T1 쪽 = 북). 켠 뒤 처음이라 모르면 그래프 `aisles` 의 입구 쪽 (W 통로 = T1, E 통로 = T2)
- 돌 여유가 그쪽으로 없으면 도킹 노드가 반대쪽으로 섬 (예전과 같음)
- 예전처럼: `move_config.yaml` 에 `undock_face: none`
- 시험: `move_test.py` 26

`route_vision*.yaml`, `route_bay.yaml` 은 예전 지도(1208.3edit) 좌표입니다.
