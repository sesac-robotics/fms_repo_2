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
| `nav` | Nav2로 (x, y, yaw) 이동. 시작 전 costmap 비움 | x, y (m), yaw (도) |
| `align` | 제자리 회전으로 방향 맞추기 | yaw, tol (기본 3°) |
| `vision` | `/path_follow/enable` 하트비트 → 비전 주행, exit 근처 도착·NO_PATH 면 끝 | exit, exit_radius, timeout |
| `drive` | 방향 유지 짧은 직진·후진 (±0.5m, 장애물 검사 없음) | dist (m) |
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
