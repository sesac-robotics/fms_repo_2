# pinky_autonomy — Pinky Pro 주행·도킹·오케스트레이터

Pinky Pro(ROS 2 Jazzy, 라즈베리파이 기반 소형 로봇)의 주행 · 도킹 · 임무 실행 코드입니다.
로봇에 올리는 것은 ROS 2 패키지 **`farmmate_mission/`** 하나이고, 나머지 폴더(`vision/` · `dock/` · `operator/`)는 그 원본 코드와 PC 쪽 학습 · 오프라인 시험 도구입니다 (`python3`로 바로 실행, `colcon build` 대상 아님).

| 폴더 | 내용 | 설명서 |
| --- | --- | --- |
| [`vision/`](vision/) | 카메라 + YOLO11n-seg로 좁은 길(폭 22.5cm) 따라가기, 장애물 피하기. 데이터셋·학습·오프라인 시험·로봇 온보드 실행 | [vision/README.md](vision/README.md) |
| [`dock/`](dock/) | 라이다로 후진 도킹: V자 스테이션 · 선반 · 충전소 V | [dock/DOCK_README.md](dock/DOCK_README.md) |
| [`operator/`](operator/) | 오케스트레이터: 경로 파일대로 Nav2 이동 → 비전 주행 → 도킹을 한 구간씩 실행. FM 명령(move_cmd) 실행기 move_core · move_node, FM 없이 시험하는 fm_sim | [operator/README.md](operator/README.md) |
| [`farmmate_mission/`](farmmate_mission/) | **로봇용 ROS 2 패키지** (ament_python): FM `/mateN/move_cmd` → Nav2 · 비전 · 라이다 도킹 → `/mateN/move_status`. `core/` 는 `dock/` · `operator/` 원본 복사본 (`sync.sh`) | [farmmate_mission/README.md](farmmate_mission/README.md) |
| [`nav2_bt/`](nav2_bt/) | Nav2 BT (제자리 회전 없음). 로봇 `~/nav2_bt_no_spin/` 에 복사. 지나가기 BT 는 경유 노드용으로 반경 0.15 (12-11) | [nav2_bt/README.md](nav2_bt/README.md) |

**각 폴더 안에서 실행하세요.** 기록·데이터 경로(`runs/`, `dataset/`, `scans/`, `*_runs.csv`, `orch_runs.csv`)를 실행한 폴더 기준으로 찾습니다.

```bash
cd vision   && python3 offline_test.py --model runs/segment/path_v4/weights/best.pt --images dataset/raw_v4
cd dock     && python3 dock.py --target shelf --dry-run
cd operator && python3 orchestrator.py route_dock.yaml --check
```

## 환경

| | PC | 로봇 (Pinky Pro) |
| --- | --- | --- |
| OS / ROS | Ubuntu 24.04, ROS 2 Jazzy | Ubuntu 24.04 (aarch64, 메모리 2GB), ROS 2 Jazzy |
| Python 패키지 | numpy, opencv-python, PyYAML, ultralytics(학습·PC 추론), onnxruntime(ONNX 확인) | numpy 1.26, opencv-python, onnxruntime (torch·ultralytics 없음) |

- PC에서 ultralytics를 깔면 NumPy 2.x가 `~/.local`에 들어가 apt판 matplotlib/scipy와 부딪힙니다 → `pip install --user --break-system-packages -U matplotlib scipy`. `cv_bridge`는 NumPy 1.x 빌드라 쓰지 않습니다(이미지 변환은 코드에서 직접).
- 도킹·오케스트레이터의 인식·판단 코드(`*_core.py`, `scan_geom.py`, `orch_core.py`)는 numpy만 써서 ROS 없이도 돌아갑니다.

## 이 로봇에서 알아둘 것

- **카메라가 180° 뒤집혀 장착** → 수집·추론 모두 `--rotate 180`(기본값)
- **라이다(RPLIDAR)도 180° 반대로 장착** → 라이다 0° = 로봇 뒤쪽. 정면 기준 코드는 `--scan-front-deg 180`, 후진 도킹은 원래 각도 그대로
- 라이다 각도 치우침 약 +2.9° → 도킹 `--yaw-bias 2.9`(기본값)
- `cmd_vel` angular.z > 0 = 반시계(좌회전)
- **로봇마다 `ROS_DOMAIN_ID`를 다르게** (같으면 다른 로봇의 `/scan`·TF가 섞임). Gazebo 시뮬은 실제 로봇과 다른 ID로
- 처음 움직일 땐 다른 터미널에 비상 정지를 준비: `ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{}"`

## 로봇에 올리기

```bash
# 원본(dock/ · operator/)을 고쳤으면 먼저 패키지 core/ 갱신
bash farmmate_mission/sync.sh
# 로봇: 워크스페이스에 링크(또는 복사) 후 빌드
ln -s ~/fms_repo_2/Hardware/Mate/pinky_autonomy/farmmate_mission ~/mate4/src/farmmate_mission
cd ~/mate4 && colcon build --symlink-install --packages-select farmmate_mission
ros2 launch farmmate_mission mission.launch.py ns:=mate4 vision:=true
```
비전 노드는 아직 패키지 밖: 로봇 `~/path_follow/` 에 `vision/to_robot/` 를 복사해 둡니다 (모델 `path_v4.onnx`).

## 이 저장소 밖에 있는 것

- 로봇에서 실행하는 위치: 비전 `~/path_follow/`(← `vision/to_robot/`), 임무 패키지 `~/mate4/src/farmmate_mission`(← `farmmate_mission/`)
- Gazebo 스마트팜 월드·맵·가짜 비전 노드·시뮬 시험: `~/pinky/sim_farm` (이 저장소에 없음)
