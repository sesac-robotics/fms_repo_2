# farmmate_mission — 로봇 임무 노드 (Pinky Pro, ROS 2 Jazzy)

관제(FM)가 `/mateN/move_cmd`로 노드 순서를 보내면 로봇이 Nav2 · 비전 주행 · 라이다 칸 도킹을 하고 `/mateN/move_status`로 결과를 알립니다.
`farmmate_msgs`(MoveCommand · MoveStatus, `Hardware/Mate/farmmate/src/farmmate_msgs`)가 같은 워크스페이스에 있어야 합니다.

## 빌드

```bash
# 로봇: 저장소를 받아 두고 워크스페이스 src 에 링크 (또는 폴더째 복사)
ln -s ~/fms_repo_2/Hardware/Mate/pinky_autonomy/farmmate_mission ~/mate4/src/farmmate_mission
cd ~/mate4 && colcon build --symlink-install --packages-select farmmate_msgs farmmate_mission
source ~/mate4/install/setup.bash
```

## 실행

| 명령 | 내용 |
|---|---|
| `ros2 launch farmmate_mission mission.launch.py ns:=mate4` | 도킹 노드 + move_node |
| `… vision:=true` | + 비전 노드 (`~/path_follow`, ← `../vision/to_robot/`. 카메라 `camera_ros format:=RGB888` 은 따로) |
| `… config:=move_config_1208.yaml bays:=bays.yaml` | 예전 지도 (기본 = 새 지도 mate2) |
| `ros2 run farmmate_mission move_node --ns mate4 --check` | 연결 확인 |
| `ros2 run farmmate_mission fm_sim --ns mate4 home C1` | FM 없이: 충전 칸 C1 초기 위치 (몸 가운데 → base 6.5cm 보정) |
| `ros2 run farmmate_mission fm_sim --ns mate4 trip C1 1-1 --step` | FM 없이: FM 과 같은 순서로 명령 보내기 (DOCK_OUT → MOVE 2개씩 → DOCK_IN) |
| `ros2 run farmmate_mission pose_set --ns mate4 --nudge` | 초기 위치 미세 조정 |
| `ros2 run farmmate_mission orchestrator route_vision_s8.yaml --ns mate4` | 경로 파일 시험 (`config/routes/`, 예전 지도) |

기록: `MISSION_LOG` (기본 `~/mission_log`) — `move_events.csv`, `move_trace/`, `bdock_runs.csv`, `bdock_trace/`

## 구조

- `farmmate_mission/core/` = **`../dock/`, `../operator/` 원본의 복사본** (`sync.sh` 가 만듦). 고칠 때는 원본을 고치고 `bash sync.sh` → 다시 빌드. core 를 직접 고치지 마세요. (12-15 이름 lib → core: 저장소 .gitignore 의 `lib/` 규칙에 걸려 git 에 안 올라갔음)
- `farmmate_mission/run.py` = 실행 입구 (core 를 import 경로에 넣고, 기록 폴더로 이동, `config/` 이름 찾기)
- `config/` = `move_config*.yaml` (bays 경로만 원본과 다름), `bays*.yaml`, `robot_graph_*.json`, `routes/`

## 알아둘 것

- 비전 토픽 `/path_follow/*` 은 아직 이름표(ns) 없음 → 같은 도메인에서 비전 노드를 켠 로봇이 둘이면 섞임
- 충전 칸 후진 도킹(DOCK_IN C1~C4)은 실물 시험 전 (2026-12-11). CA2~CA4 는 벽 옆이라 정렬 ±10° 넘으면 FAILED
- 같은 이름표로 FM 서버와 `fm_sim` 을 동시에 쓰지 마세요 (cmd_no 섞임)
