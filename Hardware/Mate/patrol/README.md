# mate3 노드 순찰

mate3가 O1에서 출발해 창고 외곽 또는 F구역을 한 바퀴 돌고 복귀한다. 실행기는 `graph.json`에서 노드 좌표와 인접 관계를 확인하고, Nav2의 `/navigate_to_pose`에 목표를 하나씩 보낸다. 노드 사이의 실제 경로는 Nav2가 계획한다.

| 코스 | 방문 순서 | 노드 간 거리 합 | 실기 결과 |
|---|---|---:|---|
| warehouse | O1 → N1 → R4 → R5 → R6 → R7 → R8 → R9 → R10 → R1 → R2 → R3 → R4 → N1 → O1 | 8.33 m | 개별 주행 성공 |
| farm | O1 → F2E → F1E → F1M → F1W → F2W → F3W → F3M → F3E → F2E → F2M → F2W → F2M → F2E → O1 | 7.82 m | 개별 주행 성공 |
| all | 창고 복귀 직후 F구역으로 출발 | 16.15 m | 연결 경로 확인, 연속 실기 결과 미기록 |

![창고 외곽 R1~R10 루프와 O1 진입 위치](docs/warehouse.png)

## mate3에서 실행

ROS 2 Jazzy와 mate3의 Pinky Pro 작업공간을 사용한다. 이 폴더 전체를 로봇의 `~/maps/patrol/`에 복사한 경우를 기준으로 한다. 각 터미널에서 아래 환경을 먼저 설정한다.

```bash
source /opt/ros/jazzy/setup.bash
source ~/pinky_pro/install/setup.bash
export ROS_DOMAIN_ID=13
cd ~/maps/patrol
```

1. 첫 번째 터미널에서 기본 구동을 시작한다. 이미 실행 중이면 유지한다.

   ```bash
   ros2 launch pinky_bringup bringup_robot.launch.xml
   ```

2. 두 번째 터미널에서 지도와 파라미터 경로를 명시한다.

   ```bash
   ros2 launch pinky_navigation web_nav2.launch.xml map:="$PWD/final_map.yaml" params_file:="$PWD/FIRST_A_mate3_patrol.yaml"
   ```

3. 로봇을 O1 (1.93 m, 2.17 m)에 놓고 앞을 N1 방향(+x)으로 둔다. 브라우저에서 로봇 IP의 8080 포트로 접속해 실제 위치와 방향으로 초기 자세를 설정한다. 라이다 관측과 지도 벽이 일치하는지 확인한다. 그래프의 floor 좌표를 map 목표로 그대로 보내므로 지도가 바뀌면 두 좌표계의 정합을 다시 확인해야 한다.

4. 세 번째 터미널에서 경로를 미리 확인한 뒤 원하는 코스 하나를 실행한다.

   ```bash
   python3 patrol_nav2.py --course all
   # 창고 외곽 1회
   python3 patrol_nav2.py --course warehouse --base-frame base_footprint --floor-is-map --execute
   # F구역 1회
   python3 patrol_nav2.py --course farm --base-frame base_footprint --floor-is-map --farm-nav2 --execute
   # 두 코스를 연속으로 1회
   python3 patrol_nav2.py --course all --base-frame base_footprint --floor-is-map --farm-nav2 --execute
   ```

F 내부 간선은 그래프에 vision으로 표시돼 있다. 위 실기 코스는 `--farm-nav2`로 해당 구간에도 Nav2를 사용한다. 시작 시 map에서 추정한 로봇 위치와 O1 사이 거리가 25 cm를 넘으면 실행기가 출발을 중단한다.

## 주행 설정과 중단

`FIRST_A_mate3_patrol.yaml`은 RPP 제어기, 직선 목표 속도 0.12 m/s, 목표 위치 허용 오차 0.06 m, AMCL 라이다 토픽 `/scan`을 사용한다. 지도 해상도는 0.02 m/픽셀이다. 창고 왼쪽과 하단에서 경로 중심 셀과 가장 가까운 장애물 셀 중심 사이 거리는 약 0.12 m이므로 실제 로봇 크기와 회전 여유를 확인한다.

목표 실패 또는 목표당 제한 시간(기본 120초) 초과 시 순찰을 중단한다. 주행 중에는 실행기 터미널에서 Ctrl+C로 중단을 요청한다. 목표 취소가 확인되지 않고 로봇이 움직이면 물리 비상정지를 사용한다. 실패 원인은 Nav2 터미널의 planner/controller 로그에서 확인한다.
