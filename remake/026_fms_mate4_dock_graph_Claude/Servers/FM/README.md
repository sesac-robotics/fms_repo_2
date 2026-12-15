# FM 서버 (관제)

작업 할당 · 경로 · 교통 관제를 하고, 로봇과 ROS 2 로 주고받는다. Web 서버가 HTTP 로 부른다.

| 파일 | 하는 일 |
|---|---|
| `main.py` | 켜기 |
| `api.py` | HTTP 입구 (Web 서버만 부름) |
| `manager.py` | 작업 진행 · 로봇 상태 |
| `allocator.py` | 작업 할당 |
| `navgraph.py` | 지도 그래프 · 최단 경로 (A*) |
| `traffic.py` | 교통 관제 |
| `mapf.py` | MAPF 경로 계획 (`FM_PLANNER=mapf` 일 때) |
| `graph_path.py` | 그래프 선을 따라 촘촘한 경로 (`FM_NAV=follow` 일 때) |
| `ros_driver.py` | 로봇과 ROS 2 통신 |
| `trace_log.py` | 주고받은 내용 기록 |
| `testbed_graph.json` | 기본 그래프 (테스트베드) |

## 실행

보통은 `Deploy/start.sh` 가 Web 서버와 같이 켠다. 따로 켜려면:
```bash
cd Servers/FM && ROBOTS=1,2 ROS_DOMAIN_ID=10 python3 main.py
```
| 환경 변수 | 기본값 | 뜻 |
|---|---|---|
| `ROBOTS` | `1` | 켠 로봇 번호 |
| `FM_PORT` | `8100` | HTTP 포트 (`127.0.0.1` 만) |
| `FM_GRAPH` | `testbed_graph.json` | 그래프 파일 (start.sh 는 `Shared/Config/farm_map/course_graph.json`) |
| `TRACE` | 없음 | 기록 파일 (JSONL) |
| `FM_PLANNER` | `reserve` | 교통 방식: `reserve` 노드 예약만 · `mapf` CBS 로 미리 계획 |
| `FM_NAV` | `poses` | 로봇에 보내는 방식: `poses` 노드 순서 (navigate_through_poses) · `follow` 촘촘한 경로 (FollowPath) |

## 구현

### 작업 진행 (`manager.py`)
```
요청(TK) → 배정 → 이동 → 도킹 → 사람 기다림(SD) → 다음 지점 → … → 완료 → 충전소
```
- 작업 · 로그는 지금 메모리에만 둔다 (FM 을 끄면 사라짐, 로그는 최근 1000줄). DB 는 FM 서버에 만들 예정 (MySQL `UserInfo` · `RobotInfo` · `TaskInfo` · `RequestStop` · `RobotLog`)
- 0.1초마다: 할당 → 지난 노드 반납 → 다음 노드 예약(2개씩) → 교착 확인
- 로봇은 작업을 모른다. FM 이 '일어난 일'(배터리 · 위치 · 주행 결과)을 받아 상태를 바꾸고 다음 명령을 보낸다
- 배터리 · 위치가 3초 넘게 안 오면 끊김. 켤 때 충전소에서 위치가 잡혀야 대기(IDLE). 충전은 80 % 까지

### 작업 할당 (`allocator.py`)
- cost = 로봇 → 작업 첫 지점 그래프 거리. 우선순위(추종 > 상하차 > 순찰)가 높으면 cost 를 깎는다
- 배터리가 (첫 지점까지 + 작업 + 충전소 복귀) 거리 × 소모율 + 여유분보다 모자라면 그 작업은 못 맡는다
- 방식: `hungarian` (기본, cost 합 최소 짝짓기) · `greedy` · `fifo`

### 교통 관제 (`traffic.py`)
1. **노드 예약**: 다음 노드를 잡아야 그 간선으로 들어간다. 노드 하나에 한 대
2. **구역 잠금**: 좁은 통로 · 문 · 창고 입구는 구역으로 묶어 한 대 (창고 안은 2대). 구역은 그래프의 `zones`
3. **칸 그림자**: 창고 칸에 선 로봇이 있으면 칸 앞 통로 노드도 막힌 것으로 본다
4. **교착**: 서로 기다리는 원이 생기면 우선순위가 낮은 로봇이 (a) 다른 길로 다시 계획, 없으면 (b) 상대 길 밖의 가까운 빈 노드로 비켜 선다

### MAPF (`mapf.py`, `FM_PLANNER=mapf`)
- CBS: 로봇마다 시공간 A* → 충돌(같은 시각 같은 노드 · 자리바꿈 · 정원 1 구역)을 찾으면 둘로 나눠 다시 계획 → 충돌이 없을 때까지
- 실행은 '통과 순서'만 지킨다: 노드 · 구역마다 계획상 먼저 갈 로봇이 지나가기 전까지 기다림 (ADG)
- 노드 예약은 그대로 안전장치. 교착이 나면 그 상황은 예약 방식으로 풀고 다시 계획

### 로봇과 주고받기 (`ros_driver.py`)
| 방향 | 이름 | 종류 |
|---|---|---|
| 로봇 → FM | `/mateN/battery_status` | 토픽 BatteryStatus |
| 로봇 → FM | `/mateN/robot_pose` | 토픽 RobotPose |
| 로봇 → FM | `/mateN/robot_event` | 토픽 RobotEvent (READY 면 초기 위치를 보냄) |
| FM → 로봇 | `/mateN/navigate_through_poses` | Nav2 액션 (노드 순서) |
| FM → 로봇 | `/mateN/dock` | 액션 |
| FM → 로봇 | `/mateN/initialpose` | 토픽 (충전소 C{N} 자리 · 방향) |
| FM → 로봇 | `/mateN/display` · `/mateN/follow_cmd` | 토픽 |

메시지 정의: `Hardware/Mate/farmmate/src/farmmate_msgs` (로봇 배포 브랜치 `deploy/mate` 에도 들어가도록 여기 둠)

### HTTP (`api.py`)
`GET /config` · `POST /tasks` · `DELETE /tasks/{id}` · `POST /tasks/{id}/stop_done` · `POST /tasks/{id}/follow` · `GET /state` · `GET /logs`
(형식은 `Shared/API/interface_spec_v5.md`)

## 문제 해결

| 증상 | 해결 |
|---|---|
| 로봇이 "끊김" | 로봇 `start.sh` · `ROS_DOMAIN_ID` 확인 → `Deploy/check/pc_check.sh mateN` |
| 작업이 배정되지 않음 | 로봇이 충전소에서 위치를 잡았는지, 배터리가 충분한지 |
| 로봇끼리 서로 기다리며 멈춤 | 기록(`Deploy/run/trace_*.jsonl`)의 `WAIT` · `DEADLOCK` 확인 |
