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
| `mapf_viz.py` | CBS 과정 (A* 경로 · 충돌 · 최종 경로) 을 RViz 로 (`/fm/mapf`) |
| `aisle.py` | 창고 통로 규칙: 비켜 지나가기 · 빈 쪽 도킹 · 돌 자리 없으면 대기 |
| `footprint.py` | 로봇 몸 모양 + 로봇 지도로 '이 자리 · 방향이면 벽에 닿나' |
| `graph_path.py` | 그래프 선을 따라 촘촘한 경로 (`FM_NAV=follow` 일 때) |
| `ros_driver.py` | 로봇과 ROS 2 통신 |
| `camera.py` | 카메라 · CCTV 영상 받기 (UDP) |
| `ai_client.py` | 시설물 및 추종 AI에 사진 보내기 (`AI_URL`) |
| `strawberry_patrol.py` | 순찰 구역 경계의 세션·카메라 제어 및 확정 결과 수집 |
| `strawberry_archive.py` | 딸기 검사 이력, 객체 결과와 관측 이미지의 관제 DB 저장 및 조회 |
| `db.py` · `FM.sql` | 관제 SQLite 초기화 및 조회 (`run/FM.db`) |
| `trace_log.py` | 주고받은 내용 기록 |
| `testbed_graph.json` | 기본 그래프 (테스트베드) |
| `map/` | 관제 지도. `course_graph.json`에는 FM 그래프, `farm_data.js`에는 Web 지도 데이터, `scan.png`와 `map_farm_1cm`에는 지도 이미지가 있다. 순찰 순서 원본은 `patrol_routes.json` |
| `fms.sh` | 관제 켜기 (FM + Web): `ROS_DOMAIN_ID=10 Servers/FM/fms.sh 1 2` (로봇 번호, 집 = CN, `5:C2` 로 바꿈). Jazzy 없는 PC 는 먼저 `docker build -t fms-jazzy Deploy/docker` |
| `rviz.sh` · `fleet_rviz.py` | RViz 로 보기: `ROS_DOMAIN_ID=10 Servers/FM/rviz.sh 1 2` |
| `run/` | `FM.db` (관제 DB) · `web.db` (로그인) · 기록 (git 제외) |

## 실행

보통은 `Servers/FM/fms.sh` 가 Web 서버와 같이 켠다. 따로 켜려면:
```bash
cd Servers/FM && ROBOTS=1,2 ROS_DOMAIN_ID=10 python3 main.py
```
| 환경 변수 | 기본값 | 뜻 |
|---|---|---|
| `ROBOTS` | `1` | 켠 로봇 번호 |
| `FM_PORT` | `8100` | HTTP 포트 (`127.0.0.1` 만) |
| `FM_GRAPH` | `map/course_graph.json` | 그래프 파일 (fms.sh 는 `MAP_DIR/course_graph.json`) |
| `TRACE` | 없음 | 기록 파일 (JSONL) |
| `FM_PLANNER` | `mapf` | 교통 방식: `mapf` CBS 로 미리 계획 (기본) · `reserve` 노드 예약만 |
| `CAM_PORT` | `5000` | 카메라 영상 받는 UDP 포트 |
| `FM_NAV` | `poses` | 로봇에 보내는 방식: `poses` 노드 순서 (navigate_through_poses) · `follow` 촘촘한 경로 (FollowPath) |
| `FM_RETRY_MAX` | `5` | 이동 · 도킹이 연달아 이만큼 실패하면 멈추고 관리자 알림 ([충전소로 복귀] 로 풂). `0` = 제한 없음 |
| `FM_UTURN_BAN` | `1` | 좁은 곳(고랑 등)에서 로봇 뒤쪽으로 출발하는 길을 주지 않음 (지도상 제자리로 못 돌 때). `0` = 끔 |
| `FM_PATROL_FLOW` | `1` | 순찰: 지점에서 서지 않고 이어서 감 (지난 지점은 '점검 완료'). `0` = 지점마다 서서 AI 점검 |
| `STRAWBERRY_AI_URL` | 미설정 | 딸기 AI HTTP 주소. 설정 시 순찰 연동, 세션 API 프록시와 딸기 UDP 릴레이 활성화 |
| `STRAWBERRY_RELAY_BIND`, `STRAWBERRY_RELAY_PORT` | `0.0.0.0`, `5100` | 딸기 릴레이 수신 주소와 UDP 포트 |
| `STRAWBERRY_AI_HOST`, `STRAWBERRY_AI_PORT` | AI URL의 호스트, `5101` | 딸기 AI 영상 수신 주소와 UDP 포트 |
| `STRAWBERRY_SPEED_PERCENT` | `0` | 재배지에서 순찰 중인 차량의 Nav2 속도를 기본값의 1~100%로 제한. `0`은 사용 안 함 |
| `FM_STRAWBERRY_MAP` | 그래프의 옆 파일 `strawberry_inspection.json` | 랙·면 및 방향성 검사 구간 설정. Docker에서는 컨테이너에서 읽을 수 있는 경로 사용 |

### 딸기 검사 순찰

FM과 AI가 별도 PC라면 FM의 HTTP 주소와 UDP 목적지에 각각 같은 AI 호스트를 지정한다. 차량과 FM은 기존 ROS 도메인 설정을 사용한다.

```bash
STRAWBERRY_AI_URL=http://farmmate-ai.local:8200 \
STRAWBERRY_AI_HOST=farmmate-ai.local \
  Servers/FM/fms.sh 3
```

FM은 `ALL` 순찰이 그래프의 `farm` 구역에 진입할 때 세션을 자동 생성한다. 현재 경계는 진입 `O1 → F2E`, 이탈 `F2E → O1`이다. 차량에서 `/mate3/strawberry_udp_sender/enable`을 제공하도록 [차량 송신기를 실행한다](../AI/docs/DEPLOYMENT.md). 운영자는 관리자 GUI에서 순찰을 요청하고 모니터링과 순찰 이력을 확인한다.

예를 들어 `STRAWBERRY_SPEED_PERCENT=80`을 FM 실행 환경에 추가하면 순찰 차량은 `farm` 진입부터 기본 Nav2 속도의 80%로 주행한다. AI와 카메라가 준비되는 동안에도 제한이 적용되고, 구역 이탈이나 순찰 종료·취소 시 기본 속도로 돌아간다.

FM은 진입·이탈과 임무 상태를 기존 관제 루프에서 읽고, HTTP·ROS 제어와 결과 수집은 별도 스레드에서 처리한다. 미배정 임무를 취소하면 검사 세션이 없다. 검사 중 관리자 복귀나 임무 종료는 진행 중인 검사도 종료한다. 최종 결과와 이미지가 저장되면 FM DB로 보고서를 조회할 수 있다. API 순서 및 저장 상태는 [딸기 AI 연동 가이드](../AI/docs/INTEGRATION_GUIDE.md)에 있다.

관리자 순찰 보고서는 한 임무의 저장된 모든 검사 세션을 읽어 농장 전체, 랙, 면, 위치 미분류를 집계한다. 랙 또는 면의 지도 버튼은 해당 관측 방향을 기존 보고서 지도에 표시한다. DB에는 객체별 랙·면과 세션의 지도 설정·면별 처리 프레임 수를 저장한다. 랙별 결과표와 농장 전체 결과표는 조회할 때 계산한다.

`map/strawberry_inspection.json`에는 운영 지도에서 도출한 후보 구간이 있다. 현장에서 왼쪽 카메라 시야, 로봇과 FM 지도 정합, 랙 이름을 확인한 환경에서만 설정 사본을 `verified: true`로 활성화한다. `ALL` 순찰은 재배지 중앙 통로를 양방향으로 지나 네 면의 후보 관측 방향을 포함한다. [관측 구간과 방향](../AI/docs/INTEGRATION_GUIDE.md#랙과-면의-관측-구간)

`course_graph.json`과 두 `farm_data.js`에는 기존 지도 생성 도구의 출력이 들어 있다. 해당 도구는 이 저장소에서 관리하지 않는다. 순찰 순서를 바꿀 때는 `Servers/FM/map/patrol_routes.json`을 편집한 다음 저장소 루트에서 동기화한다. 동기화는 기존 그래프에서 연속 지점의 간선 연결을 검사하고 FM과 Web에 순찰 데이터만 반영한다.

```bash
python3 Servers/FM/map/sync_patrol_routes.py
python3 Servers/FM/map/sync_patrol_routes.py --check
```

## 구현

### 작업 진행 (`manager.py`)
```
요청(TK) → 배정 → 이동 → 도킹 → 사람 기다림(SD) → 다음 지점 → … → 완료 → 충전소
```
- 계정 · 작업 · 들를 곳 · 로봇 기록 · 로봇 현황은 `run/FM.db` (SQLite, `FM_DB` 로 바꿈)에 저장. 처음 켤 때 예전 `web.db` 계정을 번호 그대로 옮김
- 작업 진행은 메모리에서 돈다: 관제를 다시 켜면 끝나지 않은 작업은 DB 에서 `CANCELED`, 작업 번호는 DB 마지막 번호 뒤로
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
- 같은 칸 수면 거리(m)가 짧은 길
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

### 카메라 영상 (`camera.py`, VF)
로봇 카메라 · CCTV 가 JPEG 를 조각내 UDP `CAM_PORT` 로 보낸다 (지금 초당 2장). 조각마다 머리말 10바이트 (big-endian) + JPEG 조각 (최대 1400바이트):

| 바이트 | 이름 | 뜻 |
|---|---|---|
| 1 | `source` | 0 로봇 카메라 · 1 CCTV |
| 1 | `cam_id` | 로봇 번호 · CCTV 번호 |
| 4 | `frame_id` | 사진 번호 (1장마다 +1) |
| 2 | `chunk_idx` | 몇 번째 조각 (0부터) |
| 2 | `chunk_count` | 모두 몇 조각 |

- 같은 `frame_id` 조각을 모아 한 장으로. 0.3초 안에 다 안 오면 버림. 카메라마다 마지막 사진만 둔다
- 받은 것 확인: `curl localhost:8100/cameras` (받은 장수 · 버린 장수 · 마지막 사진 나이)

### HTTP (`api.py`)
`GET /config` · `POST /tasks` · `DELETE /tasks/{id}` · `POST /tasks/{id}/stop_done` · `POST /tasks/{id}/follow` · `GET /state` · `GET /logs` · `GET /camera/{robot|cctv}/{id}` (MJPEG) · `GET /camera/{robot|cctv}/{id}/latest.jpg` · `GET /cameras` · `GET /history` · `POST /users/login` · `GET|POST /users` · `PATCH|DELETE /users/{id}`
(형식은 `Shared/API/interface_spec_v5.md`)

## 문제 해결

| 증상 | 해결 |
|---|---|
| 로봇이 "끊김" | 로봇 `start.sh` · `ROS_DOMAIN_ID` 확인  |
| 작업이 배정되지 않음 | 로봇이 충전소에서 위치를 잡았는지, 배터리가 충분한지 |
| 카메라 화면이 "영상 없음" | `curl localhost:8100/cameras` 에 그 카메라가 있는지. 없으면 보내는 쪽 IP · 포트, 방화벽 `sudo ufw allow 5000/udp` |
| 로봇끼리 서로 기다리며 멈춤 | 기록(`Servers/FM/run/trace_*.jsonl`)의 `WAIT` · `DEADLOCK` 확인 |
