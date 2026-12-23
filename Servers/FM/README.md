# FM 서버 (관제)

여러 로봇에게 **작업을 나눠 주고, 길을 정하고, 서로 막히지 않게 조정**하는 서버입니다. 로봇은 전체 작업을 모릅니다. FM 서버가 로봇의 위치와 주행 결과를 받아 다음에 할 일을 하나씩 보냅니다.

![로봇 4대를 동시에 관제하는 화면](../../Docs/images/control_gui.gif)

- **언어와 도구:** Python, FastAPI, ROS 2 Jazzy, SQLite, SciPy
- **관제 대상:** Pinky Pro 최대 4대
- **지도:** 지점 59개, 길 64개로 된 그래프

## 전체 흐름

```mermaid
flowchart LR
    W[Web 서버] -- 작업 요청 --> Q[대기 작업]
    subgraph FM 서버
        Q --> A[1. 작업 배정<br/>우선순위 · 헝가리안]
        A --> P[2. 경로 계획<br/>A* · CBS]
        P --> T[3. 교통 관리<br/>예약 · 교착 해소]
    end
    T -- 이동 · 도킹 명령 --> R[로봇]
    R -- 위치 · 배터리 · 결과 --> T
```

작업은 `WAITING`(대기) → `ASSIGNED`(배정) → `IN_PROGRESS`(수행) → `COMPLETED`(완료) 순서로 진행됩니다. 중간에 끝나면 `CANCELED` 또는 `FAILED`가 됩니다.

## 핵심 기술

### 1. 작업 배정

**먼저 할 작업 정하기**

- 급한 작업부터 배정합니다: 추종 > 상하차 > 순찰
- 급한 작업에 한 번 밀릴 때마다 우선순위가 한 단계 오릅니다(에이징). 순찰처럼 덜 급한 작업도 계속 밀리지 않습니다.

**맡을 로봇 정하기**

작업을 마치고 충전소에 돌아왔을 때 배터리가 30% 이상 남는 로봇만 후보로 둡니다. 그중에서 **작업 장소까지 가는 거리의 합이 가장 작은 조합**을 헝가리안 알고리즘으로 찾습니다.

| 방식 | 배정 기준 | 특징 |
|---|---|---|
| FIFO | 먼저 온 작업부터 | 가장 단순함 |
| Greedy | 거리가 가장 짧은 짝부터 | 전체 거리가 최소라는 보장이 없음 |
| **헝가리안 (채택)** | 거리의 합이 최소인 조합 | 전체 거리가 항상 최소 |

- 거리는 직선이 아니라 로봇이 실제로 다니는 그래프의 길이입니다.
- 충전소로 돌아가던 로봇도 새 작업을 맡을 수 있습니다.

### 2. 경로 계획

먼저 로봇마다 A\*로 가장 짧은 길을 찾습니다.

<img src="../../Docs/images/astar.gif" alt="충전소에서 선반까지 최단 경로를 찾는 모습" width="420">

여러 대가 움직이면 길이 겹칠 수 있습니다. **CBS(Conflict-Based Search)** 는 같은 시각에 같은 지점에 있거나 서로 마주치는 곳을 찾고, 그 충돌만 피하도록 다시 계획합니다.

| 기다리기 | 돌아가기 |
|---|---|
| ![교차점에서 한 로봇이 기다리는 모습](../../Docs/images/cbs_wait.gif) | ![정면 충돌을 피해 한 로봇이 돌아가는 모습](../../Docs/images/cbs_detour.gif) |

급한 작업(추종 > 상하차 > 순찰)을 맡은 로봇일수록 기다리는 비용을 크게 잡아 덜 기다리게 합니다. 0.5초 안에 계획을 찾지 못하면 CBS 없이 다음 단계의 예약만으로 움직입니다.

### 3. 교통 관리

실제 로봇은 계획보다 늦거나 빠릅니다. 그래서 계획이 있어도 **지점을 예약한 로봇만** 들어갈 수 있습니다.

- **지점 예약:** 앞의 지점 2개를 예약하며 갑니다. 지점 하나에는 로봇 한 대만 있을 수 있습니다.
- **구역 잠금:** 좁은 길처럼 비켜설 수 없는 곳은 구역으로 묶어 들어갈 수 있는 대수를 제한합니다.
- **통과 순서:** 먼저 지나가기로 계획한 로봇이 지나갈 때까지 기다립니다.

그래도 서로 기다리며 멈추면(교착) 로봇마다 **비켜 주는 비용**을 계산합니다. 비용은 비켰다가 돌아오는 거리에 작업의 급한 정도 같은 가중치를 더한 값이고, 가장 작은 로봇이 비켜 줍니다.

<img src="../../Docs/images/deadlock.gif" alt="서로 막힌 두 로봇 중 하나가 비켜 주는 모습" width="420">

### 4. 문제가 생겼을 때

| 상황 | 처리 |
|---|---|
| 이동이나 도킹 실패 | 2초 뒤 다시 명령합니다. 연속으로 5번 다시 해도 안 되면 멈추고 관리자에게 알립니다. |
| 로봇 통신 끊김 | 위치나 배터리가 3초 넘게 오지 않으면 화면에 표시하고 새 작업을 주지 않습니다. |
| 서 있는 로봇에 막힘 | 4초 넘게 기다리면 다른 길을 찾습니다. |
| 관제 서버 재시작 | 끝나지 않은 작업은 DB에 취소로 남기고, 작업 번호는 이어서 씁니다. |

## 파일 구조

| 파일 | 하는 일 |
|---|---|
| `main.py`, `fms.sh` | 서버 실행 |
| `api.py` | Web 서버의 요청을 받는 HTTP API |
| `manager.py` | 작업 진행과 로봇 상태 관리 |
| `allocator.py` | 작업 배정 |
| `navgraph.py` | 지도 그래프, A\* |
| `mapf.py` | CBS |
| `traffic.py` | 예약, 구역 잠금, 교착 해소 |
| `aisle.py`, `footprint.py` | 창고 통로 규칙, 로봇 크기로 벽 충돌 검사 |
| `ros_driver.py`, `graph_path.py` | 로봇과 ROS 2 통신, 촘촘한 경로 만들기 |
| `camera.py` | 카메라와 CCTV 영상 수신 |
| `site_io.py`, `cctv_events.py` | 재배지 환경 제어, CCTV 탐지 수신 |
| `ai_client.py` | AI 서버에 사진 전달 |
| `strawberry_archive.py`, `strawberry_report.py` | 딸기 검사 결과 저장, 보고서 |
| `db.py`, `FM.sql` | 관제 DB |
| `trace_log.py` | 로봇과 주고받은 내용 기록 |
| `rviz.sh`, `fleet_rviz.py`, `mapf_viz.py` | RViz로 경로와 예약 상태 보기 |
| `map/` | 지도와 그래프 |

실행하면 `run/` 폴더에 관제 DB, 로그인 기록, 통신 기록이 생깁니다. 이 폴더는 git에 올리지 않습니다.

## 실행

Ubuntu 24.04와 ROS 2 Jazzy가 필요합니다. Jazzy가 없는 PC에서는 먼저 Docker 이미지를 만듭니다.

```bash
docker build -t fms-jazzy Deploy/docker
```

로봇을 충전소에 놓고 [로봇 프로그램](../../Hardware/Mate/farmmate/README.md)을 켠 뒤, 저장소 맨 위에서 실행합니다.

```bash
ROS_DOMAIN_ID=10 Servers/FM/fms.sh 1 2      # mate1, mate2
ROS_DOMAIN_ID=10 Servers/FM/fms.sh 1 5:C2   # mate5는 충전소 C2 사용
```

Web 서버도 함께 켜지고, 접속 주소는 터미널에 나옵니다. 끌 때는 `Ctrl+C`를 누릅니다. 로봇 없이 화면만 보려면 [GUI 문서](../../GUI/README.md#실행)를 참고하세요.

RViz로 경로와 예약 상태를 볼 수도 있습니다.

```bash
ROS_DOMAIN_ID=10 Servers/FM/rviz.sh 1 2
```

<details>
<summary>환경 변수</summary>

| 이름 | 기본값 | 뜻 |
|---|---|---|
| `ROBOTS` | `1` | 로봇 번호 (`fms.sh`는 실행할 때 적은 번호) |
| `FM_PORT` | `8100` | HTTP 포트. 같은 PC에서만 접속할 수 있습니다. |
| `MAP_DIR` | `map/` (`fms.sh`) | 지도 폴더 |
| `FM_PLANNER` | `mapf` | `mapf`: CBS 사용, `reserve`: 예약만 사용 |
| `FM_LOOKAHEAD` | `2` | 한 번에 예약할 지점 수 |
| `FM_LINK` | `cmd` | `cmd`: 로봇이 주행과 도킹을 맡음, `nav2`: FM이 Nav2를 직접 호출 |
| `FM_RETRY_MAX` | `5` | 다시 시도할 횟수. `0`이면 제한 없음 |
| `FM_BATTERY_OK` | `80` | 충전을 마치는 배터리(%) |
| `FM_PATROL_FLOW` | `1` | 순찰 지점에서 서지 않고 이어 가기. `0`이면 지점마다 정지 |
| `AI_URL` | `http://farmmate-ai.local:8200` (`fms.sh`) | AI 서버 주소. 빈 값이면 AI 없이 실행 |
| `CAM_PORT` | `5000` | 카메라 영상을 받는 UDP 포트 |
| `FARM_IO`, `CCTV` | `1` | `0`이면 재배지 장치 또는 CCTV 연동을 끔 |
| `FM_CLIMATE` | `27,26,30,28,10,12` | 지붕 열기·닫기, 에어컨 켜기·끄기, 히터 켜기·끄기 온도(°C) |
| `TRACE` | `run/` 아래 파일 (`fms.sh`) | 통신 기록 파일 |

</details>

## 통신

### 로봇 (ROS 2)

`N`은 로봇 번호입니다. 메시지는 [`farmmate_msgs`](../../Hardware/Mate/farmmate/src/farmmate_msgs)에 있습니다.

| 방향 | 토픽 | 내용 |
|---|---|---|
| 로봇 → FM | `/mateN/robot_pose`, `/mateN/battery_status` | 위치, 배터리 |
| 로봇 → FM | `/mateN/robot_event` | 준비 완료 등 로봇에서 생긴 일 |
| 로봇 → FM | `/mateN/move_status` | 명령 수락, 지점 통과, 도착, 실패 |
| 로봇 → FM | `/mateN/follow_status` | 추종 상태 |
| FM → 로봇 | `/mateN/move_cmd` | 지나갈 지점과 도킹할 칸 |
| FM → 로봇 | `/mateN/follow_cmd` | 추종 시작, 대상 위치, 정지 |
| FM → 로봇 | `/mateN/initialpose`, `/mateN/display` | 시작 위치, LCD 표시 |

<details>
<summary>카메라 영상 형식 (UDP)</summary>

JPEG 한 장을 1,400바이트 이하로 나눠 보냅니다. 조각마다 앞에 10바이트 정보(big-endian)가 붙습니다.

| 크기 | 이름 | 뜻 |
|---|---|---|
| 1 | `source` | 0: 로봇 카메라, 1: CCTV |
| 1 | `cam_id` | 로봇 또는 CCTV 번호 |
| 4 | `frame_id` | 사진 번호 |
| 2 | `chunk_idx` | 조각 번호 (0부터) |
| 2 | `chunk_count` | 전체 조각 수 |

0.3초 안에 조각이 다 모이지 않으면 그 사진은 버립니다. 수신 상태는 `curl localhost:8100/cameras`로 확인합니다.

</details>

### Web 서버 (HTTP)

| 주소 | 내용 |
|---|---|
| `GET /state` | 로봇, 작업, 알림의 현재 상태 |
| `POST /tasks`, `DELETE /tasks/{id}` | 작업 요청, 대기 작업 취소 |
| `POST /tasks/{id}/stop_done`, `POST /tasks/{id}/follow` | 상하차 완료, 추종 조작 |
| `POST /robots/{id}/home` | 충전소로 복귀 |
| `GET /logs`, `GET /history` | 로그, 지난 작업 |
| `GET /camera/{robot\|cctv}/{id}` | 카메라 영상 |

전체 목록은 `api.py`에 있습니다.

## 관제 DB

SQLite 파일 하나(`run/FM.db`)에 표 9개를 둡니다.

| 표 | 내용 |
|---|---|
| `UserInfo` | 작업자 계정 |
| `RobotInfo` | 로봇의 마지막 상태 |
| `TaskInfo`, `RequestStop` | 작업과 들를 지점 |
| `RobotLog` | 로봇이 한 일의 기록 |
| `StrawberrySession`, `StrawberryObject`, `StrawberryImage` | 딸기 검사 결과 |
| `CctvEvent` | CCTV 탐지 기록 |

## 한계

- 배터리 소모율은 가정한 값(1 m에 0.5%)이라 실제 로봇으로 재서 맞춰야 합니다.
- 진행 중인 작업은 메모리에 있어서, 서버를 다시 켜면 이어서 할 수 없습니다.

## 문제 해결

| 증상 | 확인할 것 |
|---|---|
| 로봇이 "끊김"으로 나옴 | 로봇 프로그램이 켜져 있는지, `ROS_DOMAIN_ID`가 같은지 |
| 작업이 배정되지 않음 | 로봇이 충전소에서 위치를 잡았는지, 배터리가 충분한지 |
| "영상 없음"이 나옴 | `curl localhost:8100/cameras`에 카메라가 있는지, 방화벽이 열려 있는지 (`sudo ufw allow 5000/udp`) |
| 로봇끼리 기다리며 멈춤 | `run/trace_*.jsonl`에서 `WAIT`, `DEADLOCK` 기록 |
