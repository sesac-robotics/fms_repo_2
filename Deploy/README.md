# Deploy

스마트팜 시스템의 실행 환경 구성 및 배포를 관리합니다.

서버와 디바이스의 설치, 실행, 배포 자동화를 위한 설정 파일과 스크립트를 포함합니다.

Docker 및 서비스 실행에 필요한 설정을 관리합니다.

관제 PC 에서 관제를 켜고(`start.sh`) 로봇 값을 확인하는(`pc_check.sh`) 스크립트와, 실행용 Docker 이미지. 명령은 레포 맨 위에서 실행한다.

| 파일 | 하는 일 |
|---|---|
| `start.sh` | 관제 켜기 (FM 서버 + Web 서버) |
| `check/pc_check.sh` | 로봇이 보내는 값 확인 (듣기만) |
| `docker/Dockerfile` | ROS 2 Jazzy 실행 이미지 `fms-jazzy` |

## 순서
```
처음 한 번   docker build -t fms-jazzy Deploy/docker           Jazzy 가 없는 PC, 또는 pc_check 를 쓸 때
매번      ①  로봇에서  ~/mateN/start.sh                          로봇 먼저
          ②  Deploy/check/pc_check.sh mateN                      (선택) 값이 오는지
          ③  ROS_DOMAIN_ID=10 ROBOTS=1,2 Deploy/start.sh          관제 켜기
```

---

## start.sh

### 실행
```bash
ROS_DOMAIN_ID=10 ROBOTS=1,2 Deploy/start.sh
```

| 화면 | 주소 |
|---|---|
| 작업자 · 관리자 | `http://farmmate.local:8000` (로그인 화면에서 탭 선택) |
| 관리자 바로 가기 | `http://farmmate.local:8000/index.html?server=1#admin` |

이름 주소가 안 열리면 `farmmate.local` 대신 켤 때 나오는 관제 PC IP 로 실행. 끄기는 `Ctrl+C`.

| 환경 변수 | 기본값 | 뜻 |
|---|---|---|
| `ROBOTS` | (필수) | 켠 로봇 번호 (1 ~ 4), 쉼표로 구분 |
| `ROS_DOMAIN_ID` | `10` | 로봇 `mate.env` 와 같은 번호 |
| `ADMIN_KEY` | `start.sh` 안 | 관리자 로그인 키. 배포할 때는 바꾼다 |
| `MAP_DIR` | `Shared/Config/farm_map` | 지도 폴더 (`course_graph.json` · `farm_data.js` · 지도 그림) |
| `WEB_HOST` | `0.0.0.0` | 접속 허용 범위 (`127.0.0.1` 이면 이 PC 만) |
| `WEB_PORT` · `FM_PORT` | `8000` · `8100` | 포트 |
| `FMS_NAME` | `farmmate` | 이름 주소 → `http://<FMS_NAME>.local:8000` |
| `RUN_MODE` | (자동) | `docker` 면 Jazzy 가 있어도 Docker 로 |

### 동작
```
로봇 ──ROS 2── FM 서버 :8100 ──HTTP── Web 서버 :8000 ── 브라우저
```
ROS 2 Jazzy 가 있으면 PC 에서 바로, 없으면 Docker 이미지 `fms-jazzy` 안에서(`--net=host`) 다음을 한다.
1. 파이썬 환경 `.venv` 가 없으면 만든다 (fastapi · uvicorn · httpx · scipy, 처음 한 번 약 30초)
2. 포트가 비어 있는지 확인
3. 이름 주소 알림: avahi 로 `farmmate.local = 이 PC IP` 를 와이파이에 알림 (끄면 같이 꺼짐)
4. `Hardware/Mate/farmmate/src/farmmate_msgs` 빌드
5. `Servers/FM/main.py` · `Servers/Web/server.py` 실행

기록은 `Deploy/run/` (FM 송수신 `trace_*.jsonl` · 계정 `web.db`, git 제외).

---

## check/pc_check.sh

### 실행
```bash
Deploy/check/pc_check.sh mate2
```
도메인을 바꾸려면 `ROS_DOMAIN_ID=12` 를 앞에 붙인다.

### 동작
항상 Docker 이미지 `fms-jazzy` 안에서 `farmmate_msgs` 를 빌드한 뒤, 로봇에 아무것도 보내지 않고 듣기만 한다.
1. 도메인에서 보이는 로봇과 topic 수
2. 이름표(`/mateN`) 없이 나온 topic (없어야 정상)
3. `/mateN/battery_status` 1번
4. `/mateN/robot_pose` 1번 (12초 안에 안 오면 `12초 동안 안 옴`)

정상 예 (mate2, 일부 결과):
```
== 도메인 10 에서 보이는 로봇 (topic 수)
     69 mate2
== 이름이 안 붙고 샌 topic (없어야 정상)
== /mate2/battery_status
robot_id: 2
percent: 100.0
== /mate2/robot_pose
robot_id: 2
localized: true
x: 2.15
y: 2.5
```

---

## docker/Dockerfile

```bash
docker build -t fms-jazzy Deploy/docker      # 처음 한 번
```
`osrf/ros:jazzy-desktop-full` + Nav2 · ros_gz · 한글 폰트 · python3-venv.
`start.sh` 는 Jazzy 가 없는 PC 에서, `pc_check.sh` 는 항상 이 이미지를 쓴다.
