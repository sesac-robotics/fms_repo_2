> 과거 설계 기록: 사람 모드와 extras 파일은 이 브랜치에서 제외했다. 아래의 관련 경로는 당시 기록이다.

# 공통 명세 (사람 / 사진 모드)

두 모드가 같이 쓰는 것: 코드 구조, 로그 읽는 법, 옵션 전체, 실행 환경. 모드별 동작은 `SPEC_person.md`, `SPEC_photo.md`.

## B. 코드 구성

> 12-16부터 모드별 폴더(`person/`, `photo/`)로 나뉘었다. 이 문서는 두 폴더에 같은 내용으로 있다. `nav.py`, `nav_map.*`, `nav2_follow.yaml`은 사진 폴더에만, `vfh.py`는 사람 폴더에만 있고, `fsm.py`·`config.py`·`main.py`는 폴더마다 자기 모드 부분만 남겼다.

12-11 구조 정리: 한 파일(`chase.py`)에 몰려 있던 코드를 기능별로 나눔. 동작은 그대로 (가짜 세계 35개 상황에서 명령·출력·CSV 프레임 단위로 원본과 같음, `tests/`). 원본은 노트북 `pf_v2/backup_before_split/`.

| 파일 | 하는 일 |
|---|---|
| `main.py` | 구동만: 옵션 → 모델·ROS·카메라 → 매 프레임(검출 → `fsm.step` → 발행 → 기록) → 종료 시 정지 |
| `config.py` | 옵션 전부 (사람 기본값, 사진 모드 `PHOTO`에서 바뀌는 값), 속도 상한 |
| `fsm.py` | 상태 머신: `find` 대상 찾기, `seen_at`, `lost`, `follow` (사진: Nav2 목표 / 사람: 카메라 + VFH 회피), `reset`(서버 명령), `pursue`, `search`, `guard` 안전, `step` |
| `vision.py` | 박스 판정, FOLLOW 속도 `command`, 방향·거리 `observe`, 옷 색 |
| `sensors.py` | LiDAR·odom, 안전 검사 `block`, 제자리 회전 충돌 검사 `turn_blocked` |
| `nav.py` | Nav2 목표·제자리 회전(Spin)·취소 (사진 모드) |
| `fms_link.py` | 서버(FMS) 연결 `--fms N` (J절) |
| `vfh.py` | VFH LiDAR 장애물 회피 (사람 폴더만) |
| `recorder.py` | 브라우저 화면 글자·터미널 출력 |
| `run_log.py` | **실험용** CSV·1초 스냅샷 → `logs/`. git에 안 올림 (`.gitignore`), 지우면 기록만 안 함 |
| `viewer.py` | 브라우저 화면 (`--view`) |
| `ncnn_adapter.py` | YOLO (팀원 코드, 수정 없음) |
| `nav_map.launch.py`, `nav_map.yaml` | 사진 모드(필수): 저장된 맵 + AMCL + Nav2 |
| `extras/nav_mapless.*`, `extras/nav_slam.*`, `extras/slam_params.yaml` | 사람 모드 Nav2 시험용 (보류, 지금 안 씀) |
| `extras/usage.py` | CPU·메모리·온도 기록 (필요할 때 따로 실행) |
| `tests/` | `run_tests.sh` 회귀 시험, `sim_world.py` 가짜 세계, `golden.sha256` 기준값, `make_code_md.py` CODE.md 생성 |
| (노트북만) `run_v2.sh`, `check_v2.py`, `relay_ns.py`, `mate5.yaml` | 팀원 원본 V2 재현용 |
| (삭제) `approach.py`, `photo_chase.py`, `chase.py` | → `vision.py`, `config.PHOTO`(`--mode photo`), `main.py`+`fsm.py` 등으로 나눔 |

### 로봇에 올리는 방법 (mate2, 폴더 하나)
- 노트북 `~/farm_nav2/pf_v2/make_bundle.sh` → `~/pf_deploy/person_follow/` (= `pf/` 폴더 + YOLO 모델 + 맵, 약 10MB). 팀원 저장소 없이 돈다.
- 로봇에서 `bash setup.sh` 1회 (폴더 안 `venv`에 ncnn 설치) → `./run.sh person|photo [--drive] [--view 8080]`
- 로그·스냅샷은 폴더 안 `logs/`에 쌓인다 (`run_log.py`가 있을 때, 실험용. git에는 `run_log.py`·`logs/` 안 올림).

| 단계 | 언제 | 어디서 |
|---|---|---|
| `make_bundle.sh` → 로봇에 복사 | 노트북에서 코드를 고쳤을 때 | 노트북 |
| `bash setup.sh` | 로봇에 처음 올렸을 때 1회 | mate2 |
| `./run.sh …` | **추종할 때마다** | mate2 |

**사용법 표기 읽는 법:** `person|photo` = 둘 중 하나를 골라 씀(필수). `[--drive]` = 넣어도 되고 빼도 되는 옵션, 괄호는 빼고 씀.

| 옵션 | 넣으면 | 안 넣으면 |
|---|---|---|
| `--drive` | 실제로 움직임 | 계산만, 안 움직임 (dry run) |
| (`--nav` 없어짐 12-12) | 사진 모드 = 항상 Nav2. `nav_map.launch.py` 먼저 실행, 안 떠 있으면 주행 거부 | 사람 모드 = 항상 VFH |
| `--view 8080` | 브라우저 화면 `http://mate2.local:8080` | 화면 없음 |

### 실행 명령 (한 줄씩 복사)

**① 준비: bringup (매번 먼저, 터미널 하나에서만)**
[mate2] LiDAR·바퀴·odom 켜기
```
export ROS_DOMAIN_ID=12 && source ~/pinky_pro/install/setup.bash && ros2 launch pinky_bringup bringup_robot.launch.xml
```

**② 사진 모드, dry run (안 움직임)**
[mate2] 카드를 잡는지, 화면 글자가 맞는지 확인
```
export ROS_DOMAIN_ID=12 && cd ~/person_follow && ./run.sh photo --view 8080
```

**③ (없어짐 12-13)** 사진 모드 VFH 주행은 없음 → 사진 모드 주행은 ④ (Nav2 필수, Nav2 없으면 주행 거부)

**④ 사진 모드, 주행 (Nav2, 맵 안)**
[mate2] 먼저 맵 + AMCL + Nav2 켜기 (①과 다른 새 터미널)
```
export ROS_DOMAIN_ID=12 && source ~/pinky_pro/install/setup.bash && cd ~/person_follow && ros2 launch ./nav_map.launch.py
```
[노트북] RViz에서 `2D Pose Estimate`로 시작 위치 1회 지정
```
export ROS_DOMAIN_ID=12 && rviz2
```
[mate2] 주행. 사진 모드는 따라가기·추격·찾기 전부 Nav2 (12-12)
```
export ROS_DOMAIN_ID=12 && cd ~/person_follow && ./run.sh photo --drive --view 8080
```

**⑤ 사람 모드, dry run (안 움직임)**
[mate2]
```
export ROS_DOMAIN_ID=12 && cd ~/person_follow && ./run.sh person --view 8080
```

**⑥ 사람 모드, 주행 (VFH)**
[mate2]
```
export ROS_DOMAIN_ID=12 && cd ~/person_follow && ./run.sh person --drive --view 8080
```

**⑦ 비상 정지 (프로그램이 죽었는데 로봇이 계속 움직일 때)**
[mate2]
```
export ROS_DOMAIN_ID=12 && ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist {}
```

**⑧ LiDAR가 죽었을 때 (`lidar_stale`가 계속 뜰 때)**
[mate2] 남은 LiDAR·bringup을 다 끄고 포트 확인 → ① 다시 실행
```
pkill -9 -f sllidar_node; pkill -9 -f pinky_bringup; sudo fuser -v /dev/ttyAMA0
```

### 한 프레임의 흐름 (`main.py` → `fsm.step`)
```
카메라 프레임 ─▶ YOLO(사람 박스들) ─▶ ① 대상 고르기 ─▶ ② 위치 기록 ─▶ ③ 상태별 명령 ─▶ ④ 안전 검사 ─▶ /cmd_vel
                                         (상태별 조건)    (방향+거리+odom)  (FOLLOW/PURSUE/SEARCH)  (LiDAR·지연)
```

### 핵심 코드
**① 따라가기 명령** (`vision.py: command`) — 카메라 박스 → 속도
```python
h, err = y2 - y1, (x1 + x2) / 2 - 0.5          # 박스 높이(거리 대용), 가로 중심 오차
ang = 0. if abs(err) < a.center_deadband else clamp(-a.k_ang * err, a.max_ang)   # 가운데로 회전
gap = a.stop_height - h                          # 목표 높이까지 남은 양
if gap <= a.height_deadband:   return 0., ang    # 도착
if abs(err) > 0.25:            return 0., ang    # 많이 벗어나면 회전 먼저
return min(a.max_lin, a.k_lin * gap), ang        # 멀수록 빠르게, 상한 max_lin
```

**② 대상 위치 측정** (`vision.py: observe`) — 박스 → (방향, 거리)
```python
bearing = -atan(((x1 + x2) / 2 - 0.5) * 640 / fx)          # 박스 중심 → 로봇 기준 각도
d_cam = person_height * fy / (h * 480)                       # 키 1.7m 가정 핀홀 모델
if not cut and 0.7*d_cam <= lidar(bearing ±3°) <= 1.3*d_cam:
    return bearing, lidar_value                              # 전신 + LiDAR 일치 → LiDAR
return bearing, d_cam                                        # 아니면 카메라
```

**③ 사라진 지점 계산** (`fsm.py: FSM.lost`) — odom 좌표에 고정
```python
px, py, pyaw = last['pose']                  # 마지막으로 본 순간의 로봇 위치
th = pyaw + last['bearing']                  # 대상의 실제(odom) 방향
goal = (px + (dist - arrive_dist) * cos(th), ...)   # arrive_dist 0 (12-12) = 마지막으로 본 위치 그대로
side = 왼쪽 if (직전 1초 동안 th 변화 > +2°) else 오른쪽 ...   # 사라진 쪽
```

**④ 다시 찾기** (`fsm.py: FSM.find`, `vision.py: appearance`) — 옷 색 비교
```python
sig = 상의·하의 영역의 Lab 중앙값 색          # appearance()
diff = 밝기는 절반 가중한 색 거리              # appearance_dist(), 같은 사람 4~10, 다른 물체 25+
if full_view(box) and diff < 15: 다시 잠금
```

**⑤-사진 FOLLOW = Nav2** (`fsm.py: FSM.follow`, 12-12)
```python
lin, ang = command(box)                                        # ① 그대로 (도착 판단용)
if 도착/가까움:  Nav2 목표 취소, 카메라 회전만                    # 카드를 화면 가운데
else:            목표 = 로봇에서 카드 방향 b로 (d − 0.25m) 지점     # d = 카메라 거리
                 0.5초마다 최대 한 번, Nav2가 멈췄거나 카드가 5cm 넘게 움직였을 때만 다시 보냄
                 속도는 Nav2가 냄 → guard가 상한·정면 정지·회전 검사 후 전달
```

**⑤-사람 FOLLOW 회피** (`fsm.py: FSM.follow`, 12-12, 사람 모드만) — 카메라 명령 + VFH
```python
lin, ang = command(box)                                        # ① 그대로
h, clr = vfh.choose(대상보다 10cm 넘게 가까운 점들, 목표=대상 방향 b)   # 대상·대상 너머 벽은 무시
if h is None:                     lin = 0                      # 틈 없음 (| no gap)
elif |h - b| > follow_dev(25°):   lin = 0                      # 너무 비켜야 함 → 대상 놓치지 않게 (| blocked toward target)
elif |h - b| > 5°:                ang = k_ang * h              # 비켜 감 (| avoid)
lin = min(lin, 0.5 * (clr - stop_dist))                        # 앞 빈 거리로 감속
```

**⑥ 제자리 회전 충돌 검사** (`sensors.py: turn_blocked`, 12-12) — 회전 중심(바퀴 축) 기준 몸 직사각형
```python
점 (LiDAR) → 바퀴 축 기준 (x + lidar_x, y);   이미 몸 안인 점은 버림
for 5°, 10°: 몸을 그만큼 돌렸을 때 (앞 4.2 / 뒤 7.6 / 좌우 7.7cm) + turn_margin 안에 점 있으면 → 막힘
# guard: 전진 < 0.01 인데 회전하려 하면 검사 → 막히면 회전 0 (| turn blocked)
# search: 막히면 반대쪽으로, 양쪽 다 막히면 WAIT
```

---
## G. 화면·터미널 로그 읽는 법 🆕

코드(`fsm.py`, `vision.py`, `sensors.py`, `recorder.py`)가 찍는 문구를 **전부** 그대로 적었다. 목록은 여기에만 있다 (12-12 코드 정리 때 `fsm.py` 맨 위 주석에서 옮김).

### G-1. 터미널 한 줄
예: `43.9s FOLLOW people=1 lin=0.030 ang=+0.00  approach h=0.16 | lidar_stale`

| 칸 | 뜻 |
|---|---|
| `43.9s` | 시작 후 시간 |
| `FOLLOW` | 상태 (WAIT / FOLLOW / PURSUE / SEARCH) |
| `people=1` | 이번 프레임에 사람으로 잡힌 박스 수 (넓은 박스 제거 후) |
| `lin=0.030` | 전진 속도 m/s (+앞, −뒤) |
| `ang=+0.00` | 회전 속도 rad/s (+왼쪽, −오른쪽) |
| 그 뒤 문구 | **이유** = 로봇이 지금 하는 행동 (대상의 움직임이 아님) |
| `\| …` | 안전 정지 사유 (G-4). 있으면 위 속도는 이미 0으로 바뀐 값 |

시작/끝에 한 번 찍히는 줄:
| 문구 | 뜻 |
|---|---|
| `DRIVE  max_lin=…` | 실제 주행 (`--drive`) |
| `DRY RUN (no publish)  max_lin=…` | 계산만, `/cmd_vel` 안 보냄 |
| `live view: http://<pinky-ip>:8080` | 브라우저 화면 주소 |
| `stopped (zero sent)` | 주행 종료, 정지 명령 보냄 |
| `dry run done` | dry run 종료 |

### G-2. 화면
| 표시 | 뜻 |
|---|---|
| 🟢 초록 박스 | 잠긴 대상 |
| 🔴 빨간 박스 | 사람으로 잡혔지만 대상 아님 (전신 아님 / 옷 색 다름 / 여러 명이라 고르지 않음) |
| 왼쪽 위 글자 | `시간 상태 이유` (터미널 이유와 같음) |
| `h=` | 박스 높이 ÷ 화면 높이. 사진 모드 h 0.48 ≈ 25cm(멈출 거리), 0.35 ≈ 34cm, 0.20 ≈ 60cm (`SPEC_photo.md` F-3) |

### G-3. 이유 문구 (상태별)
| 상태 | 문구 | 뜻 / 속도 |
|---|---|---|
| WAIT | (없음) 또는 `WAIT` | 대상 없음, 정지 |
| WAIT→FOLLOW | `locked (colour remembered)` | 처음 잠금, 옷 색 저장. **옷 색 비교 없이 잠김** |
| →FOLLOW | `relock from WAIT/PURSUE/SEARCH (colour diff N)` | 놓쳤다가 다시 잡음. N ≤ 15만 통과 |
| WAIT/PURSUE/SEARCH | `other person ignored (colour diff N)` | 옷 색 차이 N > 15 → 다른 대상, 무시 |
| FOLLOW | `approach h=…` | 목표 거리보다 멂 → **앞으로 다가감**. 대상이 멀어질 때 뜨는 게 정상 |
| FOLLOW | `approach(head cut) h=…` | 머리가 화면 위에서 잘렸지만 아직 멂 → 다가감 |
| FOLLOW | `arrived h=…` | 목표 h ± 0.03 안 → 전진 0, 회전만 (가운데 맞춤) |
| FOLLOW | `close(head at top) h=…` | 위아래 잘릴 만큼 가까움 → 전진 0 |
| FOLLOW | `turn_first err=…` | 대상이 중앙에서 25% 넘게 옆 → 전진 0, 제자리 회전 |
| FOLLOW (뒤에 붙음, 사람 모드) | `… \| avoid ±Ndeg` | 대상 쪽이 막혀서 VFH 방향으로 비켜 가는 중 (12-12) |
| FOLLOW (뒤에 붙음, 사람 모드) | `… \| blocked toward target` | 25°(`follow_dev`) 넘게 비켜야 함 → 전진 0, 회전만 (12-12) |
| FOLLOW (뒤에 붙음, 사람 모드) | `… \| no gap` | 대상까지 지나갈 틈 없음 → 전진 0 (12-12) |
| (서버 연결) | `fms: idle/paused (waiting for START)` | `--fms`일 때 서버 START 전 / PAUSE 뒤 → 정지 (12-13) |
| (서버 연결) | `fms: no UPDATE for Xs` | 서버 UPDATE가 0.6초 넘게 끊김 → 정지, 다시 오면 옷 색으로 재잠금 (12-13) |
| FOLLOW | `grace (unseen)` | 0.5초 이하 놓침 → 정지하고 기다림 |
| FOLLOW→SEARCH | `lost at Xm (< near-lost) -> search here …` | 가까이서 놓침 → 이동 없이 바로 찾기 |
| FOLLOW→PURSUE | `lost -> pursue Xm to last-seen point (camera/lidar/…, …)` | 사라진 지점으로 이동 시작. 괄호 = 거리 출처 |
| FOLLOW→WAIT | `lost, no last-seen pose` | 위치(odom) 기록이 없어 추격 불가 |
| PURSUE | `vfh Xm to point, goal …deg -> go …deg` | (사람 모드) VFH가 고른 방향으로 이동 |
| PURSUE | `wall Xm to point, …` | 6초 진척 없어 벽 따라가기 모드 (6초) |
| PURSUE | `vfh: no gap, turning` | 지나갈 틈 없음 → 사라진 쪽으로 제자리 회전 |
| PURSUE | `nav2 <상태> -> point Xm` | Nav2 이동 중 (사진 모드) |
| FOLLOW | `approach h=… \| nav2 <상태> Xm` | 사진 모드: Nav2가 카드 0.25m 앞까지 이동 중, X = 목표까지 거리 |
| SEARCH | `search L/R Ndeg (nav2 <상태>)` | 사진 모드: Nav2 Spin으로 도는 중 |
| PURSUE | `… (no nav2 cmd)` | Nav2 goal은 있는데 속도 명령이 0.3초 넘게 없음 → 정지 |
| PURSUE→SEARCH | `at last-seen point -> search` | 지점 도착 |
| PURSUE→SEARCH | `cannot get closer (Xm from point) -> search` | 지점 0.8m(사진 모드도 같음) 안에서 더 못 감 |
| PURSUE→SEARCH | `nav2 succeeded/failed/rejected/canceled (Xm from point) -> search` | Nav2 종료 → 그 자리에서 찾기 |
| PURSUE→WAIT | `pursue timeout` | 제한 시간 초과 |
| FOLLOW/PURSUE (dry run) | `… nav2 dry …` | dry run이라 Nav2에 목표를 안 보냄 → 안 움직임. PURSUE는 6초 진척 없음(`cannot get closer`)이나 제한 시간으로 끝남 |
| PURSUE | `no odom` | odom 없음 → 정지 |
| SEARCH | `search L/R Ndeg` | 사라진 쪽(L 왼/R 오)으로 돈 누적 각도 |
| SEARCH→WAIT | `search done (Ndeg), not found -> wait` | 다 돌아도 없음 |
| SEARCH | `search blocked -> other way` | 도는 쪽이 벽에 닿음 → 반대쪽으로 돌며 계속 찾기 (12-12) |
| SEARCH→WAIT | `search blocked both ways (Ndeg) -> wait` | 양쪽 다 막힘 → 정지 (12-12) |
| 항상 (Nav2 운전 중 제외) | `frame_late Nms` | 프레임 처리가 늦음 → 정지. Nav2가 운전 중이면 Nav2 명령을 계속 전달 (카메라 지연과 무관) |

### G-4. `|` 뒤 안전 정지 사유
| 문구 | 뜻 | 속도 |
|---|---|---|
| `lidar_stale` | LiDAR 0.5초 넘게 안 들어옴 (bringup 확인) | 전진·회전 0 |
| `odom_stale` | odom 0.5초 넘게 안 들어옴 | 전진·회전 0 |
| `obstacle Xm` | 정면(±front-deg) 정지 거리 안 장애물 | 전진만 0, 회전 허용 |
| `hard stop Xm` | PURSUE(VFH) 중 정면 ±30° 매우 가까움 | 전진만 0 |
| `obstacle … (nav2 forward blocked)` | Nav2가 전진 명령했지만 정면 막힘 | 전진만 0 |
| `turn blocked` | 제자리 회전(전진 < 0.01)이 몸 옆·뒤를 벽에 부딪히게 함 (12-12) | 회전만 0 |

### G-5. 확인 방법
코드에서 문구를 바꾸거나 추가하면 이 표를 같이 고친다.

---

## H. 실행 옵션 전체 (사람 / 사진 기본값) 🆕

`./run.sh person|photo` 뒤에 붙여 덮어쓸 수 있다.

**값 출처:** 👤 사용자가 정함 · 📏 측정/계산 · 🤖 Claude가 정함(**사용자 확인 필요**) · — 숫자가 아닌 설정. 12-11 작성, 12-13까지 반영. 팀원 V2 코드에는 제어 값이 없었다(속도 0만 발행), 그래서 🤖는 전부 Claude가 처음 넣은 값. 값은 `config.py`의 `OPTIONS`(사람)와 `PHOTO`(사진에서 바뀌는 값). `python3 main.py --help`에는 이름과 기본값만 나온다 (설명은 이 표).

| 옵션 | 사람 (`--mode person`) | 사진 (`--mode photo`) | 뜻 | 값 출처 (사람 / 사진) |
|---|---|---|---|---|
| `--mode` | person | photo | 모드. `./run.sh person|photo`가 넣어 줌. photo면 `config.PHOTO` 값이 기본값 | — (설정) |
| `--model-dir` | 폴더/yolo26n_ncnn_model | (같음) | YOLO 모델 폴더 (폴더 안 → 없으면 ~/) | — (설정) |
| `--drive` | 플래그 | (같음) | 실제 주행. 없으면 dry run | — (설정) |
| `--seconds` | 0 | (같음) | 실행 시간(초), 0=무제한 | — (설정) |
| `--stop-height` | 0.75 | **0.48** (≈25cm) | 따라가기 목표 박스 높이 | 🤖 Claude / 👤 사용자 (12-12 25cm) |
| `--height-deadband` | 0.03 | 0.03 | 목표 높이 ± 이 안이면 arrived | 🤖 Claude |
| `--max-lin` | 0.08 | 0.05 | 최고 전진 속도 m/s (0.10 넘으면 거부) | 🤖 Claude |
| `--k-lin` | 0.5 | 0.3 | 전진 비례 계수 (목표 높이 − h)×k | 👤 사용자 / 🤖 Claude |
| `--max-ang` | 0.3 | 0.3 | 최고 회전 rad/s (0.5 넘으면 거부) | 🤖 Claude |
| `--k-ang` | 1.0 | (같음) | 회전 비례 계수 | 🤖 Claude |
| `--center-deadband` | 0.05 | (같음) | 가운데 ± 이 안이면 회전 0 | 🤖 Claude |
| `--grace-s` | 0.5 | 0.5 | 이 시간 이하 놓침은 FOLLOW 유지 | 🤖 Claude |
| `--pursue-timeout` | 15 | 15 | 추격 제한 = 거리÷최고속도×2 + 이 값 | 🤖 Claude |
| `--goal-tol` | 0.15 | 0.06 | 사라진 지점 도착 허용 거리 | 👤 사용자 / 🤖 Claude |
| `--near-lost` | 0.5 | 0.2 | 이보다 가까이서 놓치면 바로 SEARCH | 👤 사용자 / 🤖 Claude |
| `--stuck-s` | 6. | 6 | 진척 없음 판정/벽 따라가기 시간 | 🤖 Claude |
| `--vfh-look` | 1.0 | 안 씀 (Nav2) | VFH가 보는 장애물 거리 | 🤖 Claude |
| `--robot-radius` | 0.13 | 안 씀 (Nav2) | VFH 로봇 반경 (FOLLOW 회피·PURSUE) | 🤖 Claude |
| `--vfh-margin` | 0.07 | 안 씀 (Nav2) | VFH 반경에 더하는 여유 (사진 모드 Nav2 전환으로 0.02/0.01 결정 필요 없어짐) | 🤖 Claude |
| `--distance-mode` | auto | camera | auto=카메라+LiDAR, camera=카메라만 | — (설정) |
| `--relock-min-h` | 0.2 | 0.15 | 다시 잡을 때 최소 박스 높이 | 🤖 Claude |
| `--max-aspect` | 9. | 0.8 | 가로÷세로(px)가 이보다 큰 박스 버림 | 🤖 Claude |
| `--hard-stop` | 0.15 | 안 씀 (Nav2) | PURSUE(VFH) 중 정면 ±30° 정지 거리 (LiDAR 기준, 앞면 간격 = 값 − 5.9cm) | 🤖 Claude |
| `--arrive-dist` | **0** | **0** | 사라진 지점에서 이만큼 앞을 목표로 (0 = 마지막으로 본 위치) | 👤 사용자 (12-12) |
| `--max-goal` | 5.0 | 1.0 | 사라진 지점 거리 상한 | 🤖 Claude |
| `--search-deg` | 360 | 360 | 찾기 회전 각도 | 👤 사용자 |
| `--search-ang` | 0.35 | 0.35 | 찾기 회전 속도 rad/s | 🤖 Claude (D에 포함해 승인) |
| `--search-timeout` | 0 | (같음) | 찾기 제한 시간, 0=자동(각도÷속도+5) | — (설정) |
| `--person-height` | 1.7 | 0.091 | 대상 실제 높이 m (거리 계산) | 🤖 Claude (키 1.7m 가정) / 📏 Claude가 사진에서 잼 (자로 확인 필요) |
| `--fx` | 634. | (같음) | 카메라 초점거리 px (가로) | 📏 계산값 (보정 안 함) |
| `--fy` | 634. | (같음) | 카메라 초점거리 px (세로) | 📏 계산값 (보정 안 함) |
| `--reid-thresh` | 15. | (같음) | 옷 색 차이 허용값 | 🤖 Claude |
| `--last-full-s` | 3.0 | (같음) | 이 시간 안 전신 위치가 있으면 그걸 사라진 지점으로 | 🤖 Claude |
| `--frame-timeout` | 0.3 | (같음) | 프레임이 이보다 늦으면 정지(frame_late) | 🤖 Claude |
| `--scan-topic` | /scan | (같음) | LiDAR 토픽 | — (설정) |
| `--odom-topic` | /odom | (같음) | odom 토픽 | — (설정) |
| `--cmd-topic` | /cmd_vel | (같음) | 속도 명령 토픽 | — (설정) |
| `--lidar-yaw` | π | (같음) | LiDAR 장착 방향 보정 rad | 📏 측정 |
| `--follow-dev` | 25 | (같음) | FOLLOW 회피: 대상 방향에서 이 각도(°) 넘게 비켜야 하면 전진 0 (화면 반폭 26°) | 🤖 Claude (12-12) |
| `--turn-margin` | 0.01 | (같음) | 제자리 회전 검사 여유 m | 🤖 Claude (12-12) |
| `--body-front` | 0.042 | (같음) | 몸 앞 끝, 바퀴 축 기준 m | 📏 위키 (사용자 값, 기본형) |
| `--body-rear` | 0.076 | (같음) | 몸 뒤 끝 | 📏 위키 (기본형) |
| `--body-half` | 0.077 | (같음) | 몸 반폭 (바퀴 포함) | 📏 위키 (기본형) |
| `--lidar-x` | −0.017 | (같음) | LiDAR 위치, 바퀴 축보다 앞(+)/뒤(−) m | 📏 위키 |
| `--camera-x` | 0.035 | (같음) | 카메라가 바퀴 축보다 앞에 있는 거리 (m). 카메라로 잰 거리·사라진 지점·사진 FOLLOW 목표를 이 위치 기준으로 계산 (12-15) | 📏 위키 `front_camera_link` (실측 미검증) |
| `--front-deg` | 20 | 20 | 정면 정지 감시 각도 ± | 🤖 Claude |
| `--stop-dist` | 0.35 | **0.12** | 정면 정지 거리 m (LiDAR 기준, 앞면 간격 = 값 − 5.9cm). 앞 빈 거리 감속에도 씀 | 🤖 Claude |
| `--conf-lock` | 0.25 | 0.35 | 잠글 때 YOLO 신뢰도 하한 | 🤖 Claude |
| `--conf-track` | 0.15 | 0.25 | 따라갈 때 YOLO 신뢰도 하한 | 🤖 Claude |
| `fms` | 0 | (같음) | 로봇 번호 N: 서버 `/mateN/follow_cmd` 따름, 0 = 혼자 동작 | — (설정) |
| `nav_period` | 0.5 | (같음) | 사진 FOLLOW: Nav2 목표 다시 보내는 최소 간격 (s) | 🤖 Claude 임시 |
| `nav_move` | 0.05 | (같음) | 사진 FOLLOW: 카드가 이만큼(m) 움직여야 목표 다시 보냄 | 🤖 Claude 임시 |
| `--view` | 0 | (같음) | 브라우저 화면 포트, 0=끔 | — (설정) |


### H-2. 코드 안에 박힌 숫자 (옵션 아님, 전부 🤖 Claude가 정함)
실행할 때 바꿀 수 없고 코드를 고쳐야 한다. 주행 시험에서 문제가 보이면 그때 사용자가 정한다.

| 파일 | 값 | 뜻 |
|---|---|---|
| `vision.py` | 0.25 | 박스 중심이 화면 폭 25%(≈14°) 넘게 옆이면 `turn_first` (전진 0) |
| `vision.py` | `EDGE` 0.02 (+0.01) | 화면 가장자리 판정 → 머리/발 잘림 |
| `vision.py` | 0.7~1.3배 | LiDAR 거리가 카메라 거리의 이 범위면 LiDAR 사용 |
| `vision.py` | 0.3m | 잘렸을 때 LiDAR 최소 거리 |
| `vision.py` | 상의 20~45%, 하의 60~85%, 가로 가운데 40% | 옷 색 재는 영역 |
| `vision.py` | 0.5 | 옷 색 차이에서 밝기 가중치 |
| `vision.py` | IoU 0.3, 중심 0.6배, 크기 0.67~1.5배 | 이전 프레임과 같은 박스인지 |
| `fsm.py` | 1초, 2° | 사라진 쪽(L/R) 판단 구간과 변화 기준 |
| `fsm.py` | 0.1 | 옷 색 기억을 새 색으로 갱신하는 비율 (조명 변화) |
| `fsm.py` | ×2 | 추격 제한 시간 = 거리 ÷ 최고속도 × 2 + `pursue_timeout` |
| `fsm.py` | 0.8m, 5cm | `cannot get closer` 거리, 진척 기준 |
| `fsm.py` | 0.5 | 벽 따라가기 때 목표 가중치 |
| `fsm.py` | 1.5, 0.6rad(34°) | VFH 회전 = 1.5 × 방향, 방향이 34° 넘으면 전진 0 |
| `fsm.py` | ±30° | PURSUE(VFH) 하드 정지 각도 |
| `fsm.py` | 0.3초 | 검출 끊김 때 직전 명령 유지 / Nav2 명령 끊김 판정 |
| `sensors.py` | 0.5초 | LiDAR·odom 끊김 → 정지 |
| `sensors.py` | ±3° | 대상 방향 LiDAR 거리 재는 폭 |
| `vfh.py` | 5° × 72칸, 비용 5/2/2 | VFH 칸 크기, 목표/정면/직전 가중치 |
| `config.py` | 0.10 m/s, 0.5 rad/s | 속도 상한 (상한을 두는 건 사용자 규칙, 숫자는 Claude) |
| `nav_map.yaml` | 속도 0.05, inflation 0.05, 도착 6cm, 진척 5cm/10초 | 사진 모드 Nav2 |

---

## I. 실행 환경 (HANDOFF.md에서 옮김) 🆕

### I-1. 로봇·접속
| 항목 | 지금 (mate2) | 예전 (mate5, 12-10) |
|---|---|---|
| 로봇 | Pinky (Raspberry Pi 5), ROS 2 Jazzy | 같음 |
| ROS_DOMAIN_ID | **12** (명령마다 `export ROS_DOMAIN_ID=12`) | 15 |
| 접속 | `ssh pinky@mate2.local` (IP는 재부팅 시 바뀜: 15.188 → 14.133) | `mate5.local` |
| 토픽 | 네임스페이스 없음 `/scan /odom /tf /cmd_vel` | 같음 |
| bringup | `source ~/pinky_pro/install/setup.bash` 후 `ros2 launch pinky_bringup bringup_robot.launch.xml` (source 안 하면 package not found) | 같음 |
| cmd_vel 타임아웃 | **없음** → 프로그램이 죽으면 마지막 속도 유지 가능. 비상정지 `ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist {}` | 같음 |
| 코드 위치 | `~/person_follow/` 폴더 하나 (venv, 모델, 맵, 로그 포함) | `~/` 에 흩어짐, 팀원 저장소 `~/fms_repo_2_v2`, venv `~/venv/pfv2` |
| 카메라 | ov5647, **거꾸로 장착 → 코드에서 hflip+vflip**. 인식 안 되면 `rpicam-hello --list-cameras` (12-11: `No cameras available` → 재연결로 해결) | 같음 |
| 사람 전신이 보이는 거리 | 약 3.5~4m (카메라 각도가 쉽게 바뀜, 숙어지면 다리만 보임) | 같음 |
| LiDAR 죽음 (12-11) | `sllidar_node process has died (exit 255)` / `SL_RESULT_OPERATION_TIMEOUT` → 추종에 `lidar_stale`, 속도 0. LiDAR는 `/dev/ttyAMA0`(UART, USB 아님). 원인 추정: LiDAR 노드 2개가 같은 포트를 잡음(터미널 멈춤 뒤 남은 노드 + 새 bringup). 대처: `sudo fuser -v /dev/ttyAMA0`로 확인 → `pkill -9 -f sllidar_node; pkill -9 -f pinky_bringup` → bringup은 **터미널 하나에서만**. 확인 `ros2 topic hz /scan`(약 8Hz), `/odom`(30Hz) | |
| CPU 기록 | `./venv/bin/python extras/usage.py --seconds 180` → `extras/logs/usage_*.csv` | `python3 ~/usage.py` |
| 팀원 원본 재현용 | 배포 폴더에 안 넣음 (`run_v2.sh`, `check_v2.py`, `relay_ns.py`, `mate5.yaml`는 노트북 `~/farm_nav2/pf_v2`에만) | |

### I-2. HANDOFF에 있던 남은 할 일 (지금 기준)
- [ ] Nav2 쓸 때 RViz(Fixed Frame `map`)에서 `/scan`, `/global_costmap/costmap`, `/plan`으로 장애물이 코스트맵에 들어가는지 확인 (사진 모드 첫 Nav2 시험 때 같이)
- [ ] CPU 부하: 사진 모드(Nav2)는 맵+AMCL+Nav2+YOLO → SLAM보다는 가볍지만 `usage.py`로 측정, 프레임 지연(`frame_late`) 확인
- [ ] (사람 모드, 보류) SLAM 재시험 시 `ros2 launch extras/nav_slam.launch.py 2>&1 | tee logs/nav_slam.log` 후 `grep -E "died|FATAL" logs/nav_slam.log`
- [ ] 나중에 FMS와 합칠 때: `/cmd_vel` 발행자가 여럿이 됨 → `twist_mux` + 모드 관리(추종/자율주행/정지) 검토

---
## J. 서버(FMS) 연결 (`--fms N`, 기본 꺼짐) — 12-15 방식 A로 바꿈
방식 A: **사람(카드) 찾기는 FM AI 서버, 움직임 판단·이동은 로봇, 로봇이 상태 보고.**
자세한 협의 내용: `Docs/FMS_follow_proposal.md` (FM 담당자에게 보낸 문서).

- `--fms`면 로봇 카메라·YOLO를 안 켬. 서버가 보낸 θ·거리를 "우리 카메라가 봤을 박스"(`vision.box_from`)로 바꿔
  FSM에 넣음 → FOLLOW / PURSUE / SEARCH / 안전 코드는 혼자 모드와 똑같음.
- 새 sighting이 올 때만 박스 1개, 그 사이 주기는 박스 없음 (혼자 모드에서 한 프레임 못 본 것과 같음).
- 주기 `--fms-period 0.05`초 (🤖 임시). 카메라 영상 전송은 따로 `cam_udp.py` (mate3에 있음).

| 방향 | 토픽 | 타입 | 출처 |
|---|---|---|---|
| 서버 → 로봇 | `/mate{N}/follow_cmd` | farmmate_msgs/FollowCommand (Reliable) | 📄 명세 |
| 로봇 → 서버 | `/mate{N}/follow_status` | std_msgs/String JSON, 바뀔 때만 | ➕ 제안 (명세에 없음) |

| 받은 명령 | 로봇 동작 |
|---|---|
| START (NONE) | 새 대상, 받은 θ·거리로 FOLLOW |
| START (FOUND / RESUMED) | 같은 대상, FOLLOW |
| UPDATE (NONE) | θ·거리 → FOLLOW (안 보이던 중이면 다시 FOLLOW) |
| UPDATE (LOST) | ➕ 제안: 살아 있음 + 못 찾음 → PURSUE / SEARCH 계속 |
| PAUSE (PAUSED) | 정지, 대상 유지 (`wait: paused`) |
| PAUSE (LOST) | 📄 명세: FM이 놓침 판단 → 정지 (`wait: lost_fm`) |
| STOP | 정지, 대상 잊음 (`wait: stopped`) |
| 0.6초 넘게 없음 | 정지 (`wait: stale`), 다음 명령에 다시 |

`follow_status` JSON: `robot_id, state, wait, reason, bearing_deg, distance_m, x, y, yaw(odom), t`.
`wait`(WAIT일 때만): idle / paused / lost_fm / stopped / stale / no_target / **lost (우리 SEARCH 실패 → FM이 추종 대기로)**.

- 토픽 앞 이름: 센서·`cmd_vel`은 기본 그대로(`/scan` 등). 팀 bringup(`/mate2/scan`)이면 `--ns /mate2`.
  Nav2(`nav_map.launch.py`)는 아직 이름 없는 토픽 → 팀 Nav2와 합치는 건 나중 (`Docs/FMS_follow_proposal.md` 10장).
- 로봇에 `farmmate_msgs` 빌드 필요 (fms_repo_2 `Hardware/Mate/farmmate`). 없으면 안내 후 종료.
- 실행 (도메인 10): `./run.sh --fms 2 --ns /mate2` (FM 로봇 번호 1~9, mate2 = 2. 카메라는 `cam_udp.py 2`가 FM에 보냄). 도메인 12는 혼자 시험할 때만
- 시험 (로봇 없이): `tests/test_fms_link.py` 15개 경우, `tests/sim_world.py . fms+장면` = 가짜 FM 서버가
  0.2초마다 대상만 보냄 (`FMS_LAT=0.5`로 지연). `run_tests.sh`에 fms+ 8장면 포함 (총 45 + 단위 시험).

### J-1. 12-16 사진 모드 추가 옵션 (기본 OFF)
- `--pursue-max-lin V`: 사진 추격 시에만 전진 상한을 낮춘다. 전체 제한 시간도 해당 속도를 쓴다.
- `--pursue-hold 1`: 추격 실패·거절·외부 취소·근거리 진척 없음·시간 초과 → `WAIT(blocked)`.
- `--depth-reason R`: FM이 별도로 합의한 uint8 이유로 PAUSE를 보낼 때만 `WAIT(depth)`. 깊이 모형은 포함하지 않는다.
- `--yield-wait 1`: PAUSE + 5 → `WAIT(yield)`. START + 5는 양보 대기에서만 허용한다.
- 위 뒤 세 옵션은 사진 + FM 전용이다. 하나라도 사용하면 기존 J의 기본 규칙보다 동일 ID·유효한 발행 시각 확인이 우선한다. 사용자 중단(일반 paused, blocked, depth)은 START + RESUMED, 양보는 START + YIELD 뒤 같은 ID의 새 UPDATE(NONE)가 필요하다. 재등록은 하지 않는다. `follow_status.wait`에 대기 이유, `reason`에 세부 상황이 실린다. 상세: `SPEC_exceptions.md` 첫 절.

## 결정 대기 목록 (공통)
- [x] 코드 구조 정리 (기능별 파일 + 회귀 시험) — 12-11, 로봇 시험 전
- [ ] (나중에 시험) 여러 명이 전신으로 보일 때 누구를 잡을지: 지금은 아무도 안 잡고 1명만 남을 때까지 대기.
      후보: 화면 가운데 / 가장 가까운 사람 / 정면에서 2~3초 정지 / 손 들기 제스처
