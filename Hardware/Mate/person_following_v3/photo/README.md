# 사진 모드 (`./run.sh photo`) · FMS 연동

> 현재 시험 코드: SEARCH 직접 회전은 충돌 감시를 우회한다. 아래 과거 설명과 다를 수 있으므로 벽 근처 회전 시 실제 동작을 확인해야 한다.

맵 위의 농부 사진 카드(9.1 cm)를 따라간다. FM과 팀 Nav2를 함께 쓰면 FOLLOW·SEARCH는 직접 조향하고, PURSUE는 팀 Nav2를 사용한다.
**FMS 연동은 이 모드만 쓴다.**

**이 폴더(`photo/`)만으로 실행·개발할 수 있다.** 전체 안내는 [../README.md](../README.md), 동작 명세는 [`SPEC_photo.md`](SPEC_photo.md), 예외 상황은 [`SPEC_exceptions.md`](SPEC_exceptions.md), FM 담당자 협의 문서는 [`FMS_follow_proposal.md`](FMS_follow_proposal.md).

## 동작 흐름

```text
혼자 실행
Picamera2 → YOLO26n(NCNN) → fsm.step ─(Nav2 목표)→ Nav2 → /cmd_vel_nav_out → fsm.guard → /cmd_vel
            /scan, /odom ↗

FMS 연동 (--fms N)
cam_udp.py ─UDP─▶ FM ─HTTP─▶ FM AI ─▶ FM ─/mateN/follow_cmd─▶ 추종 상태 판단
  FOLLOW: 추종 속도 → Collision Monitor → /mateN/cmd_vel
  SEARCH: 직접 회전 → /mateN/cmd_vel (충돌 감시 우회)
  PURSUE: 마지막 관측 위치 → 팀 Nav2 → /mateN/cmd_vel
                                                     ◀─/mateN/follow_status─┘
```
- 팀 FM 모드: WAIT → FOLLOW(직접 조향) → PURSUE(사라진 위치까지 팀 Nav2) → SEARCH(사라진 방향으로 직접 회전).
- 팀 Nav2는 자체 속도를 발행한다. FOLLOW 직접 조향은 Collision Monitor를 통과한다. SEARCH 직접 회전은 현재 감시를 우회한다. Nav2 목표가 종료될 때까지 기다린다.
- 쓰는 모듈: `main.py`, `config.py`, `fsm.py`, `vision.py`, `sensors.py`, **`nav.py`, `fms_link.py`, `nav_map.launch.py`/`nav_map.yaml`(사진 모드 전용)**, `recorder.py`, `viewer.py`, `ncnn_adapter.py`(혼자 실행 때만)

## 실행 방법

1. **[노트북] 회귀 시험:** `bash tests/run_tests.sh` (전부 ok여야 함)
2. **[노트북 → Pinky] 복사:** 이 폴더, 모델 폴더 `yolo26n_ncnn_model/`(혼자 실행 때), 맵 `mate2_aligned_swapped.yaml/.pgm`을 Pinky에 복사한다. 맵은 저장소에 없다.
3. **[Pinky] 최초 1회:** `bash setup.sh`
4. **[Pinky] bringup** (터미널 하나에서만):
   ```bash
   export ROS_DOMAIN_ID=12
   ros2 launch pinky_bringup bringup_robot.launch.xml
   ```
5. **[Pinky] 맵 + AMCL + Nav2:**
   - `ros2 launch ./nav_map.launch.py` (다른 맵: `map:=/경로/맵.yaml`)
   - RViz에서 2D Pose Estimate로 시작 위치를 준다.
6. **[Pinky] 무주행 → 주행 (혼자 실행):**
   ```bash
   ./run.sh photo --view 8080            # dry run (안 움직임)
   ./run.sh photo --drive --view 8080    # 주행
   ```
7. **[Pinky] FMS 연동:** FM과 로봇은 모두 **도메인 10**, `--fms`에는 **FM 로봇 번호(1~9)**를 준다. mate2 = **2** (토픽 `/mate2/follow_cmd`, 영상 `cam_id` 2).
   혼자 시험의 도메인 12와 다르다.
   ```bash
   export ROS_DOMAIN_ID=10
   python3 cam_udp.py 2                  # 카메라 영상 → fmserver.local:5000 (따로 켜 둔다)
   ./run.sh --fms 2 --ns /mate2 --team-nav2 1          # FM START 후 추종
   ./run.sh --fms 2 --ns /mate2 --team-nav2 1 --dry-run  # 무주행
   ```
   - 추종 프로그램은 카메라·YOLO를 켜지 않는다. 카메라 영상은 `cam_udp.py`가 FM에 보낸다 (mate3 `~/mate3/cam_udp.py`에서 가져옴, 12-16 mate2 → FM `camera.py` 수신 확인).
   - `farmmate_msgs`를 빌드해 둬야 한다 (`Hardware/Mate/farmmate`).
   - 팀 bringup처럼 토픽에 이름이 붙어 있으면 `--ns /mate2`를 준다.
8. **[Pinky] 팀 Nav2로 FMS 연동 (실제 운용 방식, 로봇 미확인):**
   ```bash
   ./run.sh --fms 2 --ns /mate2 --team-nav2 1
   ./run.sh --fms 2 --ns /mate2 --team-nav2 1 --no-turn 1   # 바구니형 로봇 (mate2 등, 팀 nav2_basket)
   ```
   - **`--no-turn 1` (바구니형):** 팀 `nav2_basket`에는 Spin이 없고 제자리 회전도 막혀 있다(꼬리가 벽에 닿음). 그래서 이 프로그램도 제자리에서 안 돈다.
     가까이서는 카드 쪽으로 몸을 돌리지 않고 서 있고, 놓치면 돌며 찾기 없이 바로 `WAIT` + `lost`(FM 화면 "추종자를 놓쳤어요").
     작업자가 가까이서 옆이나 뒤로 가면 웹 **[추종 중단]** → 다시 로봇 앞으로 와서 **[추종 재개]**. 시작할 때 Spin 서버를 기다리지 않는다.
     멀리서 따라가기·찾으러 가기는 그대로 Nav2 (바구니형 Nav2는 앞으로 가며 곡선으로만 돈다).
     12-16 확인: 시험 세계에서 제자리 회전 0 (끄면 fuzz 장면마다 14~32줄), 가짜 바구니형 Nav2(NavigateToPose만)에서 켜짐 / 옵션 없으면 "Nav2 not available".
   - 5번(`nav_map.launch.py`)은 띄우지 않는다. 팀 `start_mate`가 띄운 팀 Nav2(맵·AMCL 포함)를 같이 쓴다.
   - 흐름: 작업자 호출 → FM이 팀 Nav2로 노드까지 이동 → 추종 모드 → FM START → 이 프로그램이 따라감.
   - **바퀴 명령은 이 프로그램이 거의 안 낸다.** 따라가기·찾으러 가기·돌며 찾기는 팀 Nav2에 목표(`/mate2/navigate_to_pose`, `/mate2/spin`)만 보낸다.
     이 프로그램이 `/mate2/cmd_vel`을 내는 때는 카드 가까이서 제자리 회전할 때와 그 뒤 정지 5번뿐이다. START 전, Nav2가 움직이는 동안, STOP 뒤에는 안 낸다.
   - Nav2가 움직이는 동안의 안전(장애물 회피, 충돌 예측)은 팀 Nav2에 맡긴다. 이 프로그램의 정면 정지 검사는 Nav2 출력에 걸리지 않는다.
9. **[추종 노트북] 추종 모델 서버 `Servers/AI/follow/follow_ai_server.py`** (12-17: 서버 코드라 로봇 폴더 밖으로 옮김. 이 폴더의 `config.py` · `vision.py` · `ncnn_adapter.py`를 불러 씀): FM → 공용 AI 서버(`farmmate-ai.local:8200`, 코드 안 고침) → 추종 노트북.
   FM은 공용 AI 서버 한 곳에만 연결한다. 딸기는 공용 AI 서버 PC에서, 카드 추종은 성능 때문에 **따로 노트북(ljbc)**에서 돌린다.
   ```bash
   # [추종 노트북 ljbc] 처음 한 번: 환경 + 방화벽 (공용 AI 서버 PC 192.168.15.122에서만 9000 허용)
   python3 -m venv --system-site-packages venv && ./venv/bin/pip install ncnn fastapi uvicorn
   sudo ufw allow from 192.168.15.122 to any port 9000 proto tcp
   # [추종 노트북 ljbc] 켜기 (0.0.0.0: 다른 PC에서 접속 가능하게)
   ./venv/bin/python ../../../../Servers/AI/follow/follow_ai_server.py --host 0.0.0.0 --port 9000 --model-dir ~/dev_ws/yolo26n_ncnn_model   # 이 photo 폴더에서
   # [공용 AI 서버 PC] 확인 후 연결
   curl http://ljbc.local:9000/health          # {"status":"ok",...}
   FOLLOW_AI_URL=http://ljbc.local:9000        # 이름이 안 되면 http://192.168.15.120:9000 (IP는 바뀔 수 있음)
   ```
   - 시연 중에는 추종 노트북을 켜 두고 같은 Wi-Fi에 둔다. 사진 한 장 약 17KB, 처리 80~150ms (AI 서버 시간 제한 10초).
   - `/follow/register`: 카드가 딱 하나, 화면 안에 다 보이면 옷 색을 기억하고 `{found, person_id: "card-<로봇>-<task>", theta_deg, distance_m}`.
     같은 로봇·task면 같은 id라 FM의 연속 3번 확인(`REGISTER_N`)을 통과한다.
   - `/follow/track`: 1초 안에 본 박스와 겹치는 박스, 없으면 색이 가장 비슷한 카드(`reid_thresh` 안). 못 찾으면 `found: false`.
   - θ(왼쪽 +)·거리는 Pinky 혼자 실행과 같은 식(`vision.observe`, 카메라만). 그래서 Pinky의 `box_from`이 그대로 되돌린다.
   - 12-16 노트북 시험: 팀 AI 서버(`feature/strawberry_edit`, 딸기 엔진만 가짜, 팀 시험과 같은 방식) 경유로 FM과 같은 요청을 보냄.
     등록 3번 같은 id, 추종 찾음/놓침/다시 찾음, 모르는 id·카드 없음·깨진 사진 처리 확인. 한 번에 80~150ms (노트북 CPU).
     **카드 사진이 없어 사람 사진으로 시험했다.** 카드 크기(0.091m)로 거리를 계산해서 사람은 거리가 작게 나온다. 실제 카드로 다시 확인 필요.
   - 추종용 Nav2 값은 `nav2_follow.yaml` (아래)을 오케스트레이터가 추종 모드에 들어갈 때 적용하고, 나올 때 팀 값으로 되돌린다 (팀에 요청).

### 추종용 Nav2 값 (`nav2_follow.yaml`)

팀 `nav2_basket.yaml`은 건드리지 않고, 추종 때만 아래 4개를 바꾼다. 나머지(맵, 차체 크기, 벽 여유, 경로계획, AMCL)는 팀 값 그대로다.

| 항목 | 팀 값 | 추종 값 | 이유 |
|---|---|---|---|
| `FollowPath.desired_linear_vel` | 0.10 | 0.05 | 우리 속도 규칙 (직진 0.10 이하), 카드 22cm 앞 정지 |
| `velocity_smoother.max_velocity` | [0.12, 0, 0.4] | [0.05, 0, 0.4] | 바퀴 직전 최종 상한 |
| `velocity_smoother.min_velocity` | [-0.10, 0, -0.4] | [0.0, 0, -0.4] | 추종 중 후진 금지 (팀 설정은 후진·뒤로 빼기 복구 허용) |
| `general_goal_checker.yaw_goal_tolerance` | 0.22 | 3.14 | 0.5초마다 새 목표라 도착 방향은 안 맞춘다 |

- 적용 예: `ros2 param load /mate2/controller_server nav2_follow.yaml`, `ros2 param load /mate2/velocity_smoother nav2_follow.yaml`
- ⚠️ 4개 모두 실행 중에 바뀌는 값인지 로봇에서 확인해야 한다 (적용 뒤 `ros2 param get`).
- ⚠️ 목표 좌표는 `odom` 기준으로 보낸다. 팀 Nav2(`map` 기준)가 TF로 바꿔 쓰는지 로봇에서 확인해야 한다.
- **비상 정지:** `ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist {}`
  - bringup에는 `cmd_vel` 타임아웃이 없어서, 프로그램이 강제로 죽으면 마지막 속도가 남는다.

## FMS 연동: 주고받는 것

- **받는 것:** `/mate{N}/follow_cmd` (`farmmate_msgs/FollowCommand`)
  - START / UPDATE(NONE): 따라감
  - UPDATE(LOST): 찾기를 계속함 (명세에 없는 제안)
  - PAUSE / STOP: 정지
  - 0.6초 넘게 아무것도 안 오면 정지
- **보내는 것:** `/mate{N}/follow_status` JSON, 바뀔 때만 (명세에 없는 제안)
  - `wait` 값: `idle` / `paused` / `lost_fm` / `stopped` / `stale` / `no_target` / `lost`(로봇이 찾다가 실패), 옵션을 켜면 `blocked` / `depth` / `yield`
- 자세한 내용: `SPEC_common.md` J, `Docs/FMS_follow_proposal.md`

## 주요 옵션 (사진 모드 기본값)

`config.py`의 기본값(`OPTIONS`) 위에 아래 값이 덮인다 (`PHOTO`). 전체 목록과 뜻: `SPEC_common.md` H.

| 옵션 | 기본값 | 뜻 |
|---|---|---|
| `--drive` | 혼자: 꺼짐 / `--fms N`: 켜짐 | `/cmd_vel`을 낸다. 혼자 실행은 붙여야 움직이고, FMS 연동은 붙이지 않아도 움직인다 |
| `--dry-run` | 꺼짐 | 켜면 어떤 경우에도 안 움직인다 (FMS 연동 시험용) |
| `--team-nav2` | 0 | 1이면 팀 Nav2(`--ns` 아래)에 목표를 보내고, 바퀴 명령은 가까이서 제자리 회전할 때만 낸다. 0이면 `nav_map.launch.py` |
| `--view` | 0 | 브라우저 화면 포트 (예: 8080) |
| `--max-lin` | 0.05 m/s | 전진 속도 상한 |
| `--stop-height` | 0.55 | 정지 거리 22 cm ⚠️ 임시값 (후보 0.48 = 25 cm) |
| `--person-height` | 0.091 m | 카드 높이 |
| `--goal-tol` | 0.06 m | 목표 도착 허용 오차 |
| `--stop-dist` | 0.12 m | 정면 장애물이 이 안이면 전진 멈춤 |
| `--max-goal` | 1.0 m | Nav2 목표 최대 거리 |
| `--fms` | 0 | 로봇 번호 N이면 FMS 연동 (0 = 혼자 실행) |
| `--fms-period` | 0.05 s | FMS 연동 루프 주기 ⚠️ 임시값 |
| `--ns` | 없음 | 센서·`cmd_vel` 토픽 앞 이름 (예: `/mate2`) |

### 예외 옵션 (전부 기본 꺼짐)

| 옵션 | 뜻 | 조건 |
|---|---|---|
| `--pursue-max-lin V` | PURSUE 전진만 V로 제한. 값은 미정 | 사진 모드, `--max-lin`보다 작게 |
| `--pursue-hold 1` | Nav2 실패·거절·시간 초과·진전 없음 → `WAIT(blocked)`, 작업자 재개 대기 | `--fms N` 필요 |
| `--yield-wait 1` | FM `PAUSE + YIELD(5)` → 제자리 정지, `START + YIELD` 뒤 같은 카드 확인으로 해제 | `--fms N` 필요 |
| `--depth-reason R` | FM `PAUSE(R)` → `WAIT(depth)`. 모델·FM 송신·번호는 미정 | `--fms N` 필요, R은 6~255 |

- 작업자 재개는 `START + RESUMED` 뒤 같은 카드 ID의 새 `UPDATE`가 와야 움직인다. YIELD 해제나 평소 UPDATE로는 작업자 재개 대기가 풀리지 않는다.
- 상세: `SPEC_exceptions.md` 첫 절, `Docs/FMS_follow_proposal.md` "12-16 사진 추종 연동 조건"

## 검증 상태

| 항목 | 결과 |
|---|---|
| 노트북 가짜 세계 (사진 장면: `photo_wall`, `photo_nav`, `photo_lane`, `photo_search`, `fuzz` 홀수 15개) | ✅ 통과 |
| 가짜 FM 서버 연동 (`fms+photo_wall`, `fms+photo_lane`, `fms+photo_search`, `fms+fuzz:1`, 0.5초 지연 포함) | ✅ 통과 |
| `fms_link` 단위 시험 15개 / 예외 옵션 시험 20개 | ✅ 통과 |
| 팀 Nav2 모드 단위 시험 7개 (`test_team_nav2.py`: 언제 바퀴 명령을 내는지, 옵션) | ✅ 통과 |
| 팀 Nav2 모드 실제 실행 (팀 Nav2에 목표, 값 4개 적용) | ❌ 미실시 (가짜 세계 장면 없음) |
| 이 폴더 코드 로봇 dry run / Nav2 실주행 | ❌ 미실시 |
| 실제 FM 서버 연동 | ❌ 미실시 (FM 쪽 변경 협의 중) |

## 알려진 문제와 제한사항

- **사진 정지 거리 22 cm는 임시값이다.** 실측에서 카드가 다 보이는 최소 거리 20 cm에 2 cm 여유를 더했다. 비교 후보는 25 cm다.
- **LiDAR에 안 보이는 것은 못 피한다.** LiDAR는 바닥에서 12.5 cm 높이만 본다. 낭떠러지, 낮은 턱, 카드 자체는 안 보이고 다른 Pinky는 실제보다 작게 보인다. 대책 검토: `SPEC_exceptions.md`
- **가까운 거리 회전:** 대상이 가까워서 카드가 옆으로 빨리 움직이면 회전이 못 따라갈 수 있다 (`SPEC_photo.md` F-3).
- **Nav2 정지 위치:** 목표 허용 오차 6 cm 때문에 목표보다 조금 멀리 서고, `nav2 succeeded`가 반복될 수 있다.
- **가짜 세계의 한계:** 시험용 가짜 Nav2는 벽을 무시하고 곧장 간다. 그래서 `photo_lane` 장면의 충돌 기록은 실제 Nav2 동작과 다르다.
- **FMS:**
  - `UPDATE(LOST)`와 `follow_status`는 명세에 없는 제안이다.
  - FM이 지금처럼 `PAUSE(LOST)`를 보내면 로봇은 바로 서고, PURSUE(사라진 지점으로 이동)를 하지 않는다.
  - FM은 [다시 따라오기]를 `wait_reason == paused`일 때만 받는다. `--pursue-hold`, `--depth-reason`을 켜면 FM 쪽 변경이 필요하다.
  - 팀 Nav2 모드는 목표 추격과 직접 조향 사이의 인계를 사용한다. FM·팀 Nav2 실제 주행은 별도 확인이 필요하다.
- **보정값:** 카메라 위치 `camera_x` 3.5 cm와 카메라 높이 6.5 cm는 위키 값이고, 실측하지 않았다.

### FM·팀 Nav2 혼합 추종

FM 번호와 팀 Nav2 네임스페이스를 함께 지정하면 혼합 추종이 자동으로 켜진다. 기존 `run.sh`를 사용한다.

- FOLLOW는 FM의 카드 방향·거리로 전진·회전 속도를 직접 계산한다. 기존 속도 상한을 사용하며 제자리 회전도 가능하다.
- PURSUE는 명시적인 LOST 이후 마지막 관측 위치에 팀 Nav2 목표 하나를 보낸다. 통신이 끊긴 것만으로 목표를 보내지 않는다.
- SEARCH는 Nav2 목표의 실제 종료를 기다린 뒤 사라진 방향으로 회전한다. 재발견 시 먼저 0을 보내고 다음 관측에서 FOLLOW를 시작한다.
- 직접 속도는 추종 프로그램이 시작한 `follow_collision_monitor`에 들어가고, 필터 결과만 `/mateN/cmd_vel`에 전달한다. 팀 Nav2가 목표를 수행하는 동안 직접 명령은 발행하지 않는다. 팀 Nav2 자체 출력은 기존 경로를 사용한다.
- `nav2_follow.yaml`의 정지·감속·회전 영역은 모의시험에서 사용한 후보값이다. 실제 바구니 치수, LiDAR 장착·TF, 사각지대와 제동거리에 맞춘 검증이 필요하다. 장애물이 사라지면 관측이 유효한 동안 다시 움직일 수 있다.
- 오케스트레이터는 추종 시작마다 이 `nav2_follow.yaml`에서 네 가지 Nav2 값을 읽어 적용하고 종료 시 시작 전에 저장한 팀 값으로 복원한다. YAML 오류 시 이전에 정상적으로 읽은 값을 사용하고 오류를 기록한다. 실제 적용값도 확인한다.
- `farmmate_mission` 빌드 시 동일한 YAML이 패키지 설정으로 설치된다. 추종 코드의 Collision Monitor도 설치된 같은 파일을 사용한다. 저장소 YAML을 변경했다면 로봇에서 해당 패키지를 다시 빌드해야 설치본에 반영된다.
- 통합 모의시험은 `farmmate_msgs`와 ROS 2 Jazzy 환경에서 `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=217 ROS_LOCALHOST_ONLY=1 python3 tests/test_hybrid_ros.py`로 실행한다. 실제 FM·카메라·Nav2 경로와 바퀴는 모의시험 범위에 없다.
- 혼합 추종에서는 `--no-turn 1`을 지정해도 FOLLOW·SEARCH 회전을 사용한다. 이전 Nav2 전용 추종 동작은 `--hybrid-follow 0`으로 선택할 수 있다.

### 영상별 추종 명령 지연 측정

선택 기능이다. 이 브랜치의 FM 서버를 `FM_FOLLOW_TRACE=1`로 시작하면 추종 명령을 만든 프레임 번호와 명령 시각을 `/mateN/follow_trace`에 함께 발행한다. 기존 `FollowCommand` 형식은 바꾸지 않는다. 사용 중인 FM 서버에 이 기능이 없으면 정확한 프레임별 왕복 시간은 측정할 수 없다.

카메라 송신을 `python3 cam_udp.py 2 --trace-file /경로/frames.csv`로 시작하면 각 JPEG의 마지막 UDP 조각을 보낸 직후의 핑키 단조시각을 기록한다. 별도 터미널에서 같은 ROS 도메인을 설정하고 `python3 trace_follow.py --robot 2 --camera-log /경로/frames.csv --output /경로/latency.csv --seconds 30`을 실행한다. 두 CSV는 덮어쓰지 않도록 새 파일이어야 한다.

기록기는 프레임 번호와 명령 시각을 맞춰 핑키 단조시계만으로 전송 완료부터 `follow_cmd` 수신까지 계산한다. 카메라 촬영·JPEG 압축 전 시간과 모터 응답 시간은 제외한다. FM이 선택하지 않은 프레임과 통신 패킷 손실은 서로 다르므로 미매칭 프레임을 패킷 손실로 계산하지 않는다.
