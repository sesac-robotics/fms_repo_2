# Person Following V3 (Pinky Pro, 사진 카드 추종 + FMS 연동)

Pinky Pro(mate2)가 맵 위의 농부 사진 카드(9.1 cm)를 따라가고, 놓치면 사라진 지점까지 가서 돌며 다시 찾는다.
FMS와 연동하면 대상 찾기는 FM AI 서버가 하고, 로봇은 움직임만 판단한다.

## V3: 이어받은 것과 추가한 것

### 이어받은 것 (V1·V2, 이전 담당자)
- **브랜치:** `feature/person-following-v2`(2fcba9b)에서 갈라 시작했다. 기존 파일은 고치지 않았고, 이 폴더만 새로 추가했다.
- **`ncnn_adapter.py`:** V2 `Servers/AI/experiments/person_following_v2/on_device/ncnn_adapter.py`를 수정 없이 그대로 쓴다.
  - YOLO26n NCNN을 Pinky CPU에서 돌린다.
- **방향:** V2의 on-device 방식(로봇 안에서 바로 검출)을 이어받았다.
- **V1·V2 실측에서 얻은 것:**
  - 사람 전신이 보이려면 3.5~4 m가 필요하다.
  - 정지 1.0 m·통로 ±0.20 m는 축소 농장 맵과 안 맞는다.
  - 그래서 맵 크기에 맞는 **사진 카드 추종**으로 바꿨다.

### 쓰지 않은 것
- V1의 AI Server 파이프라인은 쓰지 않는다: MJPEG 스트림, SSH 터널, 전용 모터 노드, 제어권 상태기계.
- 대신 기존 `pinky_bringup`의 `/cmd_vel`을 그대로 쓰고, 판단은 이 폴더의 상태 머신이 한다.

### V3에서 추가한 것
- **상태 머신:** WAIT → FOLLOW → PURSUE(사라진 지점까지) → SEARCH(떠난 쪽으로 최대 360° 회전)
- **사진 모드:** 사용자가 만든 맵 `mate2_aligned_swapped` + AMCL + Nav2. FOLLOW·PURSUE·SEARCH를 전부 Nav2로 움직인다.
- **사람 모드:** 맵 없이 LiDAR VFH로 피한다. 실험용으로 남겨 두었고, **FMS 연동은 사진 모드만 쓴다.**
- **안전:**
  - 속도 상한: 0.10 m/s, 0.5 rad/s를 넘는 설정은 실행을 거부한다.
  - 센서가 끊기면 정지하고, 정면에 장애물이 있으면 정지한다.
  - 제자리 회전 전에 충돌을 검사한다.
  - Nav2 명령도 같은 안전 검사를 거친다. 후진은 없다.
- **FMS 연동 (`--fms N`):** FM AI 서버의 θ·거리로 추종하고, 상태를 보고한다. 협의 문서는 `FMS_follow_proposal.md`.
- **시험:** 로봇 없이 노트북에서 도는 가짜 세계 회귀 시험 45장면과 FMS 연결 단위 시험
- **문서:** `SPEC*.md` (동작 명세, 결정 기록, 예외 상황)

> **상태 (12-15):**
> - 노트북 시험은 전부 통과했다.
> - 이전 버전(`approach.py`, 12-10, mate5)은 바닥에서 20초 동안 실제로 추종했다.
> - **이 폴더의 코드는 아직 로봇에서 실제로 달려 보지 않았다.** dry run → 주행 순서로 확인해야 한다.
> - FMS 연동은 FM 쪽 변경(`UPDATE(LOST)`, `follow_status` 받기, `FMS_follow_proposal.md` 5·6장)이 아직 협의 중이다.

## 로봇 쪽 구성

```text
혼자 실행
Picamera2 → YOLO26n(NCNN) → fsm.step → /cmd_vel → pinky_bringup
            /scan, /odom ↗        ↘ (사진) Nav2 목표 → /cmd_vel_nav_out → fsm.guard

FMS 연동 (--fms N, 사진 모드)
cam_udp.py ─UDP─▶ FM ─HTTP─▶ FM AI ─▶ FM ─/mateN/follow_cmd─▶ fsm.step → /cmd_vel
                                                     ◀─/mateN/follow_status─┘
```
- `/cmd_vel`은 이 프로그램만 발행한다. Nav2 출력은 `/cmd_vel_nav_out`으로 받아 안전 검사 뒤에 내보낸다.

| 모듈 | 로봇에서의 역할 |
|---|---|
| `main.py` | 실행: 옵션 → 모델·ROS·카메라 → 매 프레임 (검출 → `fsm.step` → 발행 → 기록) → 끝나면 정지 |
| `config.py` | 옵션 전부 (사람 기본값 + 사진 모드 값), 속도 상한 |
| `fsm.py` | 상태 머신: `find`, `seen_at`, `lost`, `follow`, `pursue`, `search`, `guard`(안전), `reset`(서버 명령) |
| `vision.py` | 박스 판정, FOLLOW 속도, 방향·거리 계산, 옷 색. `box_from`: 서버 θ·거리 → 박스 |
| `sensors.py` | LiDAR·odom, 정면 거리, 안전 검사, 제자리 회전 충돌 검사 |
| `nav.py` | Nav2 목표·Spin 보내기/취소 (사진 모드) |
| `vfh.py` | LiDAR 장애물 회피 (사람 모드) |
| `fms_link.py` | FMS 연결 (`--fms N`일 때만) |
| `recorder.py`, `viewer.py` | 터미널 출력, 브라우저 화면 (`--view`) |
| `usage.py` | Pinky 부하 기록 (따로 실행) |
| `ncnn_adapter.py` | YOLO 추론 (V2 그대로) |

## 디렉토리 구조

```text
Hardware/Mate/person_following_v3/
├── README.md
├── .gitignore                    # 실험 기록·venv·모델 제외
├── main.py, config.py, fsm.py, vision.py, sensors.py, nav.py, vfh.py
├── fms_link.py                   # FMS 연동
├── recorder.py, viewer.py, usage.py, ncnn_adapter.py
├── run.sh                        # [Pinky] ./run.sh photo|person [--drive] ...
├── setup.sh                      # [Pinky] 최초 1회: venv + ncnn
├── nav_map.launch.py, nav_map.yaml          # 맵 + AMCL + Nav2 (사진 모드)
├── mate2_aligned_swapped.yaml/.pgm          # 사용자가 만든 맵
├── nav_mapless.*, nav_slam.*, slam_params.yaml   # 맵 없이 / SLAM (실험용)
├── SPEC.md                       # 명세 목차 → SPEC_photo / SPEC_person / SPEC_common / SPEC_exceptions
├── SPEC_fms_split.md, FMS_follow_proposal.md     # FMS 연동 코드 나누기, FM 담당자 협의 문서
└── tests/
    ├── run_tests.sh              # 회귀 시험 전체
    ├── sim_world.py              # 가짜 세계 (벽·LiDAR·odom·가짜 Nav2·가짜 FM 서버)
    ├── golden.sha256             # 기준 결과 45장면
    ├── test_fms_link.py          # FMS 연결 단위 시험 (ROS 없이)
    └── make_code_md.py           # 코드 전체를 CODE.md 한 파일로
```

## 실행 환경

- **하드웨어·OS:** Raspberry Pi 5, Ubuntu 24.04, Python 3.12, ROS 2 Jazzy
- **기존 소프트웨어:**
  - Pinky Pro 워크스페이스 `~/pinky_pro` (`pinky_bringup`, `sllidar_ros2`)
  - Nav2 (사진 모드)
- **Python 패키지:** rclpy, picamera2/libcamera, OpenCV, NumPy, ncnn (`setup.sh`가 venv에 설치)
- **모델 (저장소 제외):** YOLO26n NCNN `yolo26n_ncnn_model/` (`model.ncnn.param`, `model.ncnn.bin`)
  - 이 폴더 또는 `~/yolo26n_ncnn_model`에 둔다.
- **로봇:** mate2, `ROS_DOMAIN_ID=12`
- **FMS 연동 시:**
  - `farmmate_msgs` 빌드 (`Hardware/Mate/farmmate`)
  - 카메라 전송 `cam_udp.py` (FM 쪽 담당)

## 기본 실행 방법

1. **[노트북] 회귀 시험:**
   ```bash
   bash tests/run_tests.sh          # 45장면 + fms_link, 전부 ok여야 함
   ```
2. **[노트북 → Pinky] 복사:**
   ```bash
   scp -r Hardware/Mate/person_following_v3 pinky@mate2.local:~/person_follow
   ```
   모델 폴더도 같이 복사한다.
3. **[Pinky] 최초 1회:** `cd ~/person_follow && bash setup.sh`
4. **[Pinky] bringup** (터미널 하나에서만):
   ```bash
   export ROS_DOMAIN_ID=12
   ros2 launch pinky_bringup bringup_robot.launch.xml
   ```
5. **[Pinky] 사진 모드 Nav2:**
   - `ros2 launch ./nav_map.launch.py`를 실행한다.
   - RViz에서 2D Pose Estimate로 시작 위치를 준다.
6. **[Pinky] 무주행 → 주행:**
   ```bash
   ./run.sh photo --view 8080            # dry run (안 움직임)
   ./run.sh photo --drive --view 8080    # 주행
   ```
- **비상 정지:** `ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist {}`
  - bringup에는 `cmd_vel` 타임아웃이 없어서, 프로그램이 강제로 죽으면 마지막 속도가 남는다.

### FMS 연동 (사진 모드)

```bash
./run.sh photo --drive --fms 12       # mate2 = 12, START 전에는 안 움직임
```
- 카메라·YOLO는 켜지 않는다. 카메라 영상은 `cam_udp.py`가 FM에 보낸다.
- **받는 것:** `/mate12/follow_cmd`
  - START / UPDATE(NONE): 따라감
  - UPDATE(LOST): 찾기를 계속함
  - PAUSE / STOP: 정지
  - 0.6초 넘게 아무것도 안 오면 정지
- **보내는 것:** `/mate12/follow_status` JSON, 바뀔 때만
  - `wait=lost`는 로봇이 찾다가 실패했다는 뜻이다.
- 팀 bringup처럼 토픽에 이름이 붙어 있으면 `--ns /mate2`를 준다.
- 자세한 내용: `SPEC_common.md` J, `FMS_follow_proposal.md`

## 현재 검증 상태

| 항목 | 결과 |
|---|---|
| 노트북 회귀 시험 (가짜 세계 37장면) | ✅ 통과 |
| 가짜 FM 서버 연동 (8장면, 0.5초 지연 포함) | ✅ 혼자 모드와 같은 흐름 |
| `fms_link` 단위 시험 (15개 경우) | ✅ 통과 |
| 이전 버전 바닥 추종 (`approach.py`, mate5, 12-10) | ✅ 20초 |
| 이 폴더 코드 로봇 dry run | ❌ 미실시 |
| 사진 모드 실주행 (Nav2) | ❌ 미실시 |
| 실제 FM 서버 연동 | ❌ 미실시 (FM 쪽 변경 협의 중) |

## 알려진 문제와 제한사항

- **사진 정지 거리 22 cm는 임시값이다.**
  - 실측에서 카드가 다 보이는 최소 거리 20 cm에 2 cm 여유를 더했다.
  - 비교 후보는 25 cm다.
- **LiDAR에 안 보이는 것은 못 피한다.**
  - LiDAR는 바닥에서 12.5 cm 높이만 본다. 낭떠러지, 낮은 턱, 카드 자체는 안 보인다.
  - 다른 Pinky는 실제보다 작게 보인다.
  - 대책 검토: `SPEC_exceptions.md`
- **가까운 거리 회전:** 사진 모드는 대상이 가까워서 카드가 옆으로 빨리 움직이면 회전이 못 따라갈 수 있다 (`SPEC_photo.md` F-3).
- **Nav2 정지 위치:** 목표 허용 오차 6 cm 때문에 목표보다 조금 멀리 서고, `nav2 succeeded`가 반복될 수 있다.
- **처음 잠금:** 혼자 실행에서는 처음 잠글 때 옷 색 비교가 없어서, 사람처럼 보이는 다른 그림도 잠길 수 있다.
- **가짜 세계의 한계:** 가짜 Nav2는 벽을 무시하고 곧장 간다. 그래서 `photo_lane` 장면의 충돌 기록은 실제 Nav2 동작과 다르다.
- **FMS:**
  - `UPDATE(LOST)`와 `follow_status`는 명세에 없는 제안이다.
  - FM이 명세대로 `PAUSE(LOST)`를 보내면 로봇은 바로 선다.
  - 팀 Nav2와 하나로 합치는 건 나중 일이다 (`FMS_follow_proposal.md` 10장).
- **보정값:** 카메라 위치 `camera_x` 3.5 cm와 카메라 높이 6.5 cm는 위키 값이고, 실측하지 않았다.

## V3 추종 예외 옵션

- `--pursue-max-lin`: 사진 카드 `PURSUE`의 전진 속도 상한. 기본 0(꺼짐). 실차에 적용할 값은 검증 후 결정.
- `--pursue-hold`: Nav2 실패·거절, 추종 시간 초과, 목표 근처 진전 없음에서 재개 승인 대기. 기본 꺼짐.
- `--yield-wait`: FM의 `PAUSE + YIELD`와 `START + YIELD`를 일반 중단·재개와 분리. 기본 꺼짐.
- `--depth-reason`: Depth Anything 등 위험 판정에서 보낼 합의된 `PAUSE` 이유값 연결점. 기본 0(꺼짐). 모델 배포나 FM 서버 연결은 이 변경에 포함되지 않음.

작업자 재개는 `START + RESUMED` 이후 동일 카드 ID의 새 `UPDATE`가 있을 때만 움직인다. YIELD 복귀나 평소 UPDATE로 작업자 재개 대기를 풀지 않는다. 상세 동작과 검증 범위는 `SPEC_exceptions.md`, `FMS_follow_proposal.md`를 본다.
