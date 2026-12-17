# Person Following V3 (Pinky Pro, 사진 카드 추종 + FMS 연동)

Pinky Pro(mate2)가 대상을 따라가고, 놓치면 사라진 지점까지 가서 돌며 다시 찾는다. 모드는 두 가지다.

| 모드 | 대상 | 이동 | 쓰임 | 문서 |
|---|---|---|---|---|
| **사진 모드** | 맵 위 농부 사진 카드 (9.1 cm) | 맵 + AMCL + Nav2 | **FMS 연동은 이 모드만** | [photo/README.md](photo/README.md) |
| 사람 모드 | 사람 (1.7 m) | 맵 없이 LiDAR VFH | 혼자 실험용 | [person/README.md](person/README.md) |

**모드마다 폴더가 따로 있고, 각 폴더만으로 실행·시험·개발할 수 있다** (12-16 분리). 공통 코드(`vision.py`, `sensors.py` 등)는 두 폴더에 각각 들어 있어서, 한쪽을 고쳐도 다른 쪽에 영향이 없다. 공통 버그를 고칠 때는 두 폴더를 다 고쳐야 한다.
실행 방법, 옵션, 검증 상태, 알려진 문제는 각 폴더의 README에 있다.

## V3: 이어받은 것과 추가한 것

### 이어받은 것 (V1·V2, 이전 담당자)
- **브랜치:** `feature/person-following-v2`(2fcba9b)에서 갈라 시작했다. 기존 파일은 고치지 않았고, 이 폴더만 새로 추가했다.
- **`ncnn_adapter.py`:** V2 `Servers/AI/experiments/person_following_v2/on_device/ncnn_adapter.py`를 수정 없이 그대로 쓴다 (YOLO26n NCNN을 Pinky CPU에서 실행).
- **방향:** V2의 on-device 방식(로봇 안에서 바로 검출)을 이어받았다.
- **V1·V2 실측에서 얻은 것:** 사람 전신이 보이려면 3.5~4 m가 필요하고, 정지 1.0 m·통로 ±0.20 m는 축소 농장 맵과 안 맞는다. 그래서 맵 크기에 맞는 **사진 카드 추종**으로 바꿨다.

### 쓰지 않은 것
- V1의 AI Server 파이프라인: MJPEG 스트림, SSH 터널, 전용 모터 노드, 제어권 상태기계.
- 대신 기존 `pinky_bringup`의 `/cmd_vel`을 그대로 쓰고, 판단은 이 폴더의 상태 머신이 한다.

### V3에서 추가한 것
- **상태 머신:** WAIT → FOLLOW → PURSUE(사라진 지점까지) → SEARCH(떠난 쪽으로 최대 360° 회전)
- **사진 모드:** 사용자가 만든 맵 `mate2_aligned_swapped` + AMCL + Nav2로 FOLLOW·PURSUE·SEARCH 전부 이동
- **사람 모드:** 맵 없이 LiDAR VFH로 회피 (실험용)
- **FMS 연동 (`--fms N`, 사진 모드):** FM AI 서버의 방향·거리로 추종하고 상태를 보고한다.
- **예외 옵션 (12-16, 기본 꺼짐):** `--pursue-max-lin`, `--pursue-hold`, `--yield-wait`, `--depth-reason` → [photo/README.md](photo/README.md)
- **안전 (두 모드 공통):**
  - 속도 상한: 0.10 m/s, 0.5 rad/s를 넘는 설정은 실행을 거부한다.
  - 센서가 끊기면 정지하고, 정면에 장애물이 있으면 전진하지 않는다.
  - 제자리 회전 전에 충돌을 검사한다.
  - Nav2 명령도 같은 안전 검사를 거친다. 후진은 없다.
  - 혼자 실행은 dry run이 기본이고 `--drive`를 줘야 움직인다. FMS 연동(`--fms N`)은 FM의 START가 출발 신호라 기본으로 주행하고, `--dry-run`을 주면 안 움직인다.
- **시험:** 로봇 없이 노트북에서 도는 회귀 시험 (아래)

> **상태 (12-16):** 노트북 시험은 전부 통과했다. **이 폴더의 코드는 아직 로봇에서 달려 보지 않았다.** dry run → 주행 순서로 확인해야 한다. FMS 연동은 FM 쪽 변경이 협의 중이다 (`photo/FMS_follow_proposal.md`).

## 디렉토리 구조

```text
Hardware/Mate/person_following_v3/
├── README.md                     # 이 문서 (안내)
├── .gitignore                    # 실험 기록·venv·모델 제외 (맵 파일은 저장소에 없음, 따로 복사)
├── photo/                        # 사진 모드 + FMS 연동 (이 폴더만으로 실행)
│   ├── README.md                 # 실행·옵션·검증·알려진 문제
│   ├── main.py, config.py, fsm.py          # 사진 모드만 (모든 이동은 Nav2)
│   ├── nav.py, fms_link.py                 # Nav2 목표, FMS 연결 (YIELD·blocked·depth 포함)
│   ├── nav_map.launch.py, nav_map.yaml     # 맵 + AMCL + Nav2 (혼자 시험용)
│   ├── nav2_follow.yaml                    # 팀 Nav2에 추종 때만 덮어쓸 값 4개 (--team-nav2 1)
│   ├── vision.py, sensors.py, recorder.py, viewer.py, ncnn_adapter.py   # 공통 코드 사본
│   ├── run.sh, setup.sh          # [Pinky] ./run.sh --fms 2 --ns /mate2 ... (예전처럼 ./run.sh photo ... 도 됨)
│   ├── cam_udp.py                # [Pinky] 카메라 영상 → FM 서버 (UDP 5000), mate3에서 가져옴
│   ├── SPEC.md, SPEC_photo.md, SPEC_exceptions.md, SPEC_common.md  (FM 제안 문서는 Docs/FMS_follow_proposal.md, 추종 AI 서버는 Servers/AI/follow/)
│   └── tests/                    # 사진 23장면 + fms_link·예외 옵션·팀 Nav2 단위 시험
├── person/                       # 사람 모드 (이 폴더만으로 실행, 지금은 손대지 않음)
│   ├── README.md
│   ├── main.py, config.py, fsm.py, vfh.py   # 사람 모드만 (카메라 + LiDAR VFH, Nav2 없음)
│   ├── fms_link.py               # 가짜 FM 장면 시험용 (사진 전용 예외 처리 없음)
│   ├── vision.py, sensors.py, recorder.py, viewer.py, ncnn_adapter.py   # 공통 코드 사본
│   ├── run.sh, setup.sh          # [Pinky] ./run.sh --drive ... (예전처럼 ./run.sh person ... 도 됨)
│   ├── SPEC.md, SPEC_person.md, SPEC_common.md
│   └── tests/                    # 사람 22장면 + fms_link 단위 시험
└── extras/                       # 지금 안 쓰는 것 (SLAM·맵 없는 Nav2 실험, 부하 측정, 지난 설계 메모) → extras/README.md
```

## 실행 환경 (공통)

- **하드웨어·OS:** Raspberry Pi 5, Ubuntu 24.04, Python 3.12, ROS 2 Jazzy
- **기존 소프트웨어:** Pinky Pro 워크스페이스 `~/pinky_pro` (`pinky_bringup`, `sllidar_ros2`), Nav2 (사진 모드)
- **Python 패키지:** rclpy, picamera2/libcamera, OpenCV, NumPy, ncnn (`setup.sh`가 venv에 설치)
- **모델 (저장소 제외):** YOLO26n NCNN `yolo26n_ncnn_model/` (`model.ncnn.param`, `model.ncnn.bin`). 이 폴더 또는 `~/yolo26n_ncnn_model`에 둔다.
- **로봇:** mate2. 혼자 시험은 `ROS_DOMAIN_ID=12`, **FMS 연동은 도메인 10 + FM 로봇 번호 2** (`--fms 2`, `cam_udp.py 2`)

## 회귀 시험 (노트북, 로봇 없이)

```bash
cd photo  && bash tests/run_tests.sh    # 사진 23장면 + fms_link + 예외 옵션 + 팀 Nav2
cd person && bash tests/run_tests.sh    # 사람 22장면 + fms_link
```
- **가짜 세계** (`tests/sim_world.py`): 벽, 사람·카드 움직임, LiDAR, odom, 가짜 Nav2, 가짜 FM 서버를 흉내 내서 코드를 그대로 돌린다.
- 장면마다 명령·출력 전체의 해시를 각 폴더 `tests/golden.sha256`과 비교한다. 같으면 동작이 한 줄도 안 바뀐 것이다. 폴더를 나눈 뒤에도 해시는 나누기 전과 같다.
- 45장면 = 사람 22 + 사진 23 (가짜 FM 서버 장면 포함). 장면 목록은 각 모드 문서의 "검증 상태"에 있다.
