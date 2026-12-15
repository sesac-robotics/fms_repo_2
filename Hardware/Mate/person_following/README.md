# Person Following V1 (Pinky Pro 실행)

Pinky Pro(mate1)에서 사람 추종 V1을 실행하기 위한 설정 예시와 실행 스크립트다.

- **코드 위치:** 실행 코드는 AI Server와 공용 패키지인 [`Servers/AI/person_following`](../../../Servers/AI/person_following/README.md)에 있다. 로봇 쪽 모듈(`camera/`, `sensor_fusion/`, `robot_control/`)이 공용 모듈(`settings.py`, `geometry.py`, `sensor_fusion/scan.py` 등)에 의존해서 패키지를 나누지 않았다. 이 디렉토리에는 코드를 중복해 두지 않는다.
- **기존 패키지:** `Hardware/Mate/pinky_bringup`은 수정하지 않았다. 전용 모터 어댑터는 vendor `Pinky` 노드와 `DynamixelDriver`를 상속해 사용한다.

> **상태:**
> - 센서와 무주행(dry run) 실행은 검증했다.
> - **모터 구동은 완료된 기능이 아니다.** 바퀴를 띄운 상태에서 0.05 m/s 명령이 바퀴와 odom까지 전달되는 것만 확인했다.
> - 강제 종료 정지 시험(W1–W5)은 끝나지 않았다.
> - Bus Watchdog 오트립 문제가 남아 있다.
> - 실제 연속 추종은 완료하지 못했다.

## 로봇 쪽 구성

```text
Picamera2 → camera_stream_app ── MJPEG(5000) ─────────────────┐
RPLIDAR /mate1/scan, TF → sensor_fusion/bridge (127.0.0.1:5091)┤→ SSH 터널 → AI Server
                                                                │
AI follow-input ← 터널(127.0.0.1:<AI_PORT>) ← robot_node (20 Hz, 로컬 LiDAR 판단, 제어권 상태기계)
                                               └→ /mate1/person_following/motor_cmd (300 ms lease)
                                                    → motor_node (전용 어댑터, dxl_safety) → XL330 ×2 (/dev/ttyAMA4)
```

| 모듈 (`Servers/AI/person_following/…`) | 로봇에서의 역할 |
|---|---|
| `camera/camera_stream_app.py` | 촬영 시각과 촬영 서명을 포함한 MJPEG 스트림 |
| `sensor_fusion/bridge.py` | LaserScan·TF·로봇 시각을 읽기 전용 HTTP로 제공(loopback) |
| `robot_control/robot_node.py`, `controller.py`, `follow_state.py`, `shadow.py` | AI 관측과 로컬 LiDAR·odom을 결합해 전진 후보와 STOP을 판단한다. 제어권(FOLLOW/HOLD/PAUSE…)을 관리하고 Shadow를 비교한다. |
| `robot_control/motor_node.py`, `dxl_safety.py`, `actuation.py` | 전용 모터 어댑터. 안전 초기화, Bus Watchdog, 300 ms 명령 lease, 단독 명령 경로를 확인한다. |
| `robot_control/motor_session.py` | 기존 모터 노드 ↔ 전용 어댑터 전환과 복구(무주행 검증용) |

## 디렉토리 구조

```text
Hardware/Mate/person_following/
├── README.md
├── .gitignore                 # 실제 프로필·키·로그·패키지 결과물 제외
├── config/
│   └── mate1.example.yaml     # 로봇 프로필 예시 (주소·보정값은 로컬에서 지정)
└── scripts/
    ├── package_pinky.sh       # 저장소에서 Pinky용 패키지 압축 파일 생성 (네트워크 사용 없음)
    ├── run_sensors.sh         # [Pinky] 카메라 스트림 + 스캔 브리지 시작·종료·상태
    └── run_dry_run.sh         # [Pinky] robot_node 무주행 실행 (--enable-motion 거부)
```

## 실행 환경

- **하드웨어·OS:** Raspberry Pi 5 (메모리 2 GB), Ubuntu 24.04, Python 3.12, ROS 2 Jazzy
- **기존 소프트웨어:** Pinky Pro 워크스페이스 `~/pinky_pro`(`pinky_bringup`, `sllidar_ros2`)
- **Python 패키지:** rclpy, tf2_ros, picamera2/libcamera, Flask 3.1, OpenCV 4.10, NumPy 1.26, PyYAML 6, dynamixel_sdk
- **모터:** Dynamixel XL330-M288-T ×2 (ID 1, 2), `/dev/ttyAMA4`, 1 Mbps, Protocol 2.0, 펌웨어 46 이상
- **장치별 파일(저장소 제외):**
  - 로봇 프로필 `sensor_fusion/mate1.yaml`
  - 카메라 보정 파일
  - 촬영 서명 키(32바이트, 권한 0600, AI Server로 보내지 않음)
  - SSH 터널 설정

## 기본 실행 방법

1. **패키지 준비**(개발 PC에서 실행):
   ```bash
   Hardware/Mate/person_following/scripts/package_pinky.sh
   ```
   결과 압축 파일을 Pinky의 `$HOME`에 풀면 `~/person_following/`이 생긴다.
2. **프로필 준비:** `config/mate1.example.yaml`을 `~/person_following/sensor_fusion/mate1.yaml`로 복사한다. 주소, 보정 파일, 좌표 변환은 해당 로봇에서 확인한 값으로 채운다.
3. **센서 시작**(Pinky):
   ```bash
   PROFILE=~/person_following/sensor_fusion/mate1.yaml FOLLOW_CAMERA_KEY_FILE=~/person_following/camera/capture.key \
     ./run_sensors.sh start      # status / stop
   ```
   기존 카메라 서비스가 같은 포트를 쓰고 있으면 시작하지 않는다.
4. **AI Server 연결:**
   - SSH 터널로 카메라와 브리지를 AI Server에 연결하고, AI follow-input API를 로봇의 loopback 포트로 연결한다.
   - AI 모니터에서 대상을 잠그고 세션 ID, 대상 ID, lock generation을 확인한다.
5. **무주행 실행**(Pinky, 속도 발행 없음):
   ```bash
   PROFILE=~/person_following/sensor_fusion/mate1.yaml AI_PORT=<터널 포트> \
     ./run_dry_run.sh <SESSION> <TRACK_ID> <LOCK_GENERATION> --shadow
   ```
   `--shadow`를 주면 제어권 후보 A·D·E·F를 같은 입력으로 비교해 JSONL에 기록한다. 결과 요약에는 `Servers/AI/experiments/person_following/robot_control/shadow_authority_report.py`를 쓴다.

### 모터 구동 (별도 현장 승인 필요, 이 디렉토리에 스크립트 없음)

모터 전환과 구동 절차는 [robot_control/README.md](../../../Servers/AI/person_following/robot_control/README.md)에 있다. 다음 조건을 지킨다.

- **시작 전:** 바퀴를 띄운 상태에서 시작한다. 물리 전원 차단 수단을 확보한다.
- **기존 모터 노드:** `pinky_bringup`을 정지한 뒤 전용 `motor_node --hardware-approved`를 실행한다. 끝나면 기존 노드를 복구한다.
- **robot_node:**
  - `--enable-motion --camera-key-file …`이 필요하다.
  - 출발은 운영자의 `SIGUSR1` 1회, 해제는 `SIGUSR2`다.
  - 자동 재시작과 재시도는 없다.
- **고정값:** 속도 0.05 m/s, 회전 비활성, 정지 1.0 m / 재개 1.1 m, 300 ms lease, Bus Watchdog 100 ms. 이 값을 바꾸지 않는다.
- **조합:** E 경로와 `transient_pause`(F)는 실기 모터 시험을 끝내지 못했다.

## 현재 검증 상태

| 항목 | 결과 |
|---|---|
| 카메라·브리지·무주행 robot_node | ✅ 라이브 dry run 다수 |
| Shadow F | ✅ 통신 단절 0.5 s(1회 재개, 1회 해제), 3 s·10 s(PAUSE 시작 후 1.0 s에 해제, 단절 중 이동 0) |
| 제어 경로 A, 바퀴를 띄운 상태 | ⚠️ 1회 0.164 s 구동 후 카메라 만료로 해제(odom 최대 0.0476 m/s, 누적 7.6 mm) |
| W0 안전 초기화 | ✅ 토크 ON 과정에서 엔코더 변화 ≤ 1 tick, Bus Watchdog 되읽기 [5, 5] |
| W1–W5 강제 종료 정지 | ❌ 미완료 |
| 바닥 연속 직선 추종 (0.05 m/s) | ❌ 미완료 |

## 알려진 문제와 제한사항

- **Bus Watchdog 오트립:**
  - 모터를 켠 어댑터에서 메인 스레드가 vendor publish(`_publish_tf`) 안에서 316–341 ms 멈췄고, 100 ms Watchdog이 트립했다. 두 번 모두 새 ROS 노드가 연결되던 시점이었다.
  - 동작은 안전 측이다(정지, 토크 OFF, 래치). 다시 쓰려면 어댑터를 새로 기동해야 한다. 원인은 미확정이다.
- **프로세스 정지 시 최종 수단:** 강제 종료나 응답 정지에서 정지가 실기로 검증되지 않았다. 물리 전원 차단이 최종 수단이다.
- **기존 bringup 기동 위험:**
  - vendor 초기화는 토크를 켠 뒤 Goal 0을 쓴다. 재부팅 직후 Goal Velocity 445가 관찰됐다. 1회 관찰에서는 회전이 없었다.
  - 기존 bringup을 기동하기 전에는 바퀴를 띄운다.
- **직렬 포트 소유자 확인:** `fuser` 조회 권한이 필요하다. 시험 중에는 임시로 읽기 전용 sudo 항목을 썼다. 이 설정은 저장소에 포함하지 않았고, 시험 후 제거 대상이다.
- **네트워크:** 무선 지연과 카메라 관측 만료가 잦아, 실제 이동 후보 시간이 짧다. 상세는 `Docs/development/person_following/stabilization/32_follow_policy_review.md`, `33_follow_policy_implementation.md`에 있다.
