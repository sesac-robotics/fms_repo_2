# Person Following V1 (AI Server + 공용 패키지)

Pinky Pro(mate1)가 사용자가 지정한 한 사람을 따라가도록 만드는 V1 파이프라인이다. 이 디렉토리는 하나의 Python 패키지 `person_following`이다.

- AI Server는 탐지·추적·Re-ID·대상 잠금·공간 판단을 실행한다.
- Pinky는 같은 패키지의 `camera/`, `sensor_fusion/`, `robot_control/`을 사용한다.
- 로봇 쪽 실행 방법은 [Hardware/Mate/person_following](../../../Hardware/Mate/person_following/README.md)에 정리했다.

> **상태 요약:** V1 개발은 종료했다.
> - 무주행 검증과 단위 시험은 대부분 완료했다.
> - **바닥에서 실제 연속 추종은 안정적으로 완료하지 못했다.** 바퀴를 띄운 상태에서 0.05 m/s 명령이 바퀴와 odom까지 전달되는 것만 확인했다.
> - 실기 미검증 항목과 알려진 문제는 아래 [검증 상태](#현재-구현-및-검증-상태)와 [알려진 문제](#알려진-문제와-제한사항)를 본다.
> - 후속 V2 파이프라인은 별도 브랜치에서 개발 중이다.

## 전체 파이프라인

```text
[Pinky]  Picamera2 ─ camera_stream_app (MJPEG + 촬영 시각 + HMAC 촬영 서명) ──┐
         RPLIDAR /scan, TF ─ sensor_fusion/bridge (loopback HTTP, 읽기 전용) ─┤ SSH 터널
                                                                               ▼
[AI Server]  api.py (FastAPI/WebSocket, 세션·모니터 UI)
             └ session.py → pipeline.py
                 ├ detector.py        DEIMv2-Pico (사람 클래스, imgsz 480, conf 0.15)
                 ├ Deep OC-SORT       ultralytics 8.4.218 (selected_configs/…/deepocsort.yaml)
                 ├ reid_policy.py     OSNet x1_0 Re-ID, Hybrid 실행, 외형 게이트와 복구 검증
                 ├ 대상 잠금          logical target ID + lock generation (재잠금 시 증가)
                 ├ geometry.py / lidar.py / sensor_fusion/fusion.py   방위·거리 추정, 카메라–LiDAR 결합
                 └ sensor_fusion/vision_safety.py   following intent (LiDAR 게이트형 / LiDAR 미사용형)
             └ GET /api/sessions/{id}/follow-input  (로봇이 loopback 터널로 폴링)
                                                                               ▼
[Pinky]  robot_control/robot_node.py  (20 Hz)
           ├ 로컬 LiDAR 경로 판단 (sensor_fusion/path_safety.py)
           ├ controller.py      전진 0.05 m/s / 정지 1.0 m / 재개 1.1 m, 회전은 기본 비활성
           ├ follow_state.py    제어권 상태기계 (FOLLOW·HOLD·PAUSE·REACQUIRING·DISARMED·FAULT)
           └ shadow.py          무주행 Shadow 비교 (A, D, E, F, RO)
         → /mate1/person_following/motor_cmd (TwistStamped, 300 ms lease)
         robot_control/motor_node.py  전용 모터 어댑터 + dxl_safety.py
         → Dynamixel XL330-M288-T ×2 (Protocol 2.0, 속도 모드, Bus Watchdog 100 ms)
```

운영자는 AI Server 모니터 UI(`monitor.html`)에서 대상을 잠근다. 로봇 출발과 해제는 robot_node에 보내는 신호로 한다(`SIGUSR1` 출발 1회, `SIGUSR2` 해제).

## 디렉토리 구조

```text
Servers/AI/
├── person_following/                 # 운영 패키지 (AI Server + Pinky 공용)
│   ├── api.py                        # FastAPI·WebSocket, 세션 등록, follow-input, 모니터
│   ├── session.py                    # 세션별 스트림·대상 상태, 잠금 세대(lock generation)
│   ├── pipeline.py                   # 탐지→추적→Re-ID→대상 잠금, 프레임 텔레메트리
│   ├── detector.py                   # DEIMv2 어댑터 호출 (experiments/detection/evaluate_deimv2.py)
│   ├── reid_policy.py                # Deep OC-SORT 연계 외형 게이트, Re-ID 복구 검증
│   ├── control.py                    # 대상 관측, 상실 방향 판단
│   ├── geometry.py, lidar.py         # 카메라 기하·거리 추정, LiDAR–박스 결합
│   ├── video.py, ros_source.py       # 파일·라이브 입력, 선택적 ROS 입력
│   ├── local_proxy.py                # localhost → 컨테이너 HTTP/WebSocket 전달 (개발용)
│   ├── monitor.html, monitor.js      # 대상 선택·상태 모니터 UI
│   ├── config.yaml, control.yaml     # 모델·추적 설정, 공간·추종 기준 (control.yaml이 실행 설정)
│   ├── streams.example.yaml, ros_streams.example.yaml   # 입력 소스 예시 (실제 파일은 Git 제외)
│   ├── target_information.schema.json                   # follow 관측 스키마
│   ├── api-requirements.txt          # FastAPI 계열 고정 버전
│   ├── selected_configs/             # 실행에 필요한 선택 설정 스냅샷 (results/로 복사해서 사용)
│   ├── test_tracking_initialization.py
│   ├── camera/                       # [Pinky] MJPEG 카메라 서비스, 기존 ROS 이미지 발행기
│   ├── sensor_fusion/                # 스캔 브리지(Pinky)·시간 동기·투영·경로 판단·진단
│   └── robot_control/                # [Pinky] 컨트롤러·제어권·Shadow·전용 모터 어댑터
│       └── README.md                 # 로봇 제어 실행·모터 전환 절차 상세
├── experiments/                      # 오프라인 평가·튜닝·시험 (README 참고). 단, detection/evaluate_deimv2.py,
│                                     # reid/target_tracking/{io_data,pipeline}.py, reid/models/adapters.py는 운영 코드가 import한다
├── run_deimv2.sh, run_rfdetr.sh      # 탐지 모델 평가 일괄 실행 (실험용)
└── .gitignore                        # data/, results/, models/, 장치별 설정, 가중치 제외
```

### 주요 기술과 모델

| 단계 | 사용 기술 | 선택 근거·문서 |
|---|---|---|
| 탐지 | DEIMv2-Pico (HGNetv2, COCO 사전학습, `Intellindust/DEIMv2_HGNetv2_PICO_COCO`) | `Docs/development/person_following/stabilization/04_detection_optimization.md` |
| 추적 | Deep OC-SORT (ultralytics 8.4.218 구현) | `experiments/tracking/`, 선택 설정 `deepocsort.yaml` |
| Re-ID | OSNet x1_0 (torchreid 공식 가중치), Hybrid 실행 정책 | `experiments/reid/`, `selected_configs/reid/` |
| 서버 | FastAPI 0.165, Uvicorn 0.55, WebSocket | `api-requirements.txt` |
| 로봇 | ROS 2 Jazzy, rclpy, Picamera2, Flask, dynamixel_sdk | `Hardware/Mate/person_following/README.md` |

## 실행 환경과 의존성 (AI Server)

- **환경:** Ubuntu 기반 컨테이너, Python 3.12, CUDA GPU(검증: torch 2.15.0+cu134, ultralytics 8.4.218, OpenCV 5.1, NumPy 2.5). CPU에서는 단위 시험만 확인했다.
- **패키지:**
  - `api-requirements.txt`
  - torch, torchvision, ultralytics==8.4.218, opencv-python, numpy, pyyaml, huggingface_hub
  - Re-ID 추가 의존성: `experiments/reid/adapter_dependencies.txt`
- **모델:** 저장소에 넣지 않으며, 다음과 같이 준비한다.
  1. DEIMv2 공식 저장소를 `Servers/AI/models/DEIMv2`에 둔다(`experiments/detection/evaluate_deimv2.py`가 이 경로를 import한다).
  2. DEIMv2-Pico 가중치는 Hugging Face 캐시에 미리 받아 둔다. 실행 중에는 `HF_HUB_OFFLINE=1`로 다운로드하지 않는다.
  3. OSNet 체크포인트와 torchreid 소스는 `experiments/reid/prepare_models.py`로 `experiments/reid/models/{checkpoints,upstream,deps}`에 받는다. 네트워크가 필요하다.
- **선택 설정:** 실행 설정은 `results/` 아래 경로를 참조한다. 스냅샷을 복사한다.
  ```bash
  cd Servers/AI
  mkdir -p results && cp -r person_following/selected_configs/. results/
  ```
  | 파일(`results/` 기준) | sha256 앞 16자리 |
  |---|---|
  | `reid/event_driven/final_config.yaml` | `12aa0956987d384b` |
  | `reid/recovery_optimization/selected_config.yaml` | `a99d7435dc1d0be4` |
  | `tracking/tuning/final_optimization/final_configs/deepocsort.yaml` | `24344feb0dd41c48` |
  | `reid/target_tracking/runs/20261128T143437985633Z/inputs/target_initialization.csv` (API seed) | `3fb9eeee5fdb192f` |
- **입력 소스:** `streams.example.yaml` 또는 로봇용 프로필(`Hardware/Mate/person_following/config/mate1.example.yaml` 형식)을 복사해 로컬 파일로 만들고 `FOLLOW_STREAM_CONFIG`로 지정한다. 실제 주소와 보정 파일은 커밋하지 않는다.

## 기본 실행 방법

```bash
cd Servers/AI
FOLLOW_CONFIG=person_following/control.yaml \
FOLLOW_STREAM_CONFIG=/path/to/local/streams.yaml \
HF_HUB_OFFLINE=1 python -m uvicorn person_following.api:app --host 127.0.0.1 --port <PORT>
```

- 서버는 loopback에 바인딩한다. 로봇·브라우저와는 SSH 터널로 연결한다.
- 브라우저에서 `http://127.0.0.1:<PORT>/`에 접속하고 세션을 열어 대상을 잠근다.
- 로봇은 `GET /api/sessions/<SESSION>/follow-input`을 터널로 폴링한다. 쓰기 요청은 페이지가 발급한 토큰 헤더가 있어야 처리된다.
- 운영 중인 다른 AI 서비스와 포트가 겹치지 않게 비어 있는 포트를 쓴다.

### 시험 (모델·GPU·로봇 불필요)

`Servers/AI`에서 실행한다. `PYTHONPATH=.`가 필요하다.

```bash
PYTHONPATH=.:experiments/person_following/robot_control python -B -m unittest discover -s experiments/person_following/robot_control -p "test_*.py"
PYTHONPATH=. python -B -m unittest person_following.test_tracking_initialization
PYTHONPATH=. python -B -m unittest experiments/person_following/control_interface/test_session_lifecycle.py
for t in test_follow_contract test_lidar_role test_target_identity test_spatial; do PYTHONPATH=. python -B experiments/person_following/control_interface/$t.py; done
for t in test_bridge_server test_bridge_connection test_fusion; do PYTHONPATH=. python -B experiments/sensor_fusion/$t.py; done
```

`test_fusion.py`에는 장치별 `sensor_fusion/mate1.yaml`과 보정 파일이 필요하다. 이 두 파일은 Git에서 제외한다.

## 다른 모듈과의 연결

| 대상 | 방식 |
|---|---|
| Pinky 카메라 | `camera/camera_stream_app.py` HTTP MJPEG (기본 5000). 프레임마다 촬영 시각을 넣고, 키가 있으면 HMAC 서명을 넣는다. |
| Pinky LiDAR/TF | `sensor_fusion/bridge.py` 읽기 전용 HTTP. 로봇의 127.0.0.1:5091에 바인딩하고 터널로 연결한다. |
| Pinky 컨트롤러 | `follow-input` 응답의 대상 ID, lock generation, 방위, 카메라 유효성, following intent |
| 기존 Pinky 패키지 | `Hardware/Mate/pinky_bringup`의 `DynamixelDriver`·`Pinky` 노드를 상속해서만 사용한다. 원본은 수정하지 않았다. |
| FMS·Web | 연결하지 않았다. 독립 실행이다. |

## 현재 구현 및 검증 상태

구분: ✅ 확인 · ⚠️ 부분 확인 · ❌ 미검증 또는 실패

| 기능 | 오프라인·단위 | 실기 (무주행) | 실기 (모터) |
|---|---|---|---|
| 카메라 스트림·촬영 서명 | ✅ | ✅ | – |
| DEIMv2-Pico 탐지, Deep OC-SORT, OSNet Re-ID | ✅ (오프라인 평가) | ✅ 라이브 세션 | – |
| 대상 잠금·논리 대상 ID 유지·재잠금 세대 | ✅ | ✅ | – |
| 카메라–LiDAR 결합, 로컬 LiDAR 경로 판단 (A: 6°, E: occlusion-aware) | ✅ | ✅ (Shadow 비교) | ❌ |
| 컨트롤러 전진 0.05 m/s, 정지 1.0 m / 재개 1.1 m | ✅ | ✅ dry run | ⚠️ 바퀴를 띄운 상태에서 1회 0.164 s 구동 → 바퀴·odom 확인 |
| 회전 제어 (RO 후보) | ✅ | ⚠️ Shadow만 | ❌ (비활성) |
| 제어 경로 E, 정책 `transient_pause`(F) | ✅ Mock·Stub·로그 재생 | ⚠️ Shadow F: 통신 단절 0.5/3/10 s 확인, 대상 변경·장애물 실기 미시험 | ❌ |
| 300 ms 명령 lease (Software Watchdog) | ✅ | ✅ | ⚠️ |
| 안전한 모터 초기화 (Goal 0 확인 후 토크) | ✅ Mock | – | ✅ W0: 토크 ON 중 엔코더 변화 ≤ 1 tick |
| Bus Watchdog 100 ms 설정·되읽기 | ✅ Mock | – | ⚠️ 설정·되읽기 확인. 정상 운전 중 오트립 발생(아래) |
| 강제 종료 시 실제 정지 (W1 SIGTERM, W2 SIGKILL, W3 SIGSTOP, W5) | ✅ Stub | – | ❌ 미완료 |
| 바닥 연속 직선 추종 | – | – | ❌ 미완료 |

상세 기록은 `Docs/development/person_following/stabilization/`에 있다. 요약은 `10_final_report.md`, 정책·모터 안전은 `33_follow_policy_implementation.md`, 문제 목록은 `02_issue_registry.md`를 본다.

## 알려진 문제와 제한사항

1. **실제 연속 추종 미완료.** 다음 결과로 보아 지금 구조에서 연속 이동 시간을 확보하기 어렵다.
   - 무선 구간 지연과 카메라 관측 만료가 잦다(라이브 기준 camera_stale 약 2.4회/s, capture→decision p50 151 ms, p99 236 ms).
   - Shadow 186 s에서 E 경로의 이동 후보 비율은 53.1%였다.
   - F는 제어권 유지 89.8%, 실제 이동 후보 29.3%였다. 재개에 새 관측 3회를 요구하는 규칙이 비용의 큰 몫이다.
2. **Bus Watchdog 오트립(미해결).**
   - 모터를 켠(armed) 전용 모터 노드의 메인 스레드가 정상 운전 중 316–341 ms 멈췄고, 100 ms Watchdog이 트립했다.
   - 같은 멈춤은 300 ms 피드백 감시에도 걸린다.
   - 멈춘 위치는 vendor `_publish_tf → publish` 안이다. ROS(FastDDS) publish 차단으로 추정하지만 재현에 실패해 원인을 확정하지 못했다.
   - 동작은 안전 측이다(정지, 토크 OFF, 자동 재개 없음). 그러나 이 문제가 해결되기 전에는 모터 구동을 신뢰할 수 없다.
3. **강제 종료 정지 검증 미완료.** W1–W5를 실기에서 끝내지 못했다. 프로세스 정지 시의 최종 수단은 물리 전원 차단이다.
4. **기존 bringup 초기화 위험.** vendor 초기화는 토크를 켠 뒤 1 s 후에 Goal 0을 쓴다. 재부팅 직후 Goal Velocity가 445로 읽혔다. 관찰 1회에서는 회전이 없었지만 vendor 코드는 수정하지 않았다.
5. **회전 비활성.** RO 후보는 Shadow 비교까지만 했다.
6. **단일 로봇·단일 대상.** 로봇 ID는 `mate1` 하나로만 검증했다. 시스템 시계 비교, 카메라 보정, 좌표 변환은 로봇마다 다시 확인해야 한다.
7. **DeepStream 실험은 포함하지 않았다.** V2 후보로 별도 브랜치에서 다룬다.
