# Person Following V2 (Pinky Pro 온디바이스)

Raspberry Pi 5에서 카메라 입력, 사람 검출, 대상 잠금과 로컬 안전 판단을 수행하는 V2 개발 브랜치다. Pinky Pro에서 실제 저속 추종을 검증하는 것이 목표이며, 현재 실행 경로는 무출력이다. 기존 서버 기반 구현과 운영 문서는 [V1 브랜치의 README](https://github.com/sesac-robotics/fms_repo_2/blob/feature/person-following-v1/Servers/AI/person_following/README.md)에 있다.

## 전체 파이프라인

```text
[Pinky Pro / Raspberry Pi 5]
  단일 Picamera2 카메라 → YOLO26n NCNN → Target Lock → Target Observation v1
                                                      ↓
                                        BboxPolicy → LocalFollow ← 로컬 LaserScan + base TF
                                                      ↓
                                     현재 NoMotionSink → (0.0, 0.0)
                                     실주행 연결 예정 → 기존 Motor Controller + Watchdog
```

- NCNN 모델은 카메라 세션에서 한 번 로드한다. 검출 결과는 세션·대상·잠금 세대로 구분한다. 잠금 이후 상실이나 모호한 관측이 발생하면 정지하며 운영자가 새 대상을 선택해야 한다.
- `BboxPolicy`는 정규화된 박스 중심과 잠금 시의 박스 높이 대비 변화를 사용한다. 기준은 안정적인 연속 관측으로 고정한다. 현재 실제 관측에 가시성·자세·크기의 신뢰 근거가 없어 정지하며, 중심 오차를 회전 명령으로 바꾸는 조건은 미확정이다.
- LiDAR는 카메라와 독립적으로 경로와 장애물을 검사한다. 현재 기준은 정지 1.0 m, 재개 1.1 m, 타임아웃 300 ms, 전방 통로 반폭 0.20 m, 최대 각도 간격 6°다. 기존 공용 코드의 명령 lease, 피드백 검사 및 XL330 Bus Watchdog을 재사용한다.
- 추종 입력은 로봇에서 처리한다. 모니터링과 시험용 SSH는 별도 경로다. Camera–LiDAR 투영, 정밀 거리 및 DeepStream은 별도 연구 기록으로 보존했다.

## 디렉터리 구조

```text
Servers/AI/
├── person_following/                     # V1과 공유하는 패키지
│   ├── robot_control/                    # 로컬 안전 판단, 모터 어댑터, Watchdog
│   └── sensor_fusion/                    # LaserScan 자료형과 로컬 경로 검사 재사용
└── experiments/person_following_v2/
    ├── integration/                     # 카메라→관측→정책→로컬 안전 통합 진입점
    ├── on_device/                       # NCNN 어댑터, 원본 카메라 소비, 대상 잠금
    ├── bbox_policy/                     # 상대 박스 정책과 단위 시험
    ├── controller/                      # LocalFollow, LiDAR 안전 및 무출력 시험
    ├── monitoring/                      # 카메라 캡처, 시각 진단과 이전 융합 실험
    └── deepstream/                      # 보존용 DeepStream 실험 소스
Docs/development/person_following_v2/      # 설계·실험 기록과 인수인계
```

## 실행 환경과 모델

| 항목 | 확인한 구성 |
|---|---|
| 로봇 | Pinky Pro, Raspberry Pi 5, ARM64, ROS 2 Jazzy |
| 온디바이스 Python | Python 3.12.3, 기존 독립 venv, NCNN `1.0.20261020` |
| 카메라 | Picamera2, 640×480, 원본 배열 직접 전달 |
| YOLO26n export | CPU 2 threads, 입력 `in0` 320×320, 출력 `out0` 84×2100, 사람 클래스 0 |

실행 호스트에 검증한 `model.ncnn.param`과 `model.ncnn.bin`을 미리 준비한다. 모델 가중치, 영상, 원시 실험 출력 및 장치별 설정은 로컬에서 관리한다. 이 브랜치의 [CPU export 코드](../experiments/person_following_v2/on_device/export_cpu.py)는 당시 격리 환경의 경로와 버전을 기록한다.

| 파일 | SHA-256 |
|---|---|
| `yolo26n.pt` | `9b09cc8bf347f0fc8a5f7657480587f25db09b34bf33b0652110fb03a8ad4fef` |
| `model.ncnn.param` | `906bfc2faab37ce4f351cd31dd3247e74e1c4c48b65fc2f133bdd477e52a9159` |
| `model.ncnn.bin` | `46b25571cb0d1edfba4c977927c37dde751cb9a84438cc3968ca47c96e77d9ed` |

## 실행 방법

### CPU 검증

저장소 루트에서 Python, NumPy, PyYAML을 사용할 수 있는 환경으로 실행한다. 아래 테스트는 로컬 장치를 열지 않는다.

```bash
ai_dir="$PWD/Servers/AI"
v2_dir="$ai_dir/experiments/person_following_v2"

(cd "$v2_dir/integration" && \
  PYTHONPATH="$ai_dir:$v2_dir/controller" \
  python3 -B -m unittest -v test_box_only test_policy test_actual_integration)
(cd "$v2_dir/controller" && \
  PYTHONPATH="$ai_dir" \
  python3 -B -m unittest -v test_relative_local test_local_follow)
(cd "$ai_dir/experiments/person_following/robot_control" && \
  PYTHONPATH="$ai_dir" \
  python3 -B -m unittest -v test_dxl_safety test_motor_node_stub)
```

### Pi 무출력 카메라 시험

기존 ROS 환경에서 로봇의 로컬 LiDAR·TF 토픽을 준비한다. 모터 노드는 실행하지 않는다. 실제 카메라를 열기 전에 카메라 소유권이 비어 있는지 확인하고, 시험 종료 후 장치가 반환됐는지 확인한다. 아래 예시는 ROS 도메인 11에서 확인한 `mate1` 구성이다. 로봇 프로파일과 실행 경로를 장치에 맞춰 지정한다.

```bash
source /opt/ros/jazzy/setup.bash
# 설치된 로봇 ROS 워크스페이스 setup.bash도 source한다.
export ROS_DOMAIN_ID=11
export NCNN_PYTHON=/path/to/ncnn-venv/bin/python
export NCNN_MODEL_DIR=/path/to/ncnn-model
export ROBOT_PROFILE=/path/to/local/mate1.yaml
export ROBOT_CONTROL=/path/to/local/control.yaml

ai_dir="$PWD/Servers/AI"
v2_dir="$ai_dir/experiments/person_following_v2"
run_dir="$(mktemp -d)"
export PYTHONPATH="$v2_dir/integration:$v2_dir/controller:$v2_dir/on_device:$ai_dir${PYTHONPATH:+:$PYTHONPATH}"
export PFV2_LOCAL_OPEN_CONFIG="$run_dir/open.json"

"$NCNN_PYTHON" -B - <<'PY'
import hashlib
import json
import os
from pathlib import Path
from person_following.settings import read_yaml

profile = Path(os.environ['ROBOT_PROFILE']).resolve(strict=True)
control = Path(os.environ['ROBOT_CONTROL']).resolve(strict=True)
Path(os.environ['PFV2_LOCAL_OPEN_CONFIG']).write_text(json.dumps({
    'settings': {'track_id': 1, 'lock_generation': 1, 'robot_id': 'mate1',
                 'source_id': 'v2-no-motion'},
    'safety': read_yaml(control)['spatial']['vision_safety'],
    'live_profile': str(profile),
    'live_profile_sha256': hashlib.sha256(profile.read_bytes()).hexdigest(),
}))
PY

"$NCNN_PYTHON" -B "$v2_dir/integration/assembly.py" \
  --capture-module "$v2_dir/monitoring/local_capture.py" --confirm-exclusive-owner \
  --controller-module "$v2_dir/integration/integrated_controller.py" \
  --param "$NCNN_MODEL_DIR/model.ncnn.param" --weights "$NCNN_MODEL_DIR/model.ncnn.bin" \
  --source v2-no-motion --epoch 1 --target-id 1 --generation 1 --sole-person \
  --session-state "$run_dir/state.json" --output "$run_dir/result" \
  --frames 10000 --seconds 40 --deadline-ms 500 --threads 2
```

`--sole-person`은 한 명만 있는 무출력 시험에서 운영자가 선택하는 옵션이다. 유효한 박스가 들어올 때까지 첫 잠금이 보류된다. 시험 결과는 `producer-observations.jsonl`, `raw-capture-diagnostics.jsonl`, `assembly-summary.json`에서 확인한다. 세션 종료 시 `eof_ack`, 비워진 캐시, 출력 이력을 함께 확인한다.

## 현재 구현 및 검증 상태

| 항목 | 결과 |
|---|---|
| YOLO26n + NCNN 실기 | 승인된 영상 300프레임 16.12 FPS, 파일 읽기·처리 P95 63.97 ms |
| 이전 로컬 관측 경로 | 원본 카메라에서 유효 관측 439개 전달, 대상 유지 29.39초, ingress→제어기 P95 91.07 ms |
| 최신 통합본 CPU 시험 | MacBook과 Pi에서 정책·제어·연결 테스트 23개 통과. MacBook에서 모터 및 Watchdog 모의 시험 20개 통과 |
| 최신 통합본 실기 | 실제 카메라 두 차례 총 1,053프레임 처리. 화면 가장자리 조건에서 유효 잠금 0개. 미리보기는 확인했고 SSH 시간 초과로 세 번째 시험은 시작하지 못함 |
| Torque OFF | 실제 피드백과 Odometry 확인. 종료 후 양쪽 모터의 Torque·Goal Velocity·Watchdog 0 및 UART 해제 확인 |
| 실제 주행 | 실제 통합 잠금, 물리 Watchdog 트립 및 저속 연속 추종은 검증 대기 |

## 알려진 제한사항과 다음 검증

1. 대상이 화면 가장자리에 걸리면 잠금 전에는 선택을 보류한다. 잠금 후 잘림·상실은 정지 조건이다. 시야 전체에 대상이 들어오도록 미리보기에서 확인한 뒤 전체 경로를 무출력으로 검증해야 한다.
2. 상대 박스 크기는 자세, 가림, 프레이밍에 따라 달라진다. 현재 실제 생산자는 신뢰 가능한 품질 플래그를 제공하지 않아 정지한다. 검증되지 않은 `range_m`과 `bearing_rad`는 비워 둔다.
3. 이전 측정의 지연 시작점은 로컬 프레임 수신이다. 센서 노출부터 제어기까지의 지연과 30초 이상 연속 잠금은 미확인이다.
4. 실제 Watchdog 트립, Torque ON과 저속 추종은 별도 승인과 현장 검증이 필요하다.

### 상세 기록

- [NCNN 실측](../../../Docs/development/person_following_v2/on_device_measured.md)
- [원본 카메라·로컬 전달 시험](../../../Docs/development/person_following_v2/on_device_raw_actual.md)
- [Torque OFF 실기 시험](../../../Docs/development/person_following_v2/torqueoff_actual.md)
- [맥북 마이그레이션 당시 인수인계](../../../Docs/development/person_following_v2/mac_migration_handoff.md)와 [이관 후 검증](../../../Docs/development/person_following_v2/macbook_validation.md)
- [상대 박스 정책](../experiments/person_following_v2/bbox_policy/README.md)과 [DeepStream 시험 기록](../../../Docs/development/person_following_v2/deepstream.md)

인수인계 해시 목록은 Windows에서 가져오기 직전의 원본을 기록한다. 공개 브랜치에는 맥북 통합 변경과 문서 경로 정리가 포함됐다.
