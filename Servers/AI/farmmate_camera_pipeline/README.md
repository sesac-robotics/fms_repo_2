> 운영 코드와 모델은 `../app/strawberry`, `../assets/strawberry`, `../config/strawberry.yaml`로 이동했습니다. 아래는 원본 시험 기록이며 과거 경로와 명령은 현재 실행 방법이 아닙니다. 현재 실행은 `../README.md`를 참조하세요.

# FarmMate 실물 카메라 검사 파이프라인

## 현재 상태

이 디렉터리는 `farmmate_camera_trial_20261214` 실물 카메라 시험 후보와 그 의존 소스의 **복사본**이다. RC1.1을 바탕으로 카메라 수신, 미리보기, 녹화 기능을 사용한 버전이다. 기존 FarmMate AI 서버에 통합하지 않았으며 `/inspect` API, FM 서버 또는 FMS에 연결된 것으로 간주하면 안 된다. 기존 서버와의 통합·코드 정리·실행 환경 이식은 별도 작업이다.

T02·T05·ResNet50 원본 가중치와 TensorRT 엔진은 이 폴더에 포함한다. 다만 **이 복사본을 독립 환경에서 실행한 적은 없으며**, 원본 워크스페이스와 특정 Python 환경에 묶인 경로가 남아 있다. 이 README에 있는 원본 시험 결과는 복사 전 코드의 결과다. 운영 배포판이 아니라 실물 시험 후보로 취급한다.

## 전체 구성

```text
3번 차량 USB 웹캠
    │ OpenCV 캡처 → JPEG 압축 → HTTP/MJPEG (TCP)
    ▼
노트북: 영상 수신 스레드 → Latest Frame Buffer → 관측 루프 (목표 15 FPS)
    │
    ├→ T02 TensorRT 과실 검출 → BoT-SORT + sparseOptFlow GMC
    │                              → Track ID / 객체 UUID → 관측 품질 평가
    │                              → 대표·예비 관측 및 Crop 선정
    │
    ├→ 실시간 미리보기 R·D (최종 검사와 별도)
    │
    └→ 객체 종료 → SQLite 영속 검사 작업 등록
                  → 단일 검사 Worker / 공유 GPU Lock
                  → T05 숙성도 + ResNet50 병해 → 필요 시 예비 관측 재검사
                  → 객체별 최종 결과 저장
```

차량은 촬영·전송만 담당하고 추론과 추적은 노트북 GPU에서 실행한다. 숙성도와 병해는 각각의 작업으로 관리하지만, 현재 검사 Worker는 하나이고 GPU Lock을 공유한다. **두 모델이 GPU에서 실제 동시 실행된다고 의미하지 않는다.**

## 구성요소

| 구성요소 | 역할 | 주요 소스 |
|---|---|---|
| 카메라 송신 | USB 영상을 받아 소프트웨어 JPEG로 압축, HTTP/MJPEG 송신 | `camera/usb_sender.py` |
| 영상 수신 | 수신 스레드가 가장 최근 프레임을 보관하고, 관측 루프가 목표 주기로 처리 | `releases/farmmate_camera_trial_20261214/run_video.py`의 `Source` |
| T02 | 단일 클래스 과실 BBox 검출. 시험 설정 confidence 0.25, 입력 640 | `run_video.py`, `experiments/detection_reassessment_20261213/pipeline_T02.yaml` |
| 추적·이동 보정 | BoT-SORT로 연속 관측 연결, sparseOptFlow GMC로 카메라 이동 보정 | `pipelines/current/cropai/adapters.py`, `tracker_configs/botsort.yaml`, `motion.py` |
| 객체 관리 | Track과 객체 UUID, 관측 축적, 객체 종료 및 결과 확정 | `candidate.py`, `pipelines/current/cropai/object_pipeline.py` |
| 품질·대표 관측 | 크기·선명도·노출·경계·주변 객체 등의 기존 기준을 사용해 대표와 예비 관측 선정 | `quality.py`, `pipelines/current/cropai/observations.py`, 설정 YAML |
| Crop | 과실 BBox의 각 방향 10% 확장 설정. 원본 과실 정보량이나 병반 전체 확보를 보장하지 않음 | `pipeline_T02.yaml`, `observations.py` |
| T05 | Crop의 미숙·중숙·완숙 분류 | `dispatcher_v2.py`, `cropai/object_models.py` |
| ResNet50 | 전체 과실 Crop의 정상·잿빛곰팡이병·흰가루병 분류 | `backend_adapter.py`, `dispatcher_v2.py` |
| 미리보기 | 현재 객체의 R·D를 화면에 표시. 최종 검사와 분리, 요청 결과 캐싱 | `dispatcher_v2.py`, `run_video.py`, `monitor.py` |
| 검사 큐 | 숙성도와 병해 작업 쌍 등록, 비동기 단일 Worker, UNKNOWN 시 예비 Crop 재검사 | `dispatcher_v2.py`, `durable.py` |
| 영속성·정리 | SQLite에 작업·최종 결과 저장, 확정 완료 작업의 불필요한 spool 파일 정리 | `durable.py`, `recover.py` |
| 종료·장애 | 용량 제한·작업 오류·종료 대기 제한 및 세션 상태 기록 | `durable.py`, `dispatcher_v2.py`, `session_status.py` |
| 화면·녹화 | BBox·Track·UUID·실시간 R/D·큐 상태 표시, 수신 영상을 MP4로 저장 | `monitor.py`, `run_video.py` |

실시간 미리보기의 `pending`은 결과 대기, `unknown`은 판단 확정 불가다. 미리보기는 **최종 결과가 아니다**. 병해 `normal`은 모델 출력으로, 병이 없다는 전문가 확진이 아니다.

## 모델 자산

| 모델 | 원본 가중치 | 엔진 | 역할 |
|---|---|---|---|
| T02 | `results/local_fruit_training/T02_v1_local/weights/best.pt` | `experiments/T02_engine_optimization_20261213/aux_models/T02.engine` | 과실 검출 |
| T05 | `results/T05_integrated_20261212/model/weights/best.pt` | `experiments/T02_engine_optimization_20261213/aux_models/T05.engine` | 3단계 숙성도 |
| ResNet50 | `models/disease_resnet50.pt` | `experiments/T02_engine_optimization_20261213/resnet50_fp16.engine` | 정상·잿빛곰팡이·흰가루병 |

6개 파일은 원본과 SHA256이 일치함을 복사 시 확인했다. 출처 및 공유 권한은 별도 확인이 필요하다. TensorRT 엔진은 빌드한 GPU·소프트웨어 환경에 영향을 받으므로 다른 환경에서 그대로 동작한다고 보장할 수 없다.

## 설정 및 실행 환경

`releases/farmmate_camera_trial_20261214/config.example.yaml`은 3번 차량 시험 설정의 예시이며 `CAMERA_IP`를 실제 주소로 바꿔야 한다. 카메라 시험의 목표 설정은 640×480, 송신 30 FPS, JPEG 품질 85, AI 관측 15 FPS였다. 실수신 FPS는 연결 상태에 따라 달라진다. 현재 송신은 UDP가 아니라 HTTP/MJPEG over TCP다.

주요 요구 요소는 NVIDIA GPU와 호환 CUDA/TensorRT, Python, PyTorch·torchvision, Ultralytics, OpenCV, NumPy, PyYAML, Flask(차량 송신)다. 원본 환경에서 확인된 일부 버전은 PyTorch 2.11.0+cu128, torchvision 0.26.0+cu128, Ultralytics 8.4.190, OpenCV 4.11.0.86, NumPy 1.26.4, PyYAML 6.0.1이다. **다른 PC의 설치 조합이나 TensorRT 호환성은 검증하지 않았다.**

복사본에서 실행 전 확인할 사항:

1. `run.sh`는 원본 워크스페이스의 `experiments/T02_engine_optimization_20261213/venv/bin/python`을 요구한다.
2. `preflight.py`는 원본 RC1 경로의 해시 목록을 읽는다. 제공한 `original_rc1_dependency_hashes.json`은 원본 참고 자료이며, 복사본 검증기로 자동 연결돼 있지 않다. 설정 파일의 절대경로도 예시용으로 바뀌어 해시가 다르다.
3. `run_video.py`의 모니터 실행 Python 경로는 원본 PC 절대경로다. 모델과 설정 경로도 실행 루트에 의존한다.
4. `backend_adapter.py`는 ONNX Runtime도 import한다. 패키지 설치 및 실제 사용 엔진의 호환성을 확인해야 한다.
5. `camera/usb_sender.py`는 특정 USB 장치의 `/dev/v4l/by-id/` 이름을 사용하므로 장비에 따라 수정이 필요하다.

따라서 지금은 이 복사본에 대한 단일 실행 명령을 검증된 명령으로 제시할 수 없다. 원본 장비에서의 예전 시험 명령은 다음과 같으며 **이 복사본에서 실행 가능한 명령이라는 의미는 아니다.**

```bash
# 원본 워크스페이스에서만 사용한 명령
FARMMATE_DURATION=0 ./releases/farmmate_camera_trial_20261214/run.sh releases/farmmate_camera_trial_20261214/config_mate3.yaml
```

## 저장·복구

각 시험은 `runs/run_<시각>/`에 기록된다. 주요 항목은 `received_raw.mp4`(수신 프레임 재인코딩 영상), `input_frames.jsonl`, `frames_ai.jsonl`, `observations.jsonl`, `objects.jsonl`, `selected/` 대표·예비 이미지, `durable_spool/spool.sqlite`, `session_status.json`이다. 영상은 전송 JPEG의 원본 비트스트림 보존이 아니다. 타임스탬프는 수신 시각이며 실제 촬영 시각·전송 지연과 구분해야 한다.

Spool 기본 제한은 512 MiB, 최소 여유 공간 기본값은 64 MiB, 종료 대기 기본값은 30초다. 완료 후 불필요한 작업 파일은 정리하고 대표 이미지·결과는 보존한다. 용량 초과, 미완료 작업 또는 Worker 오류는 정상 완료로 간주하지 않는다. 강제 종료나 저장 장치 장애에서는 상태 기록도 실패할 수 있고, 아직 영속화되지 않은 관측은 복구가 보장되지 않는다.

`COMPLETED`는 해당 세션의 종료·작업 처리 상태이지 검사 정확도가 100%라는 뜻이 아니다. UUID 개수는 실제 과실 수가 아니며 왕복 시 같은 과실이 여러 UUID가 될 수 있다.

## 검증된 내용과 한계

- **검증:** 원본 환경에서 USB 웹캠 수신, T02 검출·추적, 숙성도·병해 미리보기, 대표 이미지와 최종 결과 저장, 사용자의 수동 주행 및 녹화를 수행했다.
- **검증:** 한 반복 주행 기록은 세션 COMPLETED, 객체별 최종 결과 156건, 대기·검사 실패 0건이었다. 같은 표적이 여러 번 나타난 시험이므로 실제 과실 수나 발견율이 아니다.
- **확인된 한계:** 같은 주행의 병든 모습이 인쇄된 표적은 검출됐지만 일부 대표 Crop에서 병해 모델이 정상으로 출력했다. 인쇄물 결과는 실제 병해 진단 정확도가 아니다.
- **확인된 장애:** 다른 카메라 시험에서는 `stream_disconnected`로 FAILED 처리됐고 객체 결과 30건은 저장됐다. 연결 끊김의 원인은 미확정이다.
- **미검증:** 이 복사본의 독립 실행, 다른 GPU의 TensorRT 엔진 호환성, 실물 농장의 과실 발견율·병해 정확도, 장시간 운행 및 네트워크 자동 재연결.
- **연동 상태:** 차량 제어·자율주행을 수행하지 않는다. AMCL 실제 위치와 FMS는 연결하지 않았으며, 위치가 없으면 `pose_valid=false`다. 차량 좌표는 과실 좌표가 아니다.

## 저장소에 올릴 때

현재 가중치와 엔진은 이 폴더에서 Git 추적이 가능하도록 예외 처리했다. `runs/`, 가상환경과 녹화물은 제외한다. 모델 출처·공유 권한과 외부 라이브러리 라이선스를 확인한 뒤 팀에서 커밋·배포 방식을 결정한다. 복사 및 README 작성만 수행했으며 커밋·푸시는 하지 않았다.

## 다른 사람이 실행할 때: 원본 환경 및 준비 절차

### 실제 시험한 노트북 환경 (2026-12-15 확인)

| 항목 | 확인된 값 |
|---|---|
| 운영체제 | Ubuntu 24.04.5 LTS, x86-64 |
| GPU | NVIDIA GeForce RTX 4050 Laptop GPU, VRAM 6,141 MiB |
| NVIDIA 드라이버 | 595.99.02 |
| Python | 3.12.3 |
| PyTorch / torchvision | 2.11.0+cu128 / 0.26.0+cu128 |
| PyTorch 빌드의 CUDA | 12.8 (`torch.version.cuda`; 시스템 CUDA Toolkit 버전과는 다름) |
| TensorRT Python | 10.13.3.9 |
| Ultralytics | 8.4.190 |
| OpenCV / NumPy / PyYAML | 4.11.0 / 1.26.4 / 6.0.1 |
| ONNX Runtime / Flask | 1.23.2 / 3.1.3 |

이 값은 **실제로 사용한 환경의 기록이지 최소 사양이나 다른 버전과의 호환성 보증이 아니다.** TensorRT 엔진은 GPU, TensorRT와 CUDA 등의 빌드 환경에 영향을 받으며, 다른 GPU나 다른 소프트웨어 버전에서는 재생성해야 할 수 있다. GPU 및 엔진 호환 여부는 대상 PC에서 직접 확인해야 한다. 실물 시험에서 모니터는 위 환경과 별도의 GUI 지원 OpenCV Python 환경을 사용했다.

원본 노트북 호스트에서 `nvidia-smi`와 PyTorch `torch.cuda.is_available()`이 정상임을 확인했다. 반면 GPU 장치가 노출되지 않는 샌드박스·컨테이너에서는 같은 PC라도 NVIDIA 드라이버 접속과 CUDA 검사가 실패할 수 있다.

### 1. GPU와 Python 준비

NVIDIA GPU와 해당 드라이버를 준비하고, 실행할 동일한 셸·컨테이너에서 아래를 확인한다.

```bash
nvidia-smi
python3 --version
```

Python 3.12 가상환경을 구성하고 위 표에 맞는 CUDA 지원 PyTorch, torchvision, TensorRT 및 나머지 패키지를 설치한다. PyTorch·TensorRT·드라이버의 호환 조합과 설치 방식은 대상 시스템과 배포 환경에 따라 결정해야 한다. `pip install` 한 줄만으로 드라이버나 GPU 장치 접근이 설정되지는 않는다. 이 복사본은 고정된 환경 설치 파일 및 새 환경에서 재현 설치를 아직 검증하지 않았다.

가상환경을 활성화한 상태에서 확인한다.

```bash
python - <<'PY'
import sys, torch, tensorrt, ultralytics, cv2, numpy, yaml, onnxruntime
print('Python:', sys.version)
print('PyTorch:', torch.__version__, 'CUDA build:', torch.version.cuda)
print('CUDA 사용 가능:', torch.cuda.is_available())
if torch.cuda.is_available():
    print('GPU:', torch.cuda.get_device_name(0))
print('TensorRT:', tensorrt.__version__)
print('Ultralytics:', ultralytics.__version__)
print('OpenCV:', cv2.__version__)
print('NumPy:', numpy.__version__)
print('PyYAML:', yaml.__version__)
print('ONNX Runtime:', onnxruntime.__version__)
PY
```

`CUDA 사용 가능: False`라면 파이프라인을 시작하기 전에 호스트 드라이버와 실행 환경의 GPU 접근을 해결해야 한다. 이 시험 후보는 CPU 추론 대체 경로가 검증되어 있지 않다.

### 2. 모델 및 파일 무결성 확인

위 **모델 자산** 표의 여섯 파일이 폴더에 있어야 한다. 원본 해시 목록은 `releases/farmmate_camera_trial_20261214/original_rc1_dependency_hashes.json`에 있다. 아래 검사는 목록 중 **모델 여섯 파일만** 확인한다. 다른 소스나 설정의 동일성까지 검증하는 것은 아니다.

```bash
# 이 README가 있는 farmmate_camera_pipeline 디렉터리에서 실행
python - <<'PY'
from pathlib import Path
import hashlib, json
manifest = json.loads(Path('releases/farmmate_camera_trial_20261214/original_rc1_dependency_hashes.json').read_text())
paths = [
    'results/local_fruit_training/T02_v1_local/weights/best.pt',
    'results/T05_integrated_20261212/model/weights/best.pt',
    'models/disease_resnet50.pt',
    'experiments/T02_engine_optimization_20261213/aux_models/T02.engine',
    'experiments/T02_engine_optimization_20261213/aux_models/T05.engine',
    'experiments/T02_engine_optimization_20261213/resnet50_fp16.engine',
]
failed = False
for name in paths:
    p = Path(name)
    if not p.is_file():
        print('MISSING', name); failed = True; continue
    with p.open('rb') as f:
        actual = hashlib.file_digest(f, 'sha256').hexdigest()
    ok = actual == manifest.get(name)
    print('OK' if ok else 'MISMATCH', name)
    failed |= not ok
raise SystemExit(1 if failed else 0)
PY
```

해시가 같더라도 다른 GPU에서 엔진 실행이 보장되지는 않는다. 엔진 로딩이 실패하면 대상 환경에서 엔진을 생성하고 원본과 입력·출력을 비교해야 한다. 이 복사본에는 재생성 및 동등성 검증 절차가 아직 통합되어 있지 않다.

### 3. 입력과 실행 경로 준비

`releases/farmmate_camera_trial_20261214/config.example.yaml`의 `input`은 예시다. 각 환경에 맞는 MJPEG URL 또는 OpenCV에서 열 수 있는 시험 영상 경로로 바꾼 별도 설정 파일을 만든다. 카메라 송신 프로그램은 해당 로봇에서 OpenCV와 Flask가 필요하다. 웹캠 장치 경로와 해상도 지원 여부도 확인해야 한다. AI 추론은 노트북에서 수행한다.

현재 `run.sh`는 원래 PC의 가상환경을 찾고 `preflight.py`는 이 복사본에 없는 원본 해시 파일 위치를 읽는다. 또 모니터의 Python 경로가 원본 PC에 고정돼 있다. 따라서 **README의 명령만 복사해 즉시 실행할 수 있는 이식 상태가 아니다.** 팀에서 경로를 설정 가능하게 정리하고, 모델 해시 확인 및 모니터 환경을 검증한 후 실행해야 한다. 팀의 기존 `/inspect` API에 자동으로 연결되지도 않는다.

실행 후에는 한 장의 딸기 사진 또는 시험 영상으로 T02 검출, T05·ResNet50 추론, Tracker, SQLite 결과와 정상 종료를 각각 확인한다. 카메라 연결 시험과 GPU 추론 시험은 별도로 확인하며, 모델 출력과 실제 병해 정답을 혼동하지 않는다. 실물 주행은 사용자가 직접 조종하고 기존 로봇 제어 설정을 변경하지 않는다.
