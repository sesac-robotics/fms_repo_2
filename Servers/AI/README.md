# FarmMate AI 서버

FastAPI 서버가 별도 추론 프로세스를 시작한다. 추론 프로세스는 T02·T05·ResNet50 TensorRT 엔진을 초기화하고 영상 입력이 없으면 대기한다. 입력이 설정되면 최신 프레임을 처리하고 추적, 관측 선택, 비동기 검사와 SQLite 영속 큐를 사용한다. 사람 추종 API는 기존 백엔드로 전달한다. 원격 FM 연계와 카메라 제어는 별도 작업이다.

## 환경

서버용 Python에는 `requirements.txt`의 FastAPI, Uvicorn, HTTPX와 기존 `/inspect` 핸들러 의존성이 필요하다. 추론용 Python에는 PyTorch, torchvision, Ultralytics, OpenCV, NumPy, PyYAML, TensorRT가 필요하다. 기존 추론 가상환경을 변경하지 않고 별도 서버 가상환경을 지정할 수 있다.

각 호스트에 준비한 서버용·추론용 Python의 절대 경로를 지정한다. 호환 환경과 설치 절차는 [배포 문서](docs/DEPLOYMENT.md)를 참고한다.

```bash
cd Servers/AI
export SERVER_PYTHON=/path/to/server-env/bin/python
export STRAWBERRY_PYTHON=/path/to/inference-env/bin/python
./start.sh
```

GPU 엔진 초기화가 성공해야 `/health`에서 `strawberry_ready=true`가 된다. 실행 중 Ctrl+C를 누르면 서버가 추론 프로세스에 종료를 요청하고 미완료 검사 처리를 기다린다. 기본 종료 대기는 45초다. 시간 초과는 오류로 처리하며 SQLite 복구가 필요하다.

서버용 환경을 새로 만들 경우 별도 가상환경에 `python -m pip install -r requirements.txt`를 사용할 수 있지만, 이 저장소에서 새 환경의 완전한 설치·재현은 아직 검증하지 않았다. PyTorch·TensorRT는 GPU와 호환되는 추론 환경에 별도로 필요하며 위 설치 명령으로 GPU 엔진 호환성이 보장되지는 않는다.

## 영상 입력과 설정

```bash
# 로컬 시험 영상 (호스트에 존재하는 파일 경로로 교체)
STRAWBERRY_INPUT=/absolute/path/sample.mp4 ./start.sh
# MJPEG 스트림
STRAWBERRY_INPUT=http://CAMERA_IP:5001/stream ./start.sh
```

`STRAWBERRY_INPUT`을 지정하지 않으면 모델 초기화 후 대기한다. 동적 세션에서는 서버 재시작 없이 입력을 지정할 수 있다. 파일 종료와 네트워크 끊김은 구분한다. 파일·MJPEG·UDP 입력을 지원한다. FM 임무 신호에 따른 자동 제어와 운영 DB 연계의 검증 범위는 [인터페이스 명세](docs/INTERFACES.md)와 [검증 보고서](docs/VALIDATION.md)에 기록한다.

| 환경 변수 | 기본값 / 의미 |
|---|---|
| `SERVER_PYTHON`, `STRAWBERRY_PYTHON` | 필수: 각각 서버와 추론 Python 경로 |
| `STRAWBERRY_INPUT` | 비어 있으면 대기; 영상 파일, MJPEG URL 또는 UDP 수신 URL |
| `STRAWBERRY_RUNS_DIR` | `Servers/AI/runs`; SQLite, 대표 관측, 결과, 프레임 로그 및 영상 |
| `STRAWBERRY_ASSETS_DIR` | `Servers/AI/assets/strawberry`; 모델 6개 위치 |
| `STRAWBERRY_CONFIG` | `Servers/AI/config/strawberry.yaml` |
| `STRAWBERRY_ROBOT_ID` | `mate3` |
| `STRAWBERRY_INPUT_FPS`, `STRAWBERRY_PROCESSING_FPS` | 30, 15 |
| `STRAWBERRY_CAMERA_ROTATION` | 0 또는 180도, 기본 0 |
| `STRAWBERRY_RECORD_VIDEO` | `1`: 수신 영상 녹화, `0`: 끔 |
| `STRAWBERRY_RECORD_MIN_FREE` | 녹화 최소 여유 공간, 기본 536870912 바이트 |
| `STRAWBERRY_SPOOL_QUOTA`, `STRAWBERRY_MIN_FREE` | 큐 한도 536870912 및 최소 여유 67108864 바이트 |
| `STRAWBERRY_FINISH_TIMEOUT`, `STRAWBERRY_SHUTDOWN_TIMEOUT` | 검사 마무리 30초, 프로세스 종료 대기 45초 |
| `AI_HOST`, `AI_PORT` | `127.0.0.1`, `8200`; 외부 접속이 필요한 경우 명시 설정 |
| `FOLLOW_AI_URL`, `AI_BACKEND_TIMEOUT_SECONDS` | 사람 추종 백엔드 주소 및 타임아웃 |

모델 자산은 `assets/strawberry/{T02.pt,T05.pt,disease_resnet50.pt,T02.engine,T05.engine,resnet50_fp16.engine}`이다. TensorRT 엔진은 생성한 GPU·TensorRT·CUDA 환경에 종속될 수 있다. 기존 엔진을 먼저 실행해 호환성을 확인하고, 실패 원인 확인 후 필요한 경우에만 해당 환경에서 재생성을 검토한다. 이번 작업은 엔진을 재생성하지 않았다.

## 결과와 상태

- `GET /health`: 추론 프로세스 준비·입력 상태, 추종 백엔드 설정 여부.
- `GET /strawberry/preview`, `/strawberry/preview.jpg`: 현재 추적 및 **최종 결과가 아닌** 미리보기.
- `GET /strawberry/sessions` 및 `/strawberry/sessions/run_active/results`: 저장된 세션 상태와 객체별 확정 결과. UUID는 농장의 고유 과실 수가 아니다. UNKNOWN은 그대로 유지된다.
- `run_<session_id>/durable_spool/spool.sqlite`(동적 세션) 또는 `run_active/durable_spool/spool.sqlite`(기존 입력 방식): 재시작 복구를 위한 내부 검사 큐와 확정 결과. 같은 실행 디렉터리를 사용하는 엔진은 하나만 허용한다. 세션 기록은 각 세션 디렉터리에 남는다.
- `POST /follow/register`, `POST /follow/track`: 기존 사람 추종 프록시.

기존 `/inspect` 핸들러는 그대로 남겨 두었지만 교체한 기존 딸기 엔진은 더 이상 초기화되지 않는다. 따라서 기존 딸기 `/inspect` 경로는 사용할 수 없다. 시설물 연동의 구현과 정책은 후속 작업이다. 확정 결과의 외부 전송·확인 응답과 FM 임무 트리거도 아직 구현되지 않았다.

검증 내역과 한계는 `docs/VALIDATION.md`에 기록한다. 요구사항과 구조는 `docs/REQUIREMENTS.md`, `docs/ARCHITECTURE.md`, `docs/INTERFACES.md`를 기준으로 한다.

## UDP 영상 전송

저장소 루트에서 ROS2 및 `farmmate_msgs`, OpenCV가 있는 차량 환경에 `python -m strawberry_transport.sender --robot-id 1 --host FM_IP --device /dev/video0`로 송신기를 실행할 수 있다. 기본 비활성 상태이며 `/<노드명>/enable` SetBool 서비스로 활성화한다. FM에서는 `python -m strawberry_transport.relay --target AI_IP`로 전용 UDP 5100을 수신해 5101로 패킷을 전달한다. AI는 `udp://0.0.0.0:5101` 같은 입력 URL로 `strawberry_transport.receiver.Receiver`를 사용한다. JPEG 프레임과 차량 위치 메타데이터를 함께 받아 선택 관측 및 SQLite 확정 결과까지 전달한다.

## 동적 검사 세션

입력을 지정하지 않고 서버를 시작한 뒤, 예를 들어 다음과 같이 세션을 실행한다.

```bash
curl -X POST http://127.0.0.1:8200/strawberry/session/start -H 'Content-Type: application/json' -d '{"robot_id":"mate3","task_id":"task-1","input":"/path/to/video.mp4"}'
curl -X POST http://127.0.0.1:8200/strawberry/session/stop
curl http://127.0.0.1:8200/strawberry/sessions
```

종료 요청은 비동기이며 세션 상태가 `COMPLETED`가 된 후 최종 결과를 조회한다. 한 번에 한 세션만 실행한다. 기존 `STRAWBERRY_INPUT` 지정 실행은 이전 방식으로 유지된다.

배포 절차는 [DEPLOYMENT.md](docs/DEPLOYMENT.md), FM 연동 계약은 [INTEGRATION_GUIDE.md](docs/INTEGRATION_GUIDE.md)를 참고한다.

## 코드와 검증 경로

| 경로 | 용도 |
|---|---|
| `app/` | AI 서버, 세션·결과 관리, 딸기 추론 워커와 파이프라인 |
| `assets/strawberry/`, `config/strawberry.yaml` | 운영 모델 6개와 추론 설정 |
| [`strawberry_transport/`](../../strawberry_transport/) | 차량 UDP 송신, FM 중계, AI 수신 및 전송 테스트 |
| `tests/`, `validation/` | 자동화 회귀 테스트와 GPU·영상 전송 검증 도구 |
| `docs/`, `runs/` | 배포·인터페이스·검증 기록과 로컬 실행 결과 |

저장소 루트에서 pytest가 설치된 서버 환경으로 회귀 테스트를 실행한다.

```bash
PYTHONPATH=Servers/AI PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 "$SERVER_PYTHON" -m pytest Servers/AI/tests strawberry_transport/tests
```

TCP/MJPEG 및 UDP 비교는 [검증 보고서](docs/VALIDATION.md#전체-영상-세-경로)의 실행 경로를 참고한다.
