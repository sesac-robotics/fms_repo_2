# AI 서버 배포

서버와 GPU 추론 프로세스는 별도 Python 환경을 사용한다. 서버 환경은 `Servers/AI/requirements.txt`의 FastAPI, Uvicorn, HTTPX, NumPy 및 OpenCV가 필요하다. 추론 환경은 PyTorch, torchvision, Ultralytics, OpenCV, PyYAML, TensorRT 및 호환 CUDA 런타임이 필요하다. 서버 환경 설치 예: `python -m venv .venv` 후 `.venv/bin/pip install -r requirements.txt`. 추론 환경은 대상 GPU와 호환되는 기존 환경을 사용한다. 이 명령은 추론 환경의 재현 설치 절차가 아니다.

검증 환경은 RTX 4050 Laptop GPU, 드라이버 595.99.02, PyTorch 2.11.0+cu128, Ultralytics 8.4.190 및 OpenCV 4.11.0이다. TensorRT 엔진은 GPU와 TensorRT/CUDA 버전에 종속될 수 있으므로 대상 환경에서 기존 엔진을 먼저 확인한다. 호환되지 않으면 원인 확인 후 해당 환경에서 재생성해야 한다.

`assets/strawberry/`의 `T02.engine`은 과실 검출, `T05.engine`은 숙성도, `resnet50_fp16.engine`은 병해 분류에 사용된다. `T02.pt`, `T05.pt`, `disease_resnet50.pt`는 모델 초기화 및 자산이다. 총 6개를 보존한다.

```bash
cd Servers/AI
export SERVER_PYTHON=/path/to/server-env/bin/python
export STRAWBERRY_PYTHON=/path/to/inference-env/bin/python
./start.sh
# 별도 터미널
curl http://127.0.0.1:8200/health
```

서버가 모델을 준비하면 `strawberry_ready: true`와 `strawberry.input: idle`이 표시된다. Ctrl+C로 정상 종료한다. 동적 세션은 하나만 활성화할 수 있다. `STRAWBERRY_INPUT`을 지정해 시작하면 기존 단일 입력 워커가 선택되며 동적 세션이 필요하면 미설정으로 시작한다.

주요 변수: `AI_HOST` 기본 127.0.0.1, `AI_PORT` 8200, `STRAWBERRY_RUNS_DIR` 기본 `Servers/AI/runs`, `STRAWBERRY_ASSETS_DIR` 기본 `assets/strawberry`, `STRAWBERRY_CONFIG` 기본 `config/strawberry.yaml`, `STRAWBERRY_PROCESSING_FPS` 기본 15, `STRAWBERRY_INPUT_FPS` 기본 30, `STRAWBERRY_FINISH_TIMEOUT` 기본 30초, `STRAWBERRY_SHUTDOWN_TIMEOUT` 기본 45초, `STRAWBERRY_INPUT_TIMEOUT` 기본 5초. FPS는 시험값이며 환경에 맞춘 요구사항으로 확정된 값이 아니다.

저장소 루트에서 ROS2 및 farmmate_msgs가 설치된 차량의 환경을 source한 뒤 송신기를 실행한다.

```bash
export ROS_DOMAIN_ID=<robot-domain>
python3 -m strawberry_transport.sender --robot-id 3 --host <FM_IP> --port 5100 --device /dev/video0
ros2 service call /strawberry_udp_sender/enable std_srvs/srv/SetBool '{data: true}'
ros2 service call /strawberry_udp_sender/enable std_srvs/srv/SetBool '{data: false}'
python3 -m strawberry_transport.relay --target <AI_IP> --port 5100 --target-port 5101
```

릴레이 기본 수신 버퍼 요청은 4 MiB이며 시작 로그의 effective 값을 확인한다. 위 릴레이 명령은 독립 실행 예다. FM 운영 서비스의 연동 완성이나 자동 카메라 제어를 의미하지 않는다.

결과는 `STRAWBERRY_RUNS_DIR/run_<session_id>/` 아래 SQLite 큐, JSONL 및 선택 crop으로 보존된다. 기존 입력 방식은 `run_active`를 사용한다. 실행 로그는 표준 출력이며 셸 또는 서비스 관리자가 수집한다. 출력 디렉터리를 저장소 밖에 두는 것을 권장한다. 모델 초기화 실패 시 서버 로그, GPU 접근 및 엔진 호환성을 확인한다. 세션 실패 시 세션 상태의 `error`/`problems`, 작업 큐 및 저장 공간을 확인한다. 미완료 큐나 선택 이미지를 임의 삭제하면 복구가 불가능할 수 있다.

## 사진 카드 추종 연동

FM은 공용 AI 서버의 `/follow/register`와 `/follow/track`을 호출한다. 공용 AI 서버는 `FOLLOW_AI_URL`에 지정된 추종 모델 서버로 요청을 전달한다. 추종 모델 서버를 별도 PC에서 실행할 때는 공용 AI 서버 PC에서 접속할 수 있는 주소를 사용한다. 같은 PC에서 실행할 때는 `http://127.0.0.1:9000`을 사용할 수 있다.

현재 분리 배치에서는 추종 모델 서버 주소로 `http://ljbc.local:9000`을 사용한다. 다른 환경에서는 주소를 해당 추종 모델 서버로 교체한다. AI 서버 PC에서 먼저 추종 서버의 헬스를 확인한 뒤, 서버 및 추론 Python을 지정한 상태에서 AI 서버를 실행한다.

```bash
curl -fsS --max-time 5 http://ljbc.local:9000/health
cd Servers/AI
FOLLOW_AI_URL=http://ljbc.local:9000 ./start.sh
```

`farmmate-ai.service` 사용자 서비스로 운영 중이면 `systemctl --user edit farmmate-ai.service`로 아래 설정을 추가하고, 진행 중인 딸기 세션이 끝난 뒤 `systemctl --user restart farmmate-ai.service`로 적용한다.

```ini
[Service]
Environment=FOLLOW_AI_URL=http://ljbc.local:9000
```

공용 AI 서버의 `/health`에서 `follow_backend: true`로 설정 적용을 확인한다. 추종 서버 연결은 위 추종 서버 헬스 확인과 공용 AI 서버를 통한 추종 API 요청으로 확인한다. 사용자 서비스 설정은 운영 PC마다 적용한다.

## 실물 없이 딸기 검사 모니터링 확인

저장소 루트에서 회귀 테스트를 실행한다. 신규 시험은 임시 SQLite WAL과 크롭으로 읽기 전용 상태·집계, 재검사 중복 방지, FM·Web의 관리자 조회 및 이미지 전달을 확인한다.

```bash
PYTHONPATH=Servers/AI PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
  "$SERVER_PYTHON" -m pytest -q Servers/AI/tests strawberry_transport/tests
```

녹화 영상 시험에는 테스트용 실행 디렉터리와 비어 있는 HTTP 포트를 사용한다. 아래 첫 명령은 AI를 전경에서 실행한다. 다른 터미널에서 테스트 순찰의 임무 번호를 `task_id`로 넣어 세션을 시작한다. 조회용 GUI에는 FM의 `STRAWBERRY_AI_URL`을 이 테스트 AI 주소로 지정하고, 관리자 모니터링 탭에서 같은 순찰을 확인한다. 영상 파일 경로는 AI 서버에서 읽을 수 있는 절대 경로를 사용한다.

```bash
STRAWBERRY_RUNS_DIR="$(mktemp -d)" STRAWBERRY_INPUT= AI_PORT=18200 ./Servers/AI/start.sh
```

```bash
curl -fsS http://127.0.0.1:18200/strawberry/session/start \
  -H 'Content-Type: application/json' \
  -d '{"robot_id":"mate3","task_id":"42","session_id":"42ab","location_id":"1-1","input":"/absolute/path/recorded.mp4"}'
curl -fsS http://127.0.0.1:18200/strawberry/sessions/run_42ab/monitor
curl -fsS --max-time 3 http://127.0.0.1:18200/strawberry/sessions/run_42ab/preview.mjpg -o /tmp/strawberry-preview.mjpg
curl -fsS 'http://127.0.0.1:18200/strawberry/sessions/run_42ab/results?limit=20&offset=0'
```

재생 중 MJPEG 요청은 지정한 시간까지 계속 데이터를 받으므로 `curl`이 시간 초과로 끝날 수 있다. 미리보기 추론은 워커에 남아 있다. 대기 중인 영속 작업이 없을 때 미리보기 큐의 숙성도·병해 추론이 실행되고, 검사 확정 단계에서는 영속 큐의 선정 크롭을 따로 검사한다. 추후 미리보기 추론을 제거하려면 미리보기 큐 등록과 소비, 임시 결과 이용처 및 기존 처리율 검증 범위를 함께 검토해야 한다.
