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
python3 -m strawberry_transport.sender --robot-id 3 --host <FM_HOST> --port 5100 --device /dev/video0 --camera-side left --ros-args -r __ns:=/mate3
ros2 service list | rg '/mate3/strawberry_udp_sender/enable'
```

차량 번호, ROS 네임스페이스와 장치 경로는 차량에 맞춘다. 운영 중에는 FM이 카메라를 활성화하므로 송신기를 기본 비활성 상태로 켠다. FM의 `STRAWBERRY_AI_URL`을 설정하면 릴레이도 함께 시작한다. 릴레이 기본 수신 버퍼 요청은 4 MiB이며 시작 로그의 effective 값을 확인한다. [FM 실행 설정](../../FM/README.md)

운영 차량에서는 `--camera-side left`로 장착 방향을 명시한다. 인자를 생략한 기존 송신 명령은 `right` 메타데이터를 보낸다. 랙·면 분류는 FM의 검증된 구간 설정, 카메라 방향, 촬영 당시의 유효 위치·자세를 모두 사용한다.

### 운영 저장과 AI 원본 확인

동적 세션의 기본 실행은 `frames_ai.jsonl`, 상세 `transport_metrics.json`, 인라인 검사 모드에서 쓰는 빈 `inspections.jsonl`·`batches.jsonl`을 생성하지 않는다. `STRAWBERRY_DIAGNOSTICS=1`을 설정하면 프레임 저널과 상세 전송 로그를 기록한다. 재조립 프레임 ID까지 필요하면 진단과 함께 `STRAWBERRY_TRACE_FRAMES=1`을 설정한다. 실시간 BBox 미리보기, 세션 상태, 복구 저널, SQLite 큐와 선택 관측 이미지는 기본 저장한다.

자동 정리를 사용하려면 AI와 FM 프로세스에 같은 `STRAWBERRY_ARCHIVE_TOKEN`을 설정한다. 두 서버를 재시작한 뒤 FM이 새로 시작한 세션부터 적용한다. 기존 세션과 수동 검사 자료는 그대로 보존한다. 토큰이 없거나 다르면 자료가 남는다.

FM은 성공적으로 끝난 세션의 전체 객체·PNG를 SQLite에 저장하고 동기화한 뒤 확인 요청을 보낸다. AI는 자신의 SQLite와 관측 저널에서 목록과 해시를 생성해 FM의 목록과 비교하고, 일치하면 세션의 큐·이미지·저널·미리보기를 정리한다. 재시작이나 중복 요청에 대비해 `archive_receipt.json`은 유지한다. 전송 실패, 검사 실패, 부분 완료, 미확인 세션은 정리하지 않는다. FM의 DB와 이미지는 유지한다.

두 서버가 분리돼 있으면 기존 수동 검증 도구는 SQLite 온라인 백업으로 만든 FM DB 스냅샷을 사용한다. 실행 중인 FM DB 본체 파일만 복사하면 WAL에 남은 커밋이 빠질 수 있다.

```bash
python3 Servers/FM/verify_strawberry_archive.py \
  --ai-runs <AI_RUNS_DIR> --fm-db <FM_DB_OR_BACKUP> --session-id <SESSION_ID>
```

검증기는 AI와 FM의 임무·차량·구역, 완료 상태, 집계 수·저장 오프셋, 객체 JSON, 관측 저널에 기록된 이미지 목록과 PNG를 대조한다. 성공하면 세션·객체·이미지 수와 해시를 출력한다. 정리 완료된 세션은 FM DB와 AI의 확인 기록에서 상태를 확인한다.

FM 이미지 정책은 정상·병해 결과 모두 원래 조회 기능을 유지한다. 향후에는 병해가 확정된 객체의 실제 판정 관측과 대표 이미지를 장기 보존하고, 정상 객체는 대표 이미지를 우선 보존하는 정책을 검토한다. 예비·추가 관측의 만료는 감사 기간과 재검사 근거 보존 조건이 정해진 뒤 적용한다. 미판정과 검사 실패는 별도 검토 기간을 둔다. 현재 BLOB이나 AI 원본을 이 정책으로 삭제하지 않는다.

검사 중 결과는 `STRAWBERRY_RUNS_DIR/run_<session_id>/` 아래 SQLite 큐, JSONL 및 선택 crop으로 보존된다. 기존 입력 방식은 `run_active`를 사용한다. 실행 로그는 표준 출력이며 셸 또는 서비스 관리자가 수집한다. 출력 디렉터리를 저장소 밖에 두는 것을 권장한다. 모델 초기화 실패 시 서버 로그, GPU 접근 및 엔진 호환성을 확인한다. 세션 실패 시 세션 상태의 `error`/`problems`, 작업 큐 및 저장 공간을 확인한다.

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

재생 중 MJPEG 요청은 지정한 시간까지 계속 데이터를 받으므로 `curl`이 시간 초과로 끝날 수 있다. 미리보기는 기존 T02 추적 프레임을 BBox만 그려 송출한다. 관리자 순찰 카메라 영역에서 이를 볼 수 있으며, 확정 집계와 크롭은 종료된 순찰 보고서에서 확인한다.
