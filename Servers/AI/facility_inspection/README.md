# 독립 시설물 검사

Building 모델을 사용하는 독립 엔진이다. AI 서버 API와 FM에는 연결되어 있지 않다. 원본의 클래스별 BoT-SORT, 입력 시각 기준 만료, 확정 및 대표 사진 갱신, 원자적 JSON 저장 방식을 유지한다.

## 환경과 모델

Linux, Python 3.12, CUDA 호환 PyTorch/torchvision 및 `requirements.txt`의 패키지가 필요하다. 추론 환경은 기존 환경을 사용하며 서버의 `requirements.txt`와 분리한다. BoT-SORT 내부 API에 의존하므로 Ultralytics 8.4.190을 사용한다. `--show`에는 PyQt5와 디스플레이가 추가로 필요하다. 결과 디렉터리는 쓰기 가능해야 한다. 모델은 `weights/building/model.pt`이며 SHA-256은 `cdca7ae0fff9b689e96085ee940375e7c105a4401cfe9a19ebe34031a1181c7d`이다. 모델 로딩 시 해시를 검사한다. 저장소의 기존 딸기 모델처럼 Git 일반 객체로 관리한다.

## 독립 실행

아래 명령은 이 디렉터리에서 실행한다. 입력 영상과 출력 위치는 환경에 맞게 지정한다. CLI 기본값은 원본과 동일하게 CPU/4 FPS이므로 운영 프로파일 옵션을 명시한다.

```bash
python -m facility_defect.inspect --source /path/to/video.mp4 --output /path/to/results \
  --device 0 --fps 15 --imgsz 640 --confidence 0.25 \
  --track-hold-seconds 1 --min-observations 2 --warmup-frames 3
```

고속 프로파일은 위 명령에서 `--fps 30`으로 변경한다. 웹캠은 `--source` 대신 `--camera 0`을 사용한다. 파일은 원본 순서로 샘플링하고 웹캠은 최신 프레임을 사용한다. 결과는 세션 디렉터리의 `results.json`과 `evidence/`에 저장되며, 신규 확정 결과는 표준 출력에도 표시된다. Ctrl+C/SIGTERM은 중단 상태로 종료한다.

## 외부 프레임 입력

이 디렉터리를 Python import 경로에 추가한다. 아래 `frames`는 호출자가 제공하는 `(BGR uint8 프레임, 원본 프레임 번호, 입력 경과 초)` 반복자이며 `first_frame`을 포함한다.

```python
from facility_defect.inspection import InspectionSession, InspectionSettings

settings = InspectionSettings(device="0", fps=15, imgsz=640, confidence=0.25,
    track_hold_seconds=1.0, min_observations=2, warmup_frames=3)
session = InspectionSession("/path/to/results", settings, source="external_camera",
    timestamp_basis="capture_elapsed_seconds", warmup_frame=first_frame)
try:
    for frame, index, timestamp in frames:
        detections, newly_confirmed = session.process_frame(frame, index, timestamp)
        snapshot = session.snapshot()  # 대표 사진 갱신도 확인 가능
except KeyboardInterrupt:
    session.finish("interrupted")
except Exception as error:
    session.finish("failed", error)
    raise
else:
    final = session.finish("completed")
```

프레임 번호는 엄격히 증가해야 하고 시간은 동일 입력 시계의 단조 비감소 경과 초여야 한다. 외부 입력의 프레임 선택 및 호출 주기는 호출자가 관리한다. 예열은 검출만 수행하며 첫 프레임을 정식 처리하려면 반복자에도 포함해야 한다. 확정 결과의 사진 경로는 `session.path` 기준이다. 사진이 갱신되어도 신규 확정 이벤트는 다시 발생하지 않으므로 `snapshot()`으로 확인한다. 한 세션의 호출과 종료는 순차적으로 수행한다. 강제 종료 시 마지막 JSON 상태가 `running`으로 남을 수 있다.

## 검증

```bash
python -m unittest discover -s tests -v
```

이식 시 원본 샘플 `crack_wall_2s.mp4` (SHA-256 `904e2b64df6f4fcbdd522f28d2ba291b10b7a225b5c1da11b120c26c0480c539`)을 CPU에서 표준 설정으로 실행했다. CLI와 외부 입력 각각 원본과 이식본 모두 30프레임, 30검출, 균열 1건을 저장했다. 외부 입력 프레임별 검출·추적 결과가 일치하고 대표 원본/표시 JPEG 바이트도 일치했다. 테스트는 확정, 사진 갱신, 추적 만료, 실패 및 중단 처리를 포함한다. UUID, 시간 및 성능 수치는 실행마다 달라진다. 이 환경에서는 NVIDIA 드라이버에 접근할 수 없어 CUDA 추론과 실제 GPU 성능은 재검증하지 못했다.

FM/AI 서버 연동 시 세션 수명, 입력 프레임 및 시각, 호출 주기, 결과·사진 전달과 실패 복구 정책을 정해야 한다. 실제 카메라, 주행 중 추적 안정성, GPU 처리량 및 30 FPS 프로파일은 대상 장비에서 검증해야 한다.
