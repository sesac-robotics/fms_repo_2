# FarmMate 카메라 시험 파이프라인 소스

기존 `farmmate_camera_trial_20261214`의 소스 보관본이다. 기존 AI 서버와 통합하지 않은 독립 사본이며, 경로 정리 및 다른 환경에서의 실행 검증은 수행하지 않았다.

- `releases/farmmate_camera_trial_20261214/`: 관측, 추적, 미리보기, SQLite 검사 큐 및 복구 코드
- `pipelines/current/cropai/`: 파이프라인 공통 코드와 Tracker 설정
- `camera/usb_sender.py`: USB 카메라 HTTP/MJPEG 시험 송신기
- `experiments/detection_reassessment_20261213/pipeline_T02.yaml`: 탐지·검사 정책 설정의 사본

모델 가중치 3개와 TensorRT 엔진 3개를 원본 상대 경로에 복사했으며 원본 SHA256과 일치한다. 가상환경, 영상과 검사 결과는 포함하지 않는다. 가중치와 엔진은 이 폴더에 한해 Git 추적이 가능하도록 설정했다. 원본 코드는 이 파일들의 기존 워크스페이스 경로와 특정 Python 환경을 참조하며, 특히 `run.sh`, `run_video.py`, `dispatcher_v2.py`, `backend_adapter.py`, `preflight.py`의 경로 및 SHA256 검사에는 후속 정리가 필요하다. `config.example.yaml`의 카메라 주소는 자리표시자다. 기존 SHA256 목록은 참조 자료로서 제공하며 이 사본의 실행 검증을 의미하지 않는다.

사용 전 코드와 가중치의 공유 권한 및 외부 라이브러리 라이선스를 확인해야 한다. 실제 로봇과 GPU에서의 동작은 이 사본으로 검증하지 않았다.
