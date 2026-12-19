# 사진 카드 추종 — AI 서버

카메라 영상에서 등록된 카드의 검출 여부·거리·방향을 반환한다. 로봇의 `config.py`, `vision.py`, `ncnn_adapter.py`를 함께 사용한다.

## 처리 흐름

```text
FM → 공용 AI 서버(8200) → 추종 모델 서버(9000)
                               ↓ 관측 응답
FM → FollowCommand → 로봇 추종 제어
```

## 준비·설치

저장소 전체와 NCNN 모델 디렉터리가 필요하다. 추종 서버는 로봇 모듈을 상대 경로로 읽으므로 서버 파일만 따로 복사하지 않는다. Python 환경에는 NumPy·OpenCV도 필요하다.

```bash
# 저장소 루트에서 실행
cd Hardware/Mate/person_following_v3/photo
python3 -m venv --system-site-packages venv
./venv/bin/pip install ncnn fastapi uvicorn
```

## 실행·종료

```bash
# 같은 photo 폴더에서 실행. 모델 경로는 실제 위치로 지정한다.
./venv/bin/python ../../../../Servers/AI/follow/follow_ai_server.py \
  --host 0.0.0.0 --port 9000 --model-dir ~/dev_ws/yolo26n_ncnn_model
```

공용 AI 서버의 `FOLLOW_AI_URL`을 이 서버의 주소로 설정한다. 예: `http://<추종 서버 IP>:9000`. 방화벽은 실제 공용 AI 호스트에서 오는 연결을 허용한다. 종료는 실행 터미널의 Ctrl+C를 사용한다.

## 인터페이스

`/follow/register`는 카드 등록, `/follow/track`은 등록 대상 관측에 사용한다. 영상은 base64 JPEG로 받으며 검출 결과에 `found`, `theta_deg`, `distance_m`, `detections`를 사용한다. 등록에는 `task_id`, 추적에는 `person_id`로 대상을 구분한다. 상세 요청 필드는 `follow_ai_server.py`를 기준으로 한다.

## 파일과 검증 범위

`follow_ai_server.py`가 HTTP 서비스와 로봇별 추적 상태를 관리한다. 로봇 실행·설정은 [사진 모드 안내](../../../Hardware/Mate/person_following_v3/photo/README.md)를 참고한다. HTTP 왕복 측정은 ROS FollowCommand 수신까지의 전체 지연과 구분한다. 측정 결과는 [주행: 추종](https://porygon.atlassian.net/wiki/spaces/PORYGON/pages/22347889)에 기록한다.
