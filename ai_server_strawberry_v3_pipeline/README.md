# FM AI Service

FM Service가 `POST /inspect`를 호출하면 FastAPI가 base64 JPEG를 디코딩하고 딸기 검출·병해·3단계 숙성도 추론 파이프라인을 같은 프로세스에서 실행합니다. 모델 가중치는 서버 시작 시 한 번 로딩합니다.

## 실행

Python 3.12 환경에서 사용 PC(CUDA 또는 CPU)에 맞는 PyTorch/torchvision을 설치한 뒤 나머지 의존성을 설치합니다.

```bash
pip install -r requirements.txt
export STRAWBERRY_WEIGHTS_DIR=/path/to/weights
python -m uvicorn app.main:app --host 0.0.0.0 --port 8200 --workers 1
```

### 환경변수

| 변수 | 기본값 | 설명 |
| --- | --- | --- |
| `STRAWBERRY_WEIGHTS_DIR` | `app/strawberry/weights` | `config_current.json` 속 상대 가중치 경로의 기준 폴더 |
| `STRAWBERRY_CONFIG` | `app/strawberry/config_current.json` | 사용할 설정 JSON 파일 경로 |
| `FOLLOW_AI_URL` | 없음 | 추종 모델 서버 주소(미설정 시 `/follow/*`는 503 반환) |
| `AI_BACKEND_TIMEOUT_SECONDS` | `10` | 추종 모델 서버 프록시 타임아웃(초) |

### 가중치 배치 구조

`STRAWBERRY_WEIGHTS_DIR` 아래에 `config_current.json`과 동일한 상대 경로로 4개 `.pt` 파일을 배치합니다.

```text
$STRAWBERRY_WEIGHTS_DIR/
├── yolo_fruit/runs/fruit_v6/weights/best.pt
├── yolo/runs/disease_v5_afz/weights/best.pt
├── finetune/strawberry_imagenet_3cls_v5.pt
└── codex/rename/ripeness/runs/final_effv2s_3c_s0/best.pt
```

## API

| 경로 | 역할 |
| --- | --- |
| `POST /inspect` | `robot_id`, `task_id`, `camera`(`front` 또는 `side`), base64 JPEG `image`를 받아 `detections`와 `counts` 반환 |
| `GET /health` | 서버 준비 상태 확인 (`strawberry_ready`, `follow_backend`). 추론 락을 기다리지 않음 |
| `POST /follow/register`, `POST /follow/track` | 추종 모델 서버로 요청 전달 (`FOLLOW_AI_URL` 미설정 시 503) |

### `POST /inspect` 응답 예시

```json
{
  "detections": [
    {"target": "crop", "kind": "disease", "disease": "잿빛곰팡이병", "on_fruit": true}
  ],
  "counts": {
    "fruits": 12,
    "unripe": 4,
    "half_ripe": 2,
    "ripe": 6,
    "undetermined": 0,
    "yolo_ripe": 7,
    "yolo_unripe": 5
  }
}
```

- `camera`는 장착 방향(`front` 또는 `side`)에 맞춰 보내고, `task_id`는 순찰 1회 동안 유지합니다.
- `detections`는 새로 확정된 병해 경보 목록이며, 새 경보가 없으면 빈 배열입니다. `on_fruit`이 `true`면 딸기, `false`면 잎·기타입니다.
- `disease` 반환 가능 값은 `'잿빛곰팡이병'`, `'흰가루병'`, `'병해'`(종류 미확정) 3종입니다.
- 같은 사진(또는 직전 1프레임) 안에 인접한 같은 병의 딸기 밖 반점은 1건으로 묶습니다 (`config_current.json`에 `"cluster_group_off_fruit": false`를 넣으면 비활성화).
- `counts`는 같은 `(robot_id, camera, task_id)` 세션 누적 딸기 수이며 `fruits = yolo_ripe + yolo_unripe = ripe + half_ripe + unripe + undetermined`를 만족합니다.
- `config_current.json`에서 `ripeness_classifier`를 생략하면 딸기 YOLO 2단계 기준만 사용하며 `half_ripe`와 `undetermined`는 `null`을 반환합니다.
- 오류 코드: `422`(요청 스키마 오류 — 필수 필드 누락·잘못된 `camera`/`robot_id` 등), `400`(잘못된 base64/JPEG 이미지 또는 미지원 카메라), `429`(이전 프레임 추론 중 바쁨), `503`(모델 미준비 또는 추종 백엔드 미설정).

## 테스트

```bash
python -m unittest discover -s tests -v
```
