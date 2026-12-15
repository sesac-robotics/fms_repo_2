# FM 연동 안내

Pinky는 USB 영상과 각 프레임의 위치 메타데이터를 UDP로 전송한다. FM은 전용 UDP 패킷을 AI로 중계하고 임무 및 운영 데이터를 관리한다. AI는 하나의 활성 검사 세션에서 영상을 처리하고 객체별 결과와 내부 SQLite 작업 큐를 보존한다. FM 운영 서비스의 자동 임무 전이·카메라 제어·결과 저장은 아직 완성 또는 종단 간 검증되지 않았다.

## 영상 및 위치

경로는 `Pinky → UDP 5100 → FM relay → UDP 5101 → AI`이다. 기존 팀 카메라 헤더와 분리된 FSV1은 `!4s16sQHHII` 네트워크 바이트 순서로 magic, stream UUID, frame_id, chunk_idx, chunk_count, 전체 길이, JSON 길이를 담는다. UDP 페이로드는 최대 1200바이트이고 JSON과 JPEG를 순서대로 결합해 분할한다. JSON의 `jpeg_sha256`으로 재조립 무결성을 확인한다. 최대 JPEG 2 MiB, JSON 4096바이트다.

메타데이터는 `version`, `robot_id`, `camera_id`, `camera_side`, `stream_id`, `frame_id`, `capture_timestamp`, `pose_timestamp`, `pose_age_ms`, `pose_valid`, `coordinate_frame`, `x`, `y`, `yaw`, `speed`, `pose_source`를 포함한다. 위치가 없거나 오래되거나 미측위이면 `pose_valid=false`, 위치 값은 null이다. `RobotPose.stamp`는 TF 측정 시각이 아닌 발행 시각이다. 차량 위치를 과실의 정확한 좌표로 간주하지 않는다.

## AI HTTP API

기본 주소 `http://127.0.0.1:8200`. `GET /health` 예:

```json
{"status":"ok","strawberry_ready":true,"strawberry":{"state":"ready","input":"idle"},"follow_backend":false}
```

세션 시작 `POST /strawberry/session/start`:

```json
{"robot_id":"mate3","task_id":"task-1","location_id":"zone-1","input":"udp://0.0.0.0:5101"}
```

응답 예: `{"session_id":"0123456789abcdef0123456789abcdef","status":"STARTING"}`. 선택 `session_id`는 16진수와 하이픈으로 최대 64자이며 동일한 ID의 기존 디렉터리가 있으면 재사용할 수 없다. 한 번에 한 세션만 가능하다. `POST /strawberry/session/stop`은 `{"session_id":"...","status":"STOPPING"}`을 반환하는 비동기 요청이다. 종료 완료 응답이 아니다.

`GET /strawberry/sessions`는 `{"sessions":[{"session":"run_<session_id>","status":"COMPLETED","session_id":"...","task_id":"task-1","robot_id":"mate3","location_id":"zone-1","error":null,"problems":[],"processed_frames":120,"received_frames":240,"receiver_stats":{}}]}` 형식이다. 세션 상태는 RUNNING에서 COMPLETED 또는 FAILED로 전이한다. 영상 연결 중단은 FAILED와 `stream_disconnected`로 기록되며 이미 확정된 결과도 조회할 수 있다. STARTING과 STOPPING은 제어 응답 상태다.

`GET /strawberry/sessions/run_<session_id>/results?limit=100&offset=0` 응답 예:

```json
{"session":"run_<session_id>","results":[{"object_uuid":"abc123","result":{"object_uuid":"abc123","session_id":"...","status":"FINALIZED","pose_valid":false,"robot_pose":null,"attributes":{"ripeness":{"state":"UNKNOWN"},"disease":{"state":"UNKNOWN"}}},"finalized":1797319000.0}]}
```

위는 구조 예시이며 실제 속성과 UNKNOWN 사유는 결과에 따라 달라진다. `limit`은 1~1000, `offset`은 0 이상이다. 결과는 `finalized, object_uuid` 순서이고 작업 완료 전에는 행이 추가될 수 있다. 최종 수집은 세션이 COMPLETED 또는 FAILED가 된 뒤 진행한다. FM은 UUID를 고유 키로 저장해 재조회와 재시도 중복을 방지하고, 자신의 저장과 수집 오프셋을 함께 영속화해야 한다. AI의 SQLite는 FM 운영 DB를 대체하지 않는다. UUID 수를 실제 고유 과실 수로 단정하지 않는다.

순서: AI 준비 확인 → FM 릴레이와 차량 송신 준비 → 검사 시작 → 카메라 활성화 → 구역 종료 시 카메라 비활성화 및 AI 종료 요청 → 최종 상태 확인 → 결과를 페이지별 수집한다. 실제 임무 연동 및 FM에서 카메라 제어를 자동 실행하는 기능은 아직 검증되지 않았다. 연결 장애와 정상 종료를 구분하고 FAILED 결과를 성공으로 바꾸지 않는다. `/strawberry/preview`와 `/strawberry/preview.jpg`는 확정 결과가 아니다.
