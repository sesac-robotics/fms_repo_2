# FM 연동 안내

Pinky는 USB 영상과 각 프레임의 위치 메타데이터를 UDP로 전송한다. FM은 순찰 임무의 재배지 경계 통과를 감지해 AI 세션과 카메라를 제어한다. AI는 한 개의 활성 검사 세션에서 영상과 비동기 검사 큐를 처리한다. FM은 종료된 세션의 결과와 선택 관측 이미지를 중앙 DB에 저장하고, Web을 통해 관리자 GUI에 제공한다.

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

응답 예: `{"session_id":"0123456789abcdef0123456789abcdef","status":"STARTING"}`. 선택 `session_id`는 16진수와 하이픈으로 최대 64자이며 동일한 ID의 기존 디렉터리가 있으면 재사용할 수 없다. 한 번에 한 세션만 가능하다. 운영에서는 `POST /strawberry/session/stop?session_id=<id>`를 사용한다. 처리 중이면 `STOPPING`, 이미 종료됐으면 해당 세션의 종료 상태를 반환한다. 다른 활성 세션에는 영향을 주지 않는다. 수동 호환 호출은 세션 ID를 생략할 수 있다.

`GET /strawberry/sessions?task_id=<임무 ID>`는 세션 메타데이터와 `status`, `completion`, `archive_ready`, `pending`, `error`, `problems`, 수신·처리 프레임 수를 제공한다. 종료 상태는 `COMPLETED` 또는 `FAILED`다. `completion`은 `completed`, `partial`, `failed`, `timed_out`으로 구분한다. 입력을 한 장도 받지 못하면 `input_no_frames`, 입력 도중 끊기면 `stream_disconnected` 사유를 기록한다. 종료 제한에 걸려 SQLite 쓰기 스레드가 남아 있으면 `archive_ready=false`를 내보내고, 쓰기가 끝난 후 확정 스냅샷의 수집을 허용한다.

`GET /strawberry/sessions/run_<session_id>/results?limit=100&offset=0` 응답 예:

```json
{"session":"run_<session_id>","results":[{"object_uuid":"abc123","result":{"object_uuid":"abc123","session_id":"...","status":"FINALIZED","pose_valid":false,"robot_pose":null,"attributes":{"ripeness":{"state":"UNKNOWN"},"disease":{"state":"UNKNOWN"}}},"finalized":1797319000.0}]}
```

위는 구조 예시이며 실제 속성과 UNKNOWN 사유는 결과에 따라 달라진다. `limit`은 1~1000, `offset`은 0 이상이다. 결과는 `finalized, object_uuid` 순서이고 작업 완료 전에는 행이 추가될 수 있다. FM은 종료 상태와 쓰기 완료를 확인한 후 수집한다. 집계 단위는 세션에서 확정된 객체 UUID다.

## 운영 호출 순서

```text
관리자 GUI → Web → FM TaskInfo 및 순찰 주행
Pinky 카메라 → FSV1 UDP → FM 릴레이 → AI GPU → AI SQLite
AI 확정 결과·PNG → FM SQLite → Web → 관리자 순찰 보고서
```

1. Web `POST /api/tasks`를 받아 FM이 `ALL` 순찰을 생성한다. FM은 모니터링에 쓰는 기존 그래프의 `areas.farm` 진입을 감지한다. 현재 진입은 `O1 → F2E`이며 재배지 내부의 중간 노드에서는 세션 ID를 유지한다.
2. FM은 UUID·임무·차량·구역을 관제 DB에 등록한 후 AI `POST /strawberry/session/start`를 호출한다. 세션 목록과 `GET /health`에서 동일 세션의 UDP 수신 준비를 확인하면 차량의 `/mateN/strawberry_udp_sender/enable`을 호출한다.
3. AI는 각 과실을 주행 중 비동기로 검사한다. GUI는 기존 `monitor?view=video`와 `preview.mjpg`에서 전체 프레임과 검출 박스를 표시한다.
4. 구역 이탈, 순찰 종료 또는 관리자 복귀로 임무가 해제되면 FM이 해당 세션을 지정해 종료하고 카메라를 끈다. AI는 입력을 닫고 검사 큐를 마저 처리한 후 세션의 종료 상태를 기록한다.
5. FM은 `monitor?view=summary`를 읽어 총 객체 수를 확인하고 `results?limit=12&offset=...`로 가져온다. 객체별 `objects/{object_uuid}`의 관측 ID로 `crops/{object_uuid}/{observation_id}`에서 PNG를 수집한다.
6. Web의 기존 `/api/strawberry/sessions`, `monitor?view=summary`, `results`, `objects`, `crops`는 저장된 세션을 FM DB에서 조회한다. `/api/history`가 과거 임무의 보고서를 연결한다.

FM 상태는 `STARTING → RUNNING → STOPPING → TRANSFERRING → STORED` 순이다. 시작 실패는 `FAILED`, 종료 확인 시간 초과는 `STOP_TIMEOUT`, 전송 실패는 `TRANSFER_RETRY`를 사용한다. 종료 확인과 결과 전송은 독립적으로 재시도한다. AI의 종료 상태와 FM의 저장 상태를 함께 보존하므로 영상 실패로 확정 결과 0개인 세션과 정상 종료하면서 0개를 검출한 세션을 구분할 수 있다.

## SQLite 데이터 관계

| 위치 | 저장 내용 |
|---|---|
| AI `run_<session_id>/durable_spool/spool.sqlite` | 비동기 검사 작업, 재검사와 `final_results` |
| AI `run_<session_id>/selected/` | 대표·예비 관측 PNG 원본 |
| FM `StrawberrySession` | `TaskInfo`·`RobotInfo` 연결, 구역, AI 종료 상태, 집계, 전송 오프셋 및 저장 상태 |
| FM `StrawberryObject` | 세션 ID와 객체 UUID로 저장하는 기존 결과 JSON 및 조회 순서 |
| FM `StrawberryImage` | 세션 ID·객체 UUID·관측 ID로 연결되는 PNG BLOB 및 대표·예비 역할 |

FM은 객체 행·PNG·전송 오프셋을 페이지별 SQLite 트랜잭션으로 커밋한다. 마지막 페이지를 저장하면 `STORED`가 된다. 실패 후에는 마지막 커밋 다음 페이지부터 재시도한다. AI 서버가 꺼져도 저장된 결과와 PNG는 FM SQLite에서 조회할 수 있다. 관제 DB 백업에는 영상에서 선택된 과실 이미지가 포함된다.

## 랙과 면의 관측 구간

운영 지도 `scan.png`의 두 수평 랙과 `course_graph.json`의 세 수평 통로를 비교했다. 물리 랙 번호를 확인할 수 있어야 현장의 식별자를 지정할 수 있으므로 후보 이름은 북쪽·남쪽 랙을 사용한다. 왼쪽 카메라 기준 후보는 다음과 같다.

| 랙·면 | 기존 구간과 차량 방향 | 현 `ALL` 순찰 |
|---|---|---|
| 남쪽 랙 북면 | `F2E → F2M → F2W`, 서향 | 첫 번째 |
| 남쪽 랙 남면 | `F3W → F3M → F3E`, 동향 | 두 번째 |
| 북쪽 랙 북면 | `F1E → F1M → F1W`, 서향 | 세 번째 |
| 북쪽 랙 남면 | `F2W → F2M → F2E`, 동향 | 네 번째 |

`O1 ↔ F2E`는 기존 검사 세션 경계다. F2E를 재배지 안에서 다시 지나도 같은 검사 세션을 사용한다. 수직 연결 간선과 통로 양 끝의 회전 여유 구간은 랙 면에 귀속하지 않는다. 새 순찰은 재배지 출구 O1에서 기존 창고 외곽 순찰로 이어진다. 경로 순서의 원본은 [순찰 설정](../../FM/map/patrol_routes.json)이다.

후보 설정은 [FM 지도 설정](../../FM/map/strawberry_inspection.json)에 있다. 기본 `verified: false`에서 모든 위치는 미분류로 저장된다. 실차의 좌우 장착, 방향별 영상, 로봇 지도와 그래프의 위치 정합, 통로 폭 및 회전 범위를 확인한 설정 사본의 `verified`를 활성화한다. 다른 지도는 별도 설정을 사용한다.

FM은 세션 시작 당시의 구간·차량 좌표 변환을 DB에 고정한다. AI는 처리한 프레임의 촬영 위치와 방향으로 면별 프레임 수를 집계하고 제어 이벤트를 기록한다. 면 전환 시 같은 세션과 추적을 사용한다. FM은 결과를 가져올 때 기존 확정 객체의 대표 관측 프레임 메타데이터로 랙·면을 연결한다. 뒤늦은 숙성도·병해 판정이나 예비 관측 재검사가 이 위치를 바꾸지 않는다. 시각이 오래된 위치, 모호한 구간, 관측 방향 불일치, 대표 관측이 없는 결과는 위치 미분류다.

`GET /strawberry/report?task_id=<임무 ID>`는 저장된 객체 UUID를 순찰 단위에서 한 번 집계한다. `GET /strawberry/report/objects`는 순찰·랙·면·미분류·확정 병해 기준으로 상세를 페이지 조회한다. Web은 같은 경로를 `/api` 아래 관리자 전용으로 제공한다. 비율의 분모는 해당 범위의 확정 객체 수다. 숙성도와 병해는 각각 미판정·미수행·실패를 포함한다. 면에 대응하는 처리 프레임이 있고 확정 객체가 없으면 검사 결과 0개, 검증한 구간에서 처리 프레임이 없으면 미검사로 표시한다.

FM DB는 기존 테이블에 광역 설정과 처리 증거를 담는 `StrawberrySession.inspection_map`, `coverage`와 객체 위치를 담는 `StrawberryObject.rack_id`, `face_id`를 추가한다. 기존 SQLite에서는 FM 시작 때 nullable 컬럼을 추가한다. 기존 결과는 농장 전체와 위치 미분류에 포함된다. 랙·면 집계를 위한 결과 복제 테이블은 없다.
