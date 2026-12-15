# 인터페이스

기존 서버: `GET /health`, `POST /follow/register`, `POST /follow/track`, `POST /inspect`. 사람 추종 요청은 별도 백엔드로 프록시한다. `/inspect`는 기존 딸기 및 시설물 경로에 사용되므로 호환성 조사 전 제거하지 않는다.

현재: 서버는 설정된 입력이 있을 때 연속 영상을 자동 처리하고 없으면 대기한다. 객체 UUID와 세션 식별자를 포함한 확정 결과·상태 조회와 유실 방지 전달이 필요하다. FM 작업 신호·카메라 제어 및 FM 운영 DB는 후속 범위다. UDP 채택 여부와 패킷 계약은 미결정이며 이번 작업에서 구현 완료로 보지 않는다.

## 검사 결과 읽기 인터페이스

`STRAWBERRY_RUNS_DIR`(기본 `runs`)의 `run_*` 세션을 `GET /strawberry/sessions`로 열람한다. `GET /strawberry/sessions/{session}/results?limit=100&offset=0`은 해당 세션의 `durable_spool/spool.sqlite`의 확정 결과를 읽기 전용으로 조회한다. 객체 UUID와 원본 결과 상태를 그대로 반환한다. 세션이 없으면 404, 유효하지 않은 입력은 400이다. 이는 외부 전달과 확인 응답, 재전송 큐의 구현을 의미하지 않는다. 서버 시작 시 이식된 엔진이 연결된다.

## 추론 프로세스 이식

`STRAWBERRY_INPUT`이 비어 있으면 모델 초기화 후 대기하며 파일 또는 MJPEG URL을 지정하면 자동 처리한다. `/health`는 프로세스 상태를 반영한다. `/strawberry/preview`와 `/strawberry/preview.jpg`는 미리보기이며 최종 결과가 아니다. 기존 `/inspect` 핸들러는 보존되어 있으나 이전 딸기 모델은 더 이상 로드하지 않는다. 시설물 API의 변경 정책은 결정하지 않았다. UDP·FM 트리거·외부 최종 결과 전달은 후속이다.

## 기준선과 후속 작업

GPU 고정 입력의 검출·추적·crop·확정 분류 및 SQLite 조회가 확인됐다. 카메라부터 FM을 거치는 실시간 전송, 임무 기반 카메라 제어와 외부 결과 전달 및 재전송은 후속 단계다. `/inspect`의 시설물 기능은 연결되지 않았고 별도 후속 작업으로 남는다.
