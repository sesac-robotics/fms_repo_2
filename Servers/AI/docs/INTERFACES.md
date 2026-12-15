# 인터페이스

기존 서버: `GET /health`, `POST /follow/register`, `POST /follow/track`, `POST /inspect`. 사람 추종 요청은 별도 백엔드로 프록시한다. `/inspect`는 기존 딸기 및 시설물 경로에 사용되므로 호환성 조사 전 제거하지 않는다.

현재: 서버는 설정된 입력이 있을 때 연속 영상을 자동 처리하고 없으면 대기한다. 객체 UUID와 세션 식별자를 포함한 확정 결과·상태 조회와 유실 방지 전달이 필요하다. FM 작업 신호·카메라 제어 및 FM 운영 DB는 후속 범위다. 딸기 전용 UDP 입력은 아래 FSV1 패킷 계약을 사용한다.

## 검사 결과 읽기 인터페이스

`STRAWBERRY_RUNS_DIR`(기본 `runs`)의 `run_*` 세션을 `GET /strawberry/sessions`로 열람한다. `GET /strawberry/sessions/{session}/results?limit=100&offset=0`은 해당 세션의 `durable_spool/spool.sqlite`의 확정 결과를 읽기 전용으로 조회한다. 객체 UUID와 원본 결과 상태를 그대로 반환한다. 세션이 없으면 404, 유효하지 않은 입력은 400이다. 이는 외부 전달과 확인 응답, 재전송 큐의 구현을 의미하지 않는다. 서버 시작 시 이식된 엔진이 연결된다.

## 추론 프로세스 이식

`STRAWBERRY_INPUT`이 비어 있으면 모델 초기화 후 대기하며 파일, MJPEG URL 또는 UDP 수신 URL을 지정하면 자동 처리한다. `/health`는 프로세스 상태를 반영한다. `/strawberry/preview`와 `/strawberry/preview.jpg`는 미리보기이며 최종 결과가 아니다. 기존 `/inspect` 핸들러는 보존되어 있으나 이전 딸기 모델은 더 이상 로드하지 않는다. 시설물 API의 변경 정책은 결정하지 않았다. FM 트리거와 외부 최종 결과 전달은 후속이다.

## 기준선과 후속 작업

GPU 고정 입력의 검출·추적·crop·확정 분류 및 SQLite 조회가 확인됐다. 카메라부터 FM을 거치는 실시간 전송, 임무 기반 카메라 제어와 외부 결과 전달 및 재전송은 후속 단계다. `/inspect`의 시설물 기능은 연결되지 않았고 별도 후속 작업으로 남는다.

## 딸기 전용 UDP 전송 (2026-12-15)

기존 FM `!BBIHH` 카메라 프로토콜과 별도의 포트를 사용한다. [저장소 루트의 `strawberry_transport/`](../../../strawberry_transport/)에 정의된 FSV1 헤더는 네트워크 바이트 순서 `!4s16sQHHII`: magic `FSV1`, 송신 시작마다 생성한 stream UUID, uint64 frame ID, uint16 조각 번호 및 개수, uint32 전체 바이트 수 및 메타데이터 길이다. 나머지는 UTF-8 JSON 메타데이터와 JPEG를 연결한 데이터의 조각이며 UDP 페이로드 최대 1200바이트다. 메타데이터에 JPEG SHA-256이 들어가며 재조립 후 확인한다. 최대 JPEG 2 MiB, JSON 4096바이트, 동시 미완성 프레임 64개, 기본 만료 0.3초다. 중복, 역순, 과거 프레임 및 잘못된 조각을 처리한다. 위치와 JPEG는 동일한 프레임 단위로 재조립된다. 전용 릴레이는 패킷을 그대로 전달한다.

송신기에는 `/mate{N}/robot_pose` 구독 및 `~/enable` SetBool 제어가 있다. 위치 시각은 `RobotPose.stamp`이며 `bundle_node.py`에서 TF 시각이 아닌 메시지 발행 시각으로 설정된다. 따라서 pose_age_ms는 실제 TF 측정 나이가 아니며 센서 지연을 포함하지 못한다. 발행 시각이 미래이거나 허용 나이를 넘거나 localized가 false면 pose_valid=false이다.

송신·중계·재조립과 AI 워커, 세션 제어, 관측 crop 및 SQLite 결과 연결이 구현되어 있다. 실제 FM 운영 서비스의 임무 전이와 카메라 제어, 결과 수집의 종단 간 통합은 검증되지 않았다.

## 동적 검사 세션

입력 미설정 상태로 서버를 시작하면 GPU 모델을 한 번 준비한 뒤 대기한다. `POST /strawberry/session/start`의 JSON은 `robot_id`, `input` 필수, `session_id`(선택, 16진수와 하이픈), `task_id`, `location_id`를 받는다. 응답의 session_id로 `GET /strawberry/sessions/run_{session_id}/results`를 조회한다. 단일 활성 세션만 허용한다. `POST /strawberry/session/stop`은 비동기 종료를 요청하며 COMPLETED가 기록될 때까지 세션 상태를 조회해야 한다. 정상 종료 시 추적 객체 확정 및 SQLite 검사 큐를 마무리한다. 기본 파일·MJPEG·UDP 입력을 지원하며 검증 범위는 VALIDATION.md를 따른다. `STRAWBERRY_INPUT`을 미리 설정한 기존 실행은 이전 워커를 사용하며 동적 세션 모드는 `STRAWBERRY_DYNAMIC_SESSIONS=1`로 명시할 수 있다.

mate3 bringup 설정은 `ROS_DOMAIN_ID=13`; 송신기를 같은 ROS 도메인으로 실행해야 `/mate3/robot_pose`를 수신한다. 예: `python3 -m strawberry_transport.sender --robot-id 3 --host FM_IP --device /dev/v4l/by-id/usb-Generic_USB2.0_PC_CAMERA-video-index0 --fps 30 --packet-interval-us 100 --active`. 조각 간격은 선택 설정이며 다른 네트워크에서 재측정해야 한다. 정확한 송수신 ID 감사가 필요할 때 송신기 `--frame-log PATH`와 AI `STRAWBERRY_TRACE_FRAMES=1`을 시험에 사용한다.

FM UDP 릴레이는 `--receive-buffer`로 소켓 수신 버퍼를 바이트 단위로 요청하며 기본 4 MiB이다. 시작 로그의 `receive_buffer_effective`로 OS가 허용한 실제 값을 확인한다. 실제 OS 값과 요청값의 관계는 플랫폼에 따라 다르다. 설정 변경을 위한 시스템 커널 값 수정은 수행하지 않는다.

동적 세션 결과는 `GET /strawberry/sessions/run_{session_id}/results?limit=100&offset=0`으로 페이지 조회하며, `object_uuid`, 확정 결과 및 위치 메타데이터를 반환한다. 독립 AI 서버의 HTTP 제어·조회와 GPU UDP 재생 시험 결과는 VALIDATION.md에 기록한다. 시험용 제어 클라이언트는 FM 운영 서비스 연동을 의미하지 않는다.

## TCP/MJPEG 비교 시험

AI의 MJPEG URL 입력을 사용한다. [녹화 영상 비교 스크립트](../validation/video_paths_benchmark.py)는 TCP 직접, UDP 직접, UDP 릴레이 경로로 입력을 재생한다. USB 카메라를 사용하는 TCP 시험의 송신기는 [`validation/tcp_usb_sender.py`](../validation/tcp_usb_sender.py)이며 `CAM_DEVICE`로 장치 경로를 지정한다. HTTP 포트는 5001이며 JPEG 스트림은 `/stream`, 송신 통계는 `/stats`로 조회한다.
