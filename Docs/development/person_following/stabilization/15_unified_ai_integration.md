# 통합 AI 버전 구성과 PF-17 해결 (Task 1–2)

작업트리 `<WORKSPACE>/orca_workspace/fms_repo_2/unified-ai`, 브랜치 `TA-PP/unified-ai`(기준 `5d6709e`, push 없음). 운영 AI(18766)와 Pinky 내부 코드는 바꾸지 않았다.

| 커밋 | 내용 |
|---|---|
| `fa28063` | 안정화 수정 PF-01/05/06/07/09와 회귀 테스트. 메인 작업트리 미커밋본과 동일(Live Validation 런타임 `pf-live-e2`와 SHA-256 일치) |
| `9346817` | 배포 Pinky 연동 인터페이스 이식 |
| `be58b2a` | PF-17 상태 계약과 테스트 |

## Task 1. 통합 기반 판단

**확인한 사실**
- 배포 연동 코드(`/follow-input`, `/following`, 서명 전달)는 Git 이력 어디에도 없다(전 브랜치 검색 0건). 배포본은 `/tmp/phase12-worker-ai`에만 있다.
- 배포본은 커밋 `5d6709e`(HEAD)에 연동 기능만 더한 상태다.
  - `pipeline.py`, `experiments/reid/target_tracking/pipeline.py`는 HEAD와 같다.
  - 차이: `api.py` +98줄(삭제 0), `session.py` +27/−1, `mjpeg.py` +2/−1, `vision_safety.py`의 경로 계산을 `path_safety.py`로 분리, 모니터 following UI +46.
  - 장비별 `mate1*.yaml`은 git ignore 대상이라 커밋하지 않았다.
- 안정화본은 HEAD에 수정 4파일과 테스트 3파일을 더한 상태로, 회귀·실기 결과가 이 해시에 묶여 있다.

**판단: 안정화본을 기반으로 배포 추가분을 이식한다.**
- 배포 추가분은 대부분 추가 전용이라 충돌이 작다. 실제 수동 병합은 `session.py`의 두 hunk(`reset_target`의 generation 증가, `snapshot` 인자)뿐이었다.
- 반대 방향(배포 기반에 안정화 이식)은 결과 트리가 같아도 Git 이력과 기존 검증 근거를 잃는다.
- 결과: 연동 파일 6개는 배포본과 바이트 동일이다. `session.py`는 "안정화본 + 배포 연동 추가 22줄"로, 안정화 대비 차이가 연동 추가분뿐인 것을 diff로 확인했다.
- `vision_safety`는 배포 쪽 `path_safety.path_geometry`(Pinky와 SHA-256 `b2271388…` 동일)를 쓴다. 이전 인라인 계산과 무작위 스캔 3,000개(inf·nan·`range_min` 미만·전방 간격·짧은 `range_max` 포함)에서 출력 불일치가 0건이었다.
- 스냅샷의 `vision_safety`는 매번 현재 시각으로 다시 계산된다. 따라서 PF-05 만료 처리와 결합해도 오래된 관측이 전진 intent로 남지 않는다.

## Task 2. PF-17 계약

### `operator_sequence`의 실제 의미 (소스 확인)
- 로봇 `OperatorControl.sequence` = 로봇이 마지막으로 처리한 `operator_control.sequence`.
  - 첫 요청에서는 동기화만 하고(`operator_start_not_inherited`) 명령을 실행하지 않는다.
  - 이후 더 큰 sequence만 처리한다. 작으면 `out_of_order`, 같으면 재처리하지 않는다.
- 로봇은 상태 보고에 같은 값을 `sequence`와 `operator_sequence` 두 이름으로 보낸다(`robot_node.py:322-323`).
- AI에는 `operator_sequence`를 읽는 곳이 없었고, Codex 기록에도 추가 목적이 없다. 동작으로 보면 "운영자 요청 확인 번호"를 이름으로 명시한 것이다.
- 재허가(robot 측) 조건은 네 가지다.
  - 새 sequence의 start일 것
  - 요청 나이 + 왕복 시간 < 300 ms일 것(아니면 `operator_start_expired`)
  - `instance`가 같을 것
  - `(target_id, lock_generation)`이 로봇 시작 인수와 같을 것

### 정의한 계약 (`RobotFollowStatus`)
| 규칙 | 결과 |
|---|---|
| 필수 필드 | `instance`(패턴), `sequence`, `armed`, `ready`, `target_id`, `lock_generation`. `reason`은 선택. 하나라도 없으면 400 |
| `operator_sequence` | 정식 이름. 없으면 `sequence`로 정규화(이전 컨트롤러 호환). 있으면 `sequence`와 같아야 하며 다르면 400 |
| 타입 | strict. 문자열 숫자·bool·실수·음수는 400 |
| 알 수 없는 필드 | 계속 400(`extra="forbid"` 유지). 크기 1,024 B 초과도 400 |
| 발행하지 않은 번호 확인 | `operator_sequence` > 세션 sequence면 409 |
| 재허가(`POST /following start`) | 기존 조건(최신 `expected_sequence`, 0.5 s 이내 보고, ready, 미동작, 대상 TRACKING, `track_id`·`lock_generation` 일치)에 **로봇이 최신 요청을 확인했을 것**(`operator_sequence == sequence`)을 추가 |
| `acknowledged` | `operator_sequence == sequence` 기준 |
| 새 컨트롤러 instance | 기존대로 stop 발행(sequence+1) |

이 계약은 안전 의미를 바꾸지 않는다. 비정상 상태 보고는 계속 비-200이 되고, 로봇은 `communication_unavailable` STOP을 유지한다.

### 검증
`experiments/person_following/control_interface/test_follow_contract.py` 17개 통과(독립 런타임 `/tmp/fms-dev/unified-ai-t2`, CUDA 숨김).
- 캡처한 실제 로봇 헤더 80회 → 80/80 `200`. 이전 배포 `api.py`로 바꾸면 이 테스트를 포함해 13개가 실패한다(PF-17 재현).
- 누락·잘못된 타입·불일치·알 수 없는 필드·과대 크기·미발행 번호·만료된 상태 보고·이전 `expected_sequence`·확인 전 재허가·generation/track 불일치·새 instance를 다룬다.
- 배포 `robot_node.py`(SHA-256 `6a460afc…`)의 `OperatorControl`을 AST로 추출해 이 API와 맞물렸다. 전체 주기, 만료 start 거부, 새 프로세스 비상속, PF-14 대상 불일치 거부를 확인했다. 이 테스트는 `FOLLOW_ROBOT_NODE` 환경변수가 있을 때만 실행된다.

기존 CPU 회귀(같은 런타임): control_interface 26개 통과, `test_fusion` 24개 통과·1개 skip(PF-04), `test_tracking_initialization` 7개 통과.

### 독립 인스턴스와 실기 연결 (모터 명령 없음)
- 통합 AI: `127.0.0.1:18868`(`uni_ctl.sh`, 스트림 설정은 배포 `mate1.tunnel.yaml`과 포트만 다름). 모바일 모니터 publisher를 이 인스턴스에 연결했다.
- Windows 중계 경유 캡처 헤더: 80/80 `200`, p50 2 ms, 서명 전달 확인.
- Pinky `robot_node`(배포본, `--enable-motion` 없음, 서명 키 사용, 잠금 없음) 20초 실행:
  - 폴링 278회 중 `200` 261회(93.9%), `TimeoutError` 17회, `400` 0회.
  - 성공 응답 p50/p95/p99 = 65 / 90 / 166 ms.
  - 정지 사유: `target_unlocked` 577, `communication_unavailable` 78, `command_timeout` 3.
  - 비영점 후보 0, `actual_command` 0. `/mate1/person_following/motor_cmd`는 `Unknown topic`.
  - AI 로그의 해당 세션 `/follow-input` 344건은 모두 `200`.

### AI 출력 영향
검출·추적·Target·Re-ID 코드는 안정화본과 바이트 동일하다. 바뀐 것은 API 계약과 동작이 같은 경로 계산 분리뿐이다. 따라서 GPU 25개 영상 회귀는 수행하지 않았고 CPU·API 회귀로 대체했다. 독립 QA는 아직 수행하지 않았다.

## 남은 일
- 독립 QA(Opus) 교차 검증 후 통합 여부 결정.
- 모바일 모니터에 제어 경로(`vision_safety`)와 진단 지표 구분 표시(Task 5).
- PF-18(네트워크), LiDAR 커버리지 위치 측정, Dry Run 재개(Task 4–6).

## 독립 QA 결과 (Opus, `be58b2a`, CPU 전용)
보고서: 작업트리 `orca_workspace/fms_repo_2/stab-qa`의 `Docs/development/person_following/stabilization/qa_unified_ai.md`(미커밋). 기존 스위트 26 / 25(1 skip) / 7 통과, 경계 테스트 13개 추가(미커밋, 결함 2개 재현).
- 이식 정확성: 연동 파일은 배포본과 바이트 동일, `session.py`는 안정화본 + 연동 22줄, 검출·추적·Re-ID 코드는 `pf-live-e2`와 바이트 동일. PF-01/05/06/07/09 유지.
- `path_geometry`는 이전 인라인 계산과 경계 15종(빈 스캔, 전부 inf/nan, range_max ≤ resume, 각도 wrap, 평행이동·180° 회전 등)에서 출력·예외가 같다.
- 재전송·동시 start(24개 중 1개만 수락)·start/stop 경합·재시작·세션 재연결·네트워크 손실 후 자동 재개 없음·안전 상수 불변: 경계 정상.
- 결함: **PF-19**(D1, Low–Medium, 대상 재설정 중 start 수락 창), **PF-20**(D2, Low, 고아 레코드). 경계 B1: 토큰 없는 GET `/follow-input`가 상태를 바꾼다(배포본에서 이어진 동작, 로봇 재검증으로 안전 측).
- 코디네이터 교차 확인: D1·D2의 코드 위치를 소스에서 직접 확인했다. 실제 창 길이(프레임 1회 읽기 + 추론 1회, 약 100–150 ms 추정)는 실기에서 측정하지 않았다.

## PF-19 / PF-20 수정 (`6b64739`)
- **PF-19:** `follow_barrier`가 대상 재설정·일시정지 시작 시점에 처리한다. `service.lock` 한 구간 안에서 stop 발행(sequence+1)과 차단 설정을 함께 하고, 이는 `pipeline_lock` 대기보다 앞선다.
  - start 거부: 차단 중이거나, start가 관측을 읽은 뒤 새 차단이 시작됐으면 409를 반환한다(관측 전후 epoch 비교). 그래서 재설정 이전 관측으로는 재설정 이후에도 허가할 수 없다.
  - 거부된 start는 상태에 남지 않는다. stop은 항상 허용된다.
  - 재설정이 실패해도 차단은 해제된다.
  - 재설정 뒤에는 새 대상 잠금, 로봇의 `(target_id, lock_generation)` 일치, 명시적 start가 있어야 동작한다.
- **PF-20:** `follow_control_record`는 아직 등록된 세션에만 레코드를 만든다. 제거와 경합한 요청은 404를 받는다.
- 기존 안전 기준과 `operator_sequence` 계약은 그대로다.
- **검증** (새 런타임 `/tmp/fms-dev/unified-ai-pf19`, CUDA 숨김):
  - control_interface 34개 통과(계약 테스트 17 → 25개, 실제 `OperatorControl` 연동 포함). `test_fusion` 통과(1 skip), `test_tracking_initialization` 7개 통과.
  - 새 테스트 8개 중 7개는 `be58b2a` API에서 실패한다(결함 재현). 나머지 1개는 재설정 이후 재허가 경로의 회귀 테스트다.
  - QA 경계 테스트 13개도 통과했다(D1·D2 재현 테스트 포함). 단, QA 보조 함수가 이전 형식 레코드를 직접 만드는 부분만 새 필드에 맞게 고친 사본으로 실행했다.
- 통합 AI 18868은 `6b64739` `api.py`로 재시작했다(SHA-256 앞자리 `e9bd1683`).
