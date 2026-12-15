# Stage E-4/E-5 Dry Run 사전 검증 (2026-12-05)

범위: 사용자 승인(카메라·브리지·독립 AI·SSH 터널·모터 명령 없는 Dry Run). 코드 수정 없음. Pinky 배포 파일·운영 AI(18766)·기존 ROS2 프로세스는 바꾸지 않았다. 사람이 참여하는 시나리오(`dry_run_follow`)는 아래 차단 요인 때문에 아직 수행하지 않았다.

## 구성

| 구성 | 위치 / 값 |
|---|---|
| Dry Run AI | 컨테이너 `/tmp/fms-dev/pf-dryrun-ai`, `127.0.0.1:18867`, `dry_ctl.sh`. 배포 `/tmp/phase12-worker-ai/person_following` 복사본(`._*` 제외), 실험 소스 1,232개 복사, 모델·데이터는 읽기 전용 링크. 스트림 설정 `mate1.dryrun.yaml`은 배포 `mate1.tunnel.yaml`과 포트 2줄만 다름(15112, 15192) |
| 경로 | Pinky `robot_node` → `127.0.0.1:18769`(SSH `-R`) → Windows `revrelay.js` `127.0.0.1:18867` → 컨테이너 `revpool.py` 유휴 연결 풀 → AI. 바이트 중계만 하며 내용 해석·캐시 없음 |
| `robot_node` | Pinky `/tmp/pf-live-20261205/dry_run.sh` (`--enable-motion` 인수가 있으면 실행 거부). `--camera-key-file`로 서명 검증 경로 사용 |
| 18866 안정화 AI | Dry Run 동안 GPU 단일 사용을 위해 정지 |

## 검증 결과

| 항목 | 상태 | 근거 |
|---|---|---|
| `--enable-motion` 없이 모터 퍼블리셔 미생성 | **Verified** | 코드 `robot_node.py:234`(`create_publisher`는 `enable_motion`일 때만). 실행 중 `ros2 topic info /mate1/person_following/motor_cmd` → `Unknown topic`, 노드 퍼블리셔는 `/rosout`·`/parameter_events`뿐, 로그 `actual_command=None` 전 레코드 |
| 정상 상황 전진·회전 후보 생성 | **Blocked** | PF-17: 배포 조합에서 첫 폴링 이후 모든 응답이 400 → `communication_unavailable`. PF-18: Wi-Fi 단절로 경로 불안정. 12-04 기록(수정 전 버전)에서는 비영점 전진 후보 2,058–2,205건이 있었다(이번 Stage 검증 아님) |
| 결함 시 STOP | Partially Verified | 통신 실패·시간 초과 시 `communication_unavailable`/`command_timeout` STOP, 실행 4회·수천 레코드 동안 비영점 후보 0. 카메라 만료·장애물·대상 상실 결함 주입은 미수행 |
| PF-14 STOP 유지 조건 | 소스 확인, 실기 미관찰 | [이슈 기록 PF-14](02_issue_registry.md) |
| `robot_node` HTTP 자체 | 부분 확인 | 루프백 고정 응답 서버 대상 279/279 `200`, p50 1.5 ms. 실제 경로에서는 같은 시점 별도 프로세스 폴링은 80/80 성공(p50 69 ms)인데 `robot_node`는 84/84 시간 초과인 구간이 있었다. Wi-Fi 단절과 겹쳐 원인을 분리하지 못했다(**Not Verified**) |

## LiDAR 거리 연관과 전방 장애물 판단의 관계

- AI의 거리 융합(`fusion.py`: `ambiguous_lidar_clusters`, `surface_extends_beyond_target`, `overlapping_person_boxes`)은 `/follow-input`에 들어가지 않는다. `vision_safety.snapshot`은 거리 융합을 읽지 않는다.
- AI `vision_safety`: 브리지 스캔으로 전방 경로(x>0, |y|≤0.20 m) 최소 거리, 커버리지(±90° 간격 ≤6°, `range_min` 미만 없음), 1.0/1.1 m 히스테리시스를 계산해 `following_intent`를 STOP으로 만든다(`insufficient_lidar_coverage`, `obstacle_in_forward_path`, `forward_hysteresis`, `stale_lidar`).
- 로봇 `FollowController`: `/mate1/scan`을 직접 구독해 같은 `path_geometry`(SHA-256 동일)로 다시 판단한다. 순서는 통신 → 명령 만료 → 소스 → 잠금 → `(track_id, generation)` → 재생 → 카메라(300 ms, 서명) → 대상 → **로컬 LiDAR 유효성** → **로컬 장애물/히스테리시스** → bearing → **상위 intent STOP이면 AI 사유 그대로** → intent 일치. 즉 로컬 판단과 AI 판단이 모두 통과해야 하며, AI 쪽 네트워크 경유 스캔 만료도 로봇을 멈춘다.
- 현재 장소에서는 두 경로 모두 커버리지 판정이 주된 STOP이다([E-2 정정](12_live_detection_stabilization.md#정정-e-4-확인-위-stop-사유는-로봇-입력이-아니다)).

## Phase 11 설계 대비 현재 구조

Phase 11 지시서(Codex 기록, 12-04)와 배포본을 비교했다. Pinky `logs/rotation-code-backup`(12-04 09:47)이 회전 추가 전 상태다.

| 항목 | Phase 11 설계 | 현재 배포 |
|---|---|---|
| 역할 분리 | AI는 추종 정보, Pinky 컨트롤러가 속도 생성, 로컬 LiDAR 최종 판단 | 동일 |
| 전송 | WebSocket 또는 기존 인터페이스 | HTTP 50 ms 폴링(타임아웃 0.2 s, 백업본 0.1 s), 요청마다 새 연결 |
| 입력 필드 | target_locked/visible/state, bearing, camera_valid, lost_direction, following_intent, forward_allowed, safety_reason, observation_timestamp, sequence_id, session_id | `forward_allowed`·`safety_reason`·`lost_direction`·`sequence_id` 없음. 대신 `camera_capture_ns`+HMAC 서명, `lock_generation`, `operator_control`, `decision_reason`. 세션은 URL |
| 회전 | ±10° 초과 시 P 제어(kp 1.0, 최대 0.20), 회전 안전 검증 전 0 | 기본 비활성(`rotation_disabled`). 활성 시 kp 0.86, 0.15 rad/s(상한 0.25), 회전 반경 필수. 백업본 이후 추가 |
| 5–10° | 정지·대기 | `hold` |
| 재활성화 | 명시적 사용자 재활성화 | `SIGUSR1` 또는 UI start(`operator_control` sequence·instance·target 일치). 12-04 15:00 추가, PF-17 유발 |
| Watchdog | 300 ms, 통신·카메라·LiDAR 만료 시 0 | 동일(명령·카메라·스캔·odom 300 ms). 모터 lease 300 ms |
| 거리 추정 | 핵심 지표 제외, LiDAR association 개선 중단 | 동일. 다만 레거시 거리 제어가 AI 텔레메트리에 남아 혼동 유발(E-2 정정) |

## Dry Run AI(배포)와 안정화 AI 차이

설정: `control.yaml`(`fc0e955e…`)·`config.yaml`(`f5c167f9…`) 동일. Pinky `control.yaml`도 같은 해시. 스트림 설정은 포트만 다름.

| 파일 | 배포에만 있음 | 안정화에만 있음 |
|---|---|---|
| `api.py` | `/follow-input`, `GET/POST /following`, `RobotFollowStatus`(extra forbid), 세션 정지 시 following stop | — |
| `session.py` | `follow_lock_generation`(reset 시 증가), `follow_capture_signature`, `snapshot(follow_input=True)` | PF-05(만료 시 identity LOST), PF-06(작업 스레드 오류 종료 기록), PF-07(소스 단일 close), PF-09(만료 미리보기 선택 거부) |
| `sensor_fusion/mjpeg.py` | `X-Capture-Signature` 전달(로봇 서명 검증에 필수) | — |
| `sensor_fusion/vision_safety.py`, `path_safety.py` | 경로 계산을 `path_safety.path_geometry`로 분리 | 같은 계산 인라인(동작 동일) |
| `pipeline.py`, `target_tracking/pipeline.py` | — | PF-01(null seed 잠금 방지), 선택 시 tracker ID 필수 |
| `monitor.js/html` | following 제어 UI | — |

따라서 안정화 AI는 로봇에 연결할 수 없고(엔드포인트·서명 없음), 배포 AI는 PF-01·05·06·07·09 수정이 없다(PF-03).

## 남은 일

1. PF-17 처리 방향 결정(코드 변경, 별도 승인).
2. 안정된 무선 환경 또는 유선 경로 확보(PF-18). 그 전 Dry Run 결과는 통신 STOP이 지배한다.
3. 그 후 `dry_run_follow`(정면·좌우·이탈·전방 차단·상실) + 결함 주입(중계 정지, 카메라 터널 정지, 브리지 터널 정지) 수행. 정면 1.1 m 이상, +15–20° 방향 저반사 물체가 없는 위치 필요.
