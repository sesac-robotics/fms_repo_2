# 연결 재사용, PF-10 편입, PF-14 수정 (2026-12-05)

브랜치 `TA-PP/unified-ai`, 작업트리 `orca_workspace/fms_repo_2/unified-ai`. 기준 `6b64739`(PF-19/20) 이후 커밋:

| 커밋 | 내용 | Pinky 배포 대상 |
|---|---|---|
| `ff2474f` | AI 스캔 폴러가 HTTP/1.1이면 연결 재사용 | 아니오 (AI) |
| `5ea0fb2` | PF-10: Pinky 배포본을 그대로 저장소 편입 (`robot_control/`, `camera/`, `sensor_fusion/bridge.py`, `lidar_camera_projection.py`, README). 해시는 감사 기록과 실기 재확인값과 일치. `mate1*.yaml`, `camera_calibration.yaml`은 ignore | 변경 없음 |
| `626c4a4` | `robot_node.InputPoller` 연결 유지 | **예** `robot_control/robot_node.py` |
| `4220634` | 브리지 threaded HTTP/1.1 + AI 폴러 1회 재시도 | **예** `sensor_fusion/bridge.py` |
| `10ccd81` | PF-14 논리 대상 ID | 아니오 (AI만) |

## 1. robot_node 연결 재사용 (`626c4a4`)

- **이전 구조**: 50 ms마다 `HTTPConnection(timeout=0.2)`을 새로 열고 닫았다. Pinky→역방향 터널→중계→AI 경로에서 새 연결 p50 94 ms / p90 123 ms, 유지 연결 p50 30 / p90 40 ms였다. 연결 생성 실패와 지연이 `communication_unavailable`·`command_timeout`·`camera_stale_or_invalid`(camera_tick 이중 계산)로 이어졌다.
- **변경**: 연결 하나를 유지한다. 다음 경우에는 연결을 폐기한다.
  - Timeout, non-200 응답, 4096 B 초과 응답, 본문을 끝까지 읽지 못한 응답, `Connection: close` 응답.
  - 늦게 도착한 이전 응답이 다음 요청의 응답으로 읽히는 일은 구조적으로 불가능하다.
  - 유지 연결이 응답 전에 상대측에서 닫힌 경우(RemoteDisconnected, Reset, BrokenPipe, Aborted)에만 새 연결로 1회 재요청한다. 나이는 첫 시도 시작 시각 기준이라 보수적이다.
  - `close()`는 스레드를 멈추고 연결을 닫는다.
- **불변**:
  - 0.2 s 소켓 timeout.
  - 실패 poll은 `observation=None`이 되어 `communication_unavailable`로 STOP과 latch로 이어진다.
  - 300 ms Watchdog, `OperatorControl` 재인가, `X-Follow-Status` 계약, 응답 tuple 형식.
  - 진단에 `connection_reused`와 `connections_opened`가 추가됐다.
- **테스트**: `experiments/person_following/robot_control/test_input_poller.py` 10건 통과.
  - 단일 연결 유지.
  - HTTP/1.0 호환.
  - timeout 후 늦은 응답(seq 3)을 절대 반환하지 않음.
  - 응답과 요청이 1:1로 대응.
  - 유지 연결 끊김은 실패 없이 재시도.
  - 503 응답과 초과 응답은 실패 후 재연결.
  - 서버 부재 시 매 poll 실패.
  - 유지 연결로도 상태 헤더 전송.
  - 종료 시 연결 해제.
  - 같은 테스트를 배포본 `robot_node.py`에 돌리면 연결 유지 관련 단언이 실패한다(회귀 검출 확인).

## 2. 브리지 HTTP/1.1 (`4220634`)

- **이전 구조**: 배포 브리지는 단일 스레드 `HTTPServer`와 HTTP/1.0을 쓴다. 시험용 launcher가 요청 소켓에 2 s timeout을 줬다(PF-15).
  - 단일 스레드에서 HTTP/1.1을 켜면, 유지 연결 하나가 `handle()` 루프를 점유해 다른 클라이언트가 idle timeout 전까지 막힌다. AI가 35 ms마다 poll하므로 사실상 영구 점유가 된다.
- **변경**: `ThreadingHTTPServer`(daemon threads), `protocol_version="HTTP/1.1"`, 연결당 idle timeout 2.0 s(기존 값 유지)를 쓰고 launcher 없이 저장소 코드에 반영했다.
  - 모든 200 응답은 `Content-Length`를 보낸다. 404는 `send_error`라서 `Connection: close`로 연결을 닫는다.
  - 스캔과 로봇 시계는 같은 응답에서 응답 시점에 읽으므로, 둘 사이에 별도 요청이나 blocking이 없다.
  - 버퍼 접근은 기존 `buffer.condition` 잠금을 사용한다.
- **AI 폴러(scan.py)**:
  - 응답을 끝까지 읽지 않았거나 `will_close`이면 연결을 폐기한다.
  - 유지 연결이 응답 전에 닫히면 1회 재시도한다.
  - clock 표본 구간(started..received)의 의미는 그대로다. 유지 연결에서는 연결 수립 시간이 빠지므로 표본 불확실성이 줄어든다(테스트에서 RTT < 50 ms, loopback).
- **테스트**: `experiments/sensor_fusion/test_bridge_server.py` 8건을 포함해 센서 suite 38건 통과(1 skip).
  - Content-Length 경계와 단일 연결 20회 요청. 시계는 응답마다 새로 읽힘.
  - 유휴 유지 연결이 다른 클라이언트를 막지 않음.
  - 헤더가 끝나지 않은 정지 요청이 다른 클라이언트를 막지 않고 idle timeout으로 닫힘.
  - 3개 동시 polling에서 90/90 성공.
  - 404 응답 길이와 연결 종료.
  - idle 종료 뒤 재연결.
  - AI 폴러 유지 연결, 끊김 재시도.

## 3. PF-14 논리 대상 ID (`10ccd81`)

- **이전 구조**: `Target.lock_id`는 현재 tracker ID다. Re-ID 복구 시 새 tracker ID로 바뀌고(`pipeline.py` recovered), follow-input `track_id`도 바뀌었다.
  - 로봇은 `--track-id` 고정이라 `target_lock_mismatch`(latch)가 되고 `robot_node` 재시작 없이는 재개할 수 없었다. 실측으로 14→15→16을 확인했다.
- **변경**:
  - `Target.target_id`는 잠금 시점의 tracker ID이며 reset 전까지 고정이다. `lock_id`는 현재 연관 tracker로 기존 그대로다.
  - live 필드에 `locked_target_id`를 추가했다.
  - `vision_safety` 출력의 `track_id`는 논리 대상이고, `tracker_track_id`는 현재 tracker다.
  - follow-input에 `tracker_track_id`를 추가했다.
- **안전 정책 유지**:
  - 가시성 판정은 여전히 현재 tracker 연관을 요구한다.
  - 복구는 Re-ID 임계값, anchor, margin, `confirmation_frames`를 모두 통과해야 한다.
  - 새 잠금은 reset을 거쳐야 하고(`initialize`가 기존 잠금을 거부) `lock_generation`이 증가하므로, 다른 사람이나 다른 잠금은 계속 `target_lock_mismatch`다.
  - 상실부터 복구까지는 `target_lost`(STOP_LATCH)여서 disarm된다. 재개는 운영자의 새 start를 거쳐야 하며, PF-17과 PF-19/20 검증을 그대로 통과해야 한다. 자동 재개는 없다.
  - 로봇 코드는 변경하지 않았다.
- **테스트**: `test_target_identity.py` 11건 통과.
  - 복구 후 `(lock_id, target_id)=(15, 14)`.
  - 다른 외형은 복구되지 않음.
  - 확인 프레임이 부족하면 복구되지 않음.
  - 출력 `track_id`=14, `tracker_track_id`=15.
  - 연관이 다르면 `target_lost`.
  - 배포 컨트롤러 기준으로 복구 후 lock 검사를 통과하고, 복구 중에는 `target_lost`, 새 generation이나 다른 ID는 mismatch.
  - 수정 전 코드에서는 4건이 실패한다.
  - `FOLLOW_ROBOT_NODE`를 저장소 `robot_node.py`로 지정하면 control_interface 전체 45건이 skip 없이 통과한다.

## 4. Pinky 배포 제안 (승인 대기)

대상 파일은 2개다. 나머지 배포 파일은 바이트 단위로 동일하다.

| 파일 | 배포본 SHA-256 | 변경본 SHA-256 |
|---|---|---|
| `robot_control/robot_node.py` | `6a460afc…88a2` | `18cc7442…1db7` |
| `sensor_fusion/bridge.py` | `328f6881…a5e` | `0213dee7…b94a` |

- **방식 (제안)**: `~/person_following`은 건드리지 않는다.
  - `/tmp/pf-live-20261205/pkg/person_following`에 배포본 전체를 복사하고 위 2개 파일만 교체한다.
  - `PYTHONPATH`로 그 사본을 우선 사용한다.
  - 카메라 키와 프로필은 기존 경로를 읽기 전용으로 쓴다.
- **Rollback**: 새 프로세스를 종료하고 기존 명령(배포본, launcher)으로 다시 실행한다. 설치 파일은 변경되지 않으므로 복원할 파일이 없다.
- 모터 publisher 없이 Dry Run으로만 실행한다(`dry_run.sh`는 `--enable-motion`을 거부).

## 5. 미해결

- 실측 전후 비교(5분 정상 상태)는 bringup, 배포 승인, 충분한 배터리가 갖춰진 뒤에 진행한다.
- LiDAR coverage(사람 정면): 읽기 전용 probe(`coverage_probe.py`)를 준비했다. 최대 gap 위치, gap 안 beam 유형(inf/nan/range_min 미만), gap 가장자리 거리, 정면 최근접 군집(거리, 폭), beam 간격을 기록한다. 실측 대기 중이다.
