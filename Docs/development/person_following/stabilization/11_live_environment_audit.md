# Stage E-1 실기 연결·배포 감사

점검 시각 2026-12-05 03:30–03:50 UTC. 기준 HEAD `5d6709e`(`feature/person-following`), 안정화 수정은 미커밋 작업트리. 모든 점검은 읽기 전용이며 Pinky·운영 AI 서버의 프로세스, 파일, 설정을 바꾸지 않았다. 예외는 사용자가 직접 수행한 Pinky `~/.ssh/authorized_keys` 공개키 1줄 추가(주석 `fms-orchestrator-readonly`, 키 지문 `SHA256:55zFvqvTPhiS9ffI+KCuVPphsiUgp5SdZQ4tQggZoWk`)다.

## 연결 상태

| 경로 | 결과 | 상태 |
|---|---|---|
| Windows → Pinky ICMP, TCP/22 | Wi-Fi `<PINKY_IP>/24` 직접 경로(on-link). Ethernet `<AI_HOST_IP>` 유지 | Verified |
| Windows SSH | 전용 키로 `pinky@mate1` 비대화식 로그인 성공. 호스트 키 ED25519 `SHA256:zDQPNXzSMqtQpOWSRTGrdtTD9sxvvPX3M7e/41LIYRc` | Verified |
| `strawberry-ai`(bridge 네트워크) → Pinky TCP/22 | 연결됨. 5000·8080·9090 등은 현재 리스너 없음(시간 초과) | Verified |
| 카메라·스캔·관측 터널 | 운영 설정 `mate1.tunnel.yaml`은 카메라 `host.docker.internal:15012`, 스캔 `:15092/scan`을 사용. 로봇 `robot_node`는 Pinky 루프백 `127.0.0.1:<port>`의 `/follow-input`을 폴링. 현재 어떤 터널도 열려 있지 않고, 기존 터널 생성 명령은 기록에서 찾지 못함 | Not Verified |
| 시계 | Pinky UTC와 컨테이너 UTC가 초 단위로 일치. ms 단위 정합은 미측정. 프로필 `system_clocks_verified: false` | Partially Verified |

## Pinky 런타임 (부팅 후 1시간 14분)

- Ubuntu 24.04.4, 커널 6.8.0-1040-raspi(aarch64), ROS Jazzy, `ROS_DOMAIN_ID=11`, 네임스페이스 `/mate1`.
- 실행 중인 로봇 관련 서비스: `lamp_bringup`, `battery-buzzer`, `pinky-ble`뿐이다. **ROS2 bringup(모터·LiDAR), Nav2, 카메라 서버, 센서 브리지, 추종 컨트롤러가 모두 실행되지 않은 상태다.** 따라서 Topic·TF·Odometry·Watchdog의 실시간 상태는 조회 대상이 없었다.
- 기동 경로: `~/mate1/start.sh`가 bringup(모터·LiDAR·배터리), Nav2(`MAP=farm`), 보고 노드를 `/mate1`로 한 번에 실행한다. 카메라는 `person_following.camera.camera_stream_app`(포트 5000, 서명 키 필요) 또는 이전 `~/pi_camera_server.py`.

### 사용자 bringup 후 ROS2 상태 (03:56 UTC)

사용자가 직접 `~/mate1/start.sh`(bringup + Nav2 + report)를 실행했다. 이후 읽기 전용 조회 결과:

| 항목 | 결과 | 상태 |
|---|---|---|
| 노드 | `pinky_bringup`(기존 모터), `sllidar_node`, `robot_state_publisher`, `joint_state_publisher`, battery, `farmmate_report`, Nav2 전체(amcl, controller, planner, bt_navigator, behavior, velocity_smoother 등) | Verified |
| `/mate1/scan` | 10.05 Hz, `rplidar_link`, 720 beam, range 0.05–40 m | Verified |
| `/mate1/odom` | 23.8 Hz, 간격 최대 0.306 s (300 ms 한도 초과 순간 존재) | Verified, 주의 |
| TF | `base_link→rplidar_link` t=(-0.017, 0, 0.097), yaw 180°, 프로필 `base_from_scan`과 일치. `base_link→front_camera_link` t=(0.035, 0, 0.037) | Verified |
| `/mate1/cmd_vel` | Publisher: `behavior_server`, `velocity_smoother`(Nav2, 목표 없음). Subscriber: `pinky_bringup` | Verified |
| `/mate1/person_following/motor_cmd` | 존재하지 않음(전용 모터·컨트롤러 미기동) | Verified |
| Nav2 lifecycle | controller_server, bt_navigator, velocity_smoother `active` | Verified |
| 카메라 서버·센서 브리지 | 미기동 (포트 5000 리스너 없음) | Not Verified |

PF-12 점검: 100개 스캔에서 0.25 m 이내 반사 4,712점은 로봇 측면 |y|≈0.15 m 부근에 모였고 대부분 x<0이었다. 전방 경로(x>0, |y|≤0.20 m) 최소값은 0.218 m, 중앙값 0.50 m였다. 현재 로봇 앞 약 0.45–0.50 m에 물체가 있다. 12월 4일의 0.001–0.04 m 지속은 현재 자세에서 재현되지 않았다. 자기 반사가 경로 폭(0.20 m) 안으로 들어올 수 있는 구조는 확인됐지만 원인으로 확정하지 않았다(**Not Reproduced**). 정상 Dry Run에는 전방 1.1 m 이상 빈 공간이 필요하다.

## 배포 코드와 로컬 저장소 차이

| 구성 | 위치 | 저장소 관리 |
|---|---|---|
| 운영 AI 서버 | 컨테이너 `/tmp/phase12-worker-ai`, PID 163907, `127.0.0.1:18766`, 기동 21h52m | 아님. 차이는 PF-03(`api.py`, `session.py`, `vision_safety.py`, `path_safety.py`, `/follow-input`·`/following`) |
| 로봇 추종 패키지 | Pinky `~/person_following` (2026-12-04 배포) | **아님(PF-10)**. 저장소·Worktree·컨테이너 어디에도 사본 없음 |
| 이전 브리지 | Pinky `~/person-following-phase9-bridge.x5F2wd` | 아님 |

로봇 패키지 소스 사본(키·로그 제외)은 `.agent-runs/pf-live/pinky-snapshot-20261205/`(git ignore)에 두었다. 주요 파일 SHA-256:

| 파일 | SHA-256 |
|---|---|
| `robot_control/robot_node.py` | `6a460afc58e0b903743b589884f0865e502e6af1c385881392c0bb09e0924e85` |
| `robot_control/controller.py` | `6874cf067513a05ff0b1aa70c33e7ec2a0d91d89ceaa8a901317b6bae9c6d752` |
| `robot_control/motor_node.py` | `040f4fde60b5af6c1ac533a8d7482d852f207f769f20b8c6bef588923d3e53a3` |
| `robot_control/motor_session.py` | `78d2ffb2a25af38e7b557a2260431ad32ba2126d1ef8d8952030cb5b60560970` |
| `robot_control/actuation.py` | `308c4416864b6ce8b3c4745afd4d9e90eaef9a3a3bc6ac722e56ead81c90f6b6` |
| `robot_control/camera_origin.py` | `2c81260e9adf3eba644f6199bde2dad716da67df71fc38b374935605d4036270` |

## 로봇 제어 구조 (소스 확인)

- `robot_node`가 AI `/follow-input`을 50 ms 주기(요청 타임아웃 0.2 s)로 폴링하고 `/mate1/scan`, `/mate1/odom`, `/mate1/tf(_static)`을 구독한다. 독립적으로 LiDAR 경로 판단을 다시 계산한다.
- `FollowController.decide` 순서: 통신 실패 → 명령 300 ms 만료 → 소스 불일치 → 미잠금 → `(track_id, lock_generation)` 불일치 → 세션 정지 → 카메라 만료(300 ms, 서명 검증) → 대상 상실 → 로컬 LiDAR 무효 → 장애물·히스테리시스(정지 1.0 m / 재개 1.1 m, 폭 ±0.20 m) → bearing 무효 → 상위 STOP → intent 불일치. 통과 시 전진 0.05 m/s(상한 0.10), 회전은 별도 승인·점유 반경 필요(기본 비활성).
- Odometry 만료는 별도로 STOP으로 바꾼다. 실패 사유 대부분은 latch되어 운영자 재인가가 필요하다.
- 모터 경로: 전용 토픽 `/mate1/person_following/motor_cmd`(TwistStamped). `motor_node`는 퍼블리셔·구독자가 정확히 컨트롤러·전용 모터 하나씩일 때만 동작하고(`exclusive_path`), 명령 lease 300 ms, 피드백 오류 시 zero 및 재개 금지, `--no-motion` 모드가 있다. 기존 모터 노드와 시리얼 포트를 배타적으로 전환하는 `motor_session`이 있다.
- 인가: `--enable-motion`과 카메라 서명 키가 있어야 퍼블리셔가 생성되고, `SIGUSR1`/UI start로 arm, `SIGUSR2`/UI stop으로 해제.
- **Dry Run 경로**: `--enable-motion` 없이 실행하면 TwistStamped 퍼블리셔를 생성하지 않고(`self.output=None`) 후보와 STOP 사유만 JSONL로 기록한다.

## 기존 실기 기록 재사용 (2026-12-04, Pinky 로그)

Pinky에 남아 있는 컨트롤러 JSONL 3개를 Pinky 안에서 Python으로 집계했다(파일 전송 없음).

| 실행 | 기록 / 시간 | 비영점 후보 | 실제 비영점 명령 | 대상 confidence P10/P50 | 캡처→결정 P50/P95/P99 |
|---|---|---|---|---|---|
| follow-ready | 2,908 / 154 s | 2,205 | 18 (arm 18) | 0.71 / 0.81 | 139 / 212 / 248 ms |
| follow-continuous | 2,723 / 143 s | 2,058 | 7 (arm 9) | 0.83 / 0.87 | 149 / 248 / 299 ms |
| ui-follow-control | 120,168 / 4,007 s | 2,105 | 0 | 0.81 / 0.84 | 130 / 206 / 264 ms |

- 정상 조건에서 컨트롤러가 유효한 전진 후보를 만들었고, 이전 단계에서 실제 저속 전진과 정지가 수행됐다(`trial-1-result.json`: `forward_then_stopped`, 정지 사유 `communication_unavailable`, 회전 미검증). 이 시험은 이번 안정화 Stage 이전에 수행됐다. 이번 Stage의 검증으로 계산하지 않는다.
- TRACKING 기록 중 `camera_stale_or_invalid`가 follow-ready 11.5%, follow-continuous 15.3%였다. 캡처→결정 P99가 300 ms 한도에 가깝다(PF-11 후보).
- ui-follow-control은 대부분 AI 세션 404·타임아웃으로 `communication_unavailable` STOP을 유지했다(안전 측 동작). 12분 이후 로컬 LiDAR 전방 거리 중앙값이 0.001–0.04 m로 50분 이상 유지됐다. 실제 근접 물체인지 자기 반사(마스크 없음)인지 미확인(PF-12 후보).

## PF-04 Skip 테스트

- `test_dry_run_conversion`은 `experiments.sensor_fusion.follow_command_dry_run.convert(observation, field_map, MessageClass, clock)`를 요구한다. 관측 필드를 임의 ROS 메시지 필드로 옮기고 알 수 없는 매핑에 `ValueError`를 내는 변환기다.
- 이 모듈은 저장소, git 전체 이력, 운영 AI 사본(`/tmp/phase12-worker-ai`, 해당 test는 import만 남음), Pinky 배포본 어디에도 없다.
- 배포된 실기 경로는 이 변환기를 쓰지 않는다. 로봇은 `/follow-input` JSON을 `FollowController`가 직접 해석하고, Dry Run은 `robot_node`의 퍼블리셔 미생성 모드로 수행된다. 따라서 Dry Run 진행의 선행 조건이 아니며 안전 제어 경로에 영향이 없다고 판단한다.
- Skip은 해소되지 않았다. 해당 테스트는 존재하지 않는 Phase 9 API에 대한 검증으로 남아 있으며 통과로 계산하지 않는다(**Not Verified**). 대신 실제 경로인 `FollowController`에 대한 회귀 테스트가 필요하다(PF-10 후속).

## 신규 이슈 후보

| ID | 내용 | 상태 |
|---|---|---|
| PF-10 | 로봇 추종 패키지(컨트롤러·모터·카메라·브리지)가 Pinky에만 있고 버전 관리되지 않음. 안전 경로 코드의 변경 이력·리뷰·회귀 테스트 부재 | Open |
| PF-11 | 실기 카메라 신선도 여유 부족: 캡처→결정 P99 248–299 ms vs 300 ms 한도, TRACKING 중 11–15% STOP | Open, 실측 분해 필요 |
| PF-12 | LiDAR 전방 거리 ~0 m 장시간 지속 기록. 자기 반사 여부 미확인 | Open, 실측 필요 |

## E-1 완료 기준 판정

| 기준 | 상태 |
|---|---|
| Windows에서 Pinky 접근 | Verified |
| Docker에서 필요한 통신 경로 | Partially Verified (TCP/22 도달, 터널·서비스 미기동) |
| 배포 코드 차이 | Verified (AI: PF-03, 로봇: 비관리 배포본 해시 기록) |
| 실제 Camera·ROS2 상태 | ROS2·LiDAR·Odom·TF·Nav2: Verified (사용자 bringup 후). Camera: Not Verified (서버 미기동) |
| 누락 테스트 영향 | Verified (실기 경로 비의존, Skip 유지) |
