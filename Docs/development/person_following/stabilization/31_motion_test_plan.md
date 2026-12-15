# 31. 제한된 실기 직선 추종 시험: 안전 확인과 실행 계획 (2026-12-06)

목적: 실제 Pinky가 사람을 인식한 뒤 모터 명령을 받아 움직이는지 확인한다. 속도는 기존 기본값 0.05 m/s다. 회전은 끈다. 안전 거리, 속도 상한, Watchdog, 제어 허가 정책(legacy), 안전 게이트는 바꾸지 않는다. 알고리즘 개발과 대규모 실험은 중단한다.

## 1. 모터 경로와 속도(확인 완료, 무변경)

| 항목 | 내용 | 근거 |
|---|---|---|
| 모터에 적용되는 제어 | **A만**: 배포 robot_node(95911e72), 6° 각도 공백 규칙, AI LiDAR gate, legacy 권한. 모든 STOP 사유에서 즉시 0 출력과 권한 해제가 일어나고, 재주행에는 새 운영자 시작이 필요하다. | `robot_node.py`, `follow_state.py` |
| E·RO | 모터와 무관하다. 같은 실행의 robot_node 기록과 raw scan으로 Offline 재계산한다(`architecture_replay.py`, `rotation_compare.py`). | 아래 §3 |
| Shadow 병행 실행 안 함 | `--enable-motion`과 `--shadow`는 parser가 거부한다(우회하지 않음). 두 번째 dry 인스턴스도 쓰지 않는다. API는 보고하는 로봇 인스턴스가 바뀌면 `stop`을 발행하므로 주행 인스턴스가 계속 해제된다. | `api.py` 377–379 |
| 명령 경로 | robot_node → `/mate1/person_following/motor_cmd`(TwistStamped, frame `base_link`) → 전용 모터 어댑터 `motor_node --hardware-approved`(040f4fde). 기존 모터의 `cmd_vel` 입력은 사용하지 않는 토픽으로 재매핑된다. odom·tf는 같은 `/mate1/odom`, `/mate1/tf`로 발행된다. | `actuation.py`, `motor_node.py` |
| 발행 조건 | 권한 있음 + `exclusive_path`(Publisher가 컨트롤러 하나, Subscriber가 전용 모터 하나, 기존 모터 노드 없음) | `robot_node.py` 365 |
| 속도 | `linear_mps` 0.05(기본). 상한 `max_linear_mps` 0.10, 어댑터 lease도 0 ≤ x ≤ 0.10을 강제한다. 전진과 회전은 동시에 나가지 않는다. | `controller.py` 41–52, `actuation.motor_lease` |
| 회전 | 컨트롤러 `enable_rotation` 기본 꺼짐. 어댑터도 `--enable-rotation` 없이 각속도가 0이 아니면 거부한다(둘 다 사용 안 함). | |
| Watchdog | 명령 lease 300 ms(어댑터 5 ms 타이머), 피드백 300 ms 만료 또는 오류 시 0 출력과 재개 금지, AI 폴링 0.2 s 실패 시 STOP | `motor_node.py` |
| 정지 거리 | 경로 폭 ±0.20 m 안의 반환이 1.0 m 이하면 STOP, 1.1 m 이상에서만 해제. 목표 거리 1.0 m ± 0.15 m. 정면 ±5° 안에서만 FORWARD다. 5–10°는 HOLD, 10° 초과는 `rotation_disabled` STOP. | `control.yaml` |
| 기존 시스템 | Nav2와 LiDAR, 배터리, lamp는 그대로 둔다. 기존 모터 `pinky_bringup`(pid 4559, `ros2 launch` 하위, 자동 재시작·on_exit 없음)만 일시 종료했다가 같은 명령으로 복구한다. | launch xml, `start_mate` |

## 2. 안전 기능 확인 결과

| 기능 | 결과 | 근거 |
|---|---|---|
| Offline 시험 | 71건 통과(robot_node stub 3, input poller 10, local LiDAR 사유 9, 권한 상태 19, Shadow 9, follow contract 25, session lifecycle 5). 배포 robot_node 사본으로 운영자 시작·만료·대상 불일치·상속 금지 5건 추가 통과. | 컨테이너 `/tmp/fms-dev/coverage-occl-1`, 소스 해시가 Pinky 배포본과 일치 |
| 통신 장애 STOP(실측) | relay 10 s 정지 → 약 0.2 s 안에 `communication_unavailable`, 10.0 s 유지 후 복귀. 실제 Wi-Fi 8.8 s 단절(21:58:58)에서도 같은 STOP이 나왔다. | 29 §7 |
| Target Loss STOP | dry 기록 `target_lost` 23,908건(사람 이탈 시) | `dry-t15g1-213929.jsonl` |
| 장애물 STOP | 이전 dry 기록(TRACKING 중) `local_obstacle_detected` 255건, front 0.85–0.88 m. 주행 직전 현장에서 상자로 다시 확인한다(§4 2단계). | `live-validation/dry-t5g0-023500.jsonl` |
| 해제·종료 | SIGUSR2 → `control_released`, SIGTERM → `shutdown` 경로(코드와 stub 시험). 주행 인스턴스에서 현장 재확인한다. | `robot_node.py` 263–264, 376–379 |
| 모터 경로 사전 점검(읽기 전용) | 기존 모터 4559 하나, `motor_cmd` Publisher·Subscriber 없음, odom 신선(pinky_bringup 단독 발행), `cmd_vel` Subscriber는 pinky_bringup뿐 | `motion.py check` |
| **시리얼 배타 확인** | **미확인(차단).** SerialGuard가 `sudo -n /usr/bin/fuser`를 요구하는데 Pinky에서 비밀번호가 필요하다. 이 상태로는 전용 모터가 fail-closed로 기동되지 않는다(PF-28). | |

통신 상태:
- HTTP 끊김은 공유 Wi-Fi 구간의 간헐적 정체다. 30–60 s씩 몇 분 간격으로 나타나고, 가끔 수 초간 완전히 끊긴다. 소프트웨어로 없앨 수 없으며, 발생하면 STOP이 나는 것을 확인했다.
- AI `stale_lidar`는 상시 10–15 %다(PF-27). legacy 권한에서는 1회 인가 후 이동이 평균 약 0.6 s(약 3 cm), 최장 약 3.7 s(약 18 cm)에 그칠 것으로 예상한다. 첫 시험의 목적(모터 명령 → 바퀴 → odom 확인)에는 충분하다. 안전 한도는 바꾸지 않는다.

## 3. 기록 항목

- 모터에 적용된 A의 판단: `motion-<label>/robot.jsonl`. 항목은 `intent`, `stop_reason`, `actual_command`, `armed`, `follow_state`, `odometry`, `http`, LiDAR 상태다.
- 전용 모터: `motor-health.json`(피드백 수, 신선도, 유효성), `adapter.log`.
- 운영자 조작: `operator.log`(SIGUSR1·SIGUSR2·SIGTERM 시각). 전환 기록은 `handoff.log`, `restoration-result.json`이다. `restore.json`(0600)은 출력하거나 공유하지 않는다.
- 원본 LaserScan: `raw/motion-<label>/`.
- 비교 방법:
  - 인가 1회마다 명령 시간 × 0.05와 odom 이동 거리를 비교한다.
  - 실측 이동 거리(줄자)는 사용자가 기록한다.
  - E·RO는 같은 기록으로 Offline 재계산하고, 모터 무관으로 표시한다.
- 모든 자료는 Pinky `/home/pinky/pf-experiments/live-20261206/`(재부팅 후 유지)에 두고, `pull_pinky.sh`로 AI 서버에 복사한다.

## 4. 실행 절차(승인 후)

1. **준비(무주행)**
   - lock_watch와 dry robot_node를 종료한다. 사용자가 모니터에서 대상을 잠그면 track/generation을 확인한다.
   - raw scan 기록을 시작한다.
   - `motion_run.sh adapter-on`을 실행한다. 기존 모터를 정지하고 전용 모터를 기동한 뒤, 배타 소유와 피드백을 확인한다.
   - `motion_run.sh start`로 robot_node `--enable-motion`을 실행한다(회전·Shadow 인수 거부).
2. **현장 정지 확인(권한 없음, 출력 0)**
   - 높이 15 cm 이상 상자를 정면 1.0 m 안에 둔다 → `local_obstacle_detected`.
   - 사람이 화면 밖으로 나간다 → `target_lost`.
   - 둘 다 기록으로 확인한다.
3. **주행 1회**
   - 사용자가 로봇 정면 약 1.8–2.0 m(±5° 안)에 선다.
   - 사용자가 "출발"을 요청하면 SIGUSR1을 1회 보낸다. 인가가 거부되면(그 순간 전진 후보가 아님) 2 s 안에서 최대 3회까지만 다시 보낸다.
   - 인가 후 첫 STOP에서 권한이 해제되면 자동 재인가하지 않는다. 다음 주행은 새 요청으로만 한다.
4. **종료 조건**
   - 누적 odom 전진 1.0 m 또는 인가 10회 중 먼저 도달하는 쪽에서 끝낸다.
   - 다음 경우 즉시 중단한다: 예상 밖 움직임(후진·회전), 피드백 오류, 명령 없는 이동.
5. **복구**
   - robot_node에 SIGTERM을 보낸다.
   - `adapter-restore`를 실행한다. 어댑터를 종료하고, 기존 모터를 기록된 명령으로 재기동한 뒤, odom 발행자가 pinky_bringup 하나인지와 신선도를 확인한다.
   - 복구된 기존 모터는 `start_mate`가 아니라 별도 세션에서 실행된다(12-04와 같다).

## 5. 비상 정지(독립성이 높은 순)

1. 물리 전원 스위치. 소프트웨어와 무관하므로 반드시 손이 닿는 거리에 둔다.
2. 로봇 정면 1.0 m 안으로 다리나 상자를 넣는다. Pinky 로컬 LiDAR 판단이라 Wi-Fi가 없어도 동작한다.
3. 카메라 화면에서 벗어난다(`target_lost`). AI 연결이 끊겨도 STOP이다.
4. 소프트웨어: `motion_run.sh release`(SIGUSR2), `stop`(SIGTERM). ssh가 필요하므로 Wi-Fi가 끊기면 쓸 수 없다. 이 경우에는 위 1–3을 사용한다.

자동 정지:
- AI 폴링 실패 0.2 s, 명령 lease 300 ms, 피드백 만료 300 ms.
- robot_node가 종료되면 lease가 만료되어 0 출력한다.
- 어댑터 자체가 멈추면 소프트웨어 Watchdog도 멈추므로 1번(전원)이 필요하다.

## 6. 승인 필요 항목

1. Pinky 시리얼 배타 확인 권한(PF-28). 사용자가 직접 읽기 전용 항목을 추가하거나 다른 방법을 정한다. 우회는 하지 않는다. 시험 후 제거할 수 있다.
   (임시 sudoers 설정 명령은 저장소에 포함하지 않는다. 읽기 전용 `fuser /dev/ttyAMA4` 조회 권한이며 시험 후 제거 대상이다.)
   인수를 `/dev/ttyAMA4`로 고정해 `-k`(프로세스 종료) 사용을 막는다.
2. 기존 모터 `pinky_bringup` 일시 종료와 복구. Nav2와 다른 노드는 건드리지 않는다.
3. 전용 모터 어댑터 기동과 실제 모터 출력(0.05 m/s 직선, 회전 없음). 요청마다 SIGUSR1로 인가한다.

## 7. 실기 결과 (2026-12-06 22:18–22:29)

- **전환:** 22:18:20 기존 모터 4559를 SIGTERM으로 종료했다. 22:18:27 전용 모터 36001이 초기화됐다(시리얼 단독 소유, 피드백 유효, odom 발행). LiDAR와 Nav2는 그대로였다. sudoers는 `fuser /dev/ttyAMA4` NOPASSWD 항목이 두 번 등록돼 있었다(나머지 sudo는 비밀번호 필요).
- **출발 전 상태:** A의 6° 규칙이 전방 왼쪽 +14~20° 무반환 구간 때문에 `local_path_unobserved`였다(5초에 144/185). 사용자가 측면에 상자를 세워 공백을 없앴다(최대 4.3°). 출발 전 현장 정지 확인(상자, 화면 이탈)은 사용자 요청으로 생략했다.
- **1회차(22:27:27, 바퀴를 띄운 상태):** 출발 신호 1회는 그 순간의 `communication_unavailable`로 거부됐다(`Arm rejected`). 모터 출력은 0이었다.
- **2회차(22:28:41.925, 로컬 해제 타이머 7 s):**
  - 41.927 승인, 0.05 m/s 명령 발행. 42.091 `camera_stale_or_invalid`로 해제(구동 0.164 s).
  - odom 속도 최대 0.0476 m/s(전진, +x), 42.49 바퀴 정지, 누적 7.6 mm.
  - 이후 7 s 동안 명령은 0이었고, 자동 재출발은 없었다.
  - **AI 판단 → 모터 명령 → 바퀴 → odom 연결을 확인했다.**
- **종료:** 22:29:08 무렵 Pinky 전원이 차단돼 재부팅됐다(정상 종료 기록 없음). 마지막 기록은 해제 상태, 명령 0이었다. 모터 노드와 기존 bringup은 실행되지 않은 상태다. 기존 모터 복구는 사용자가 `~/mate1/start.sh`로 bringup을 다시 실행할 때 이뤄진다.
- **미수행:** L2–L4(바퀴를 띄운 상태의 통신 장애, 프로세스 정지·종료, 모터 노드 종료)와 바닥 직선 시험. 정책 재검토로 전환했다([32](32_follow_policy_review.md)).
- **정리 필요:** 사용자가 sudoers 항목 2건을 제거해야 한다.
