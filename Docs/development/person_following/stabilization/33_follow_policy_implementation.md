# 33. E 제어 경로·transient_pause·Shadow F 구현과 모터 정지 경로(P0) 검토 (2026-12-06)

승인 범위:
- robot_node E 경로 선택 옵션, `transient_pause` 정책, Shadow F의 로컬 구현과 Shadow·Mock 검증
- P0: motor_node 비정상 종료 시 바퀴 정지 경로 검토

실제 모터 출력과 E의 실기 활성화는 하지 않았다. 기본값(A, legacy), 0.05 m/s, 정지 1.0 m·재개 1.1 m, 300 ms 명령 만료, 카메라·스캔 만료 기준은 바꾸지 않았다.

## 1. 구현 (unified-ai `d43fc55`, 로컬 커밋, push 없음)

| 파일 | 변경 |
|---|---|
| `robot_control/robot_node.py` | `--control-path A\|E`를 추가했다(기본 A). E는 `vision_following_intent`와 occlusion-aware 경로 규칙을 쓴다. E와 `--shadow`를 함께 주면 parser error다. 권한 판단에 관측 식별자(서명된 카메라 촬영 시각)를 넘긴다. 로그에 `control_path`를 남긴다. `transient_pause` armed 중 폴링이 실패하면 운영자 요청을 "정보 없음"으로 처리한다(아래 §1.2). |
| `robot_control/controller.py` | path 규칙은 `path_motion=True`를 명시할 때만 모터 출력에 쓸 수 있다. robot_node는 `--control-path E`일 때만 이 값을 준다. RO 회전 후보는 계속 Shadow 전용이다. |
| `robot_control/follow_state.py` | `TRANSIENT_PAUSE`를 `POLICIES`(robot_node 선택지)에 추가했다. 기본값은 legacy다. 재개는 tick 수가 아니라 서로 다른 관측 수로 센다. |
| `robot_control/shadow.py` | 권한 F = E 후보 + `transient_pause`를 추가했다. A·D·E는 그대로다. |
| `experiments/.../policy_replay.py` | 기록마다 관측 식별자(`timestamp_ns − capture_to_decision_ms`)를 넘긴다. 독립 검사기에 관측 수 검사를 추가했다. 사유별 해제 지연 최대값을 집계한다. |
| `robot_control/README.md` | 선택 옵션과 정책 조건을 기록했다. |

### 1.1 `transient_pause` 규칙

| 조건 | 동작 |
|---|---|
| 통신 실패, 명령 만료, 카메라 만료(`TRANSIENT_FAULTS`) | 같은 tick에 속도 0으로 바꾸고 PAUSE로 들어간다. 권한은 유지한다. |
| 첫 일시 오류부터 1 s 초과 | `transient_timeout`로 해제한다. |
| 재개 | 서로 다른 새 카메라 관측 3회가 연속으로 필요하다. 각 관측에서 같은 대상 ID·Lock Generation, 전방 ≥ 1.1 m, 모든 검사 통과를 만족해야 한다. 같은 프레임을 여러 tick에서 다시 판단하거나 식별자가 없으면 세지 않는다. 전방이 짧거나 일시 오류가 다시 오면 처음부터 다시 센다. |
| 복귀 후 방위 일시정지(`hold`, `rotation_disabled`) | 같은 증거(새 관측 3회, 같은 대상, 전방 ≥ 1.1 m)가 쌓이면 PAUSE를 끝내고 기존 `pause_hold`의 HOLD로 넘긴다. 10 s 제한은 단절 시작부터 센다. |
| 단절 중 알 수 없는 대상(`(None, None)`) | 변경으로도, 동일성의 근거로도 쓰지 않는다. 알려진 다른 대상은 즉시 해제한다. |
| 대상 상실·변경, 장애물, 관측 불가 경로, 로컬 스캔·TF·odom 장애, AI LiDAR 사유, 세션 중지, 운영자 정지 | 즉시 해제한다. 해제 뒤에는 새 시작 신호(SIGUSR1)가 있어야 움직인다. |

방위 일시정지 전환은 재생에서 발견한 불필요 해제 때문에 추가했다(§2). 단절 직후 대상이 정면을 벗어나 있으면, 데이터가 정상으로 돌아와도 1 s 창이 끝나 해제되던 경우다.

### 1.2 단절 중 운영자 요청

robot_node는 폴링이 실패하면(`sample[0] is None`) 운영자 요청이 없다는 이유로 `operator_control_unavailable` 해제를 했다. 이 때문에 PAUSE가 실제 노드에서는 동작하지 않았다. Shadow는 운영자 요청을 처리하지 않아 이 차이가 드러나지 않았고, Stub 시험에서 발견했다.

수정 내용(`transient_pause` armed 중일 때만):
- 폴링 실패 응답은 시작도 정지도 아닌 "정보 없음"으로 본다.
- 복귀한 첫 정상 응답의 요청은 같은 tick의 권한 판단보다 먼저 적용된다. 정지 요청이면 해제한다.
- 따라서 단절 중 내린 운영자 정지 뒤에는 움직임이 없다(Stub `e_stop_gap`).
- 다른 정책과 비 armed 상태의 동작은 그대로다.

## 2. 기존 로그 재생 (Shadow 판단 재사용, 운영자 모델: 이동 후보에서 즉시 재승인)

결과 파일: 컨테이너 `/tmp/fms-dev/coverage-occl-1/results/policy_replay_v2/`

| 파일 | SHA-256 |
|---|---|
| `t5g0.json` | `24296f88…3cec` |
| `t15g1.json` | `2e2419bf…28eb` |

이전 결과(32 §2)는 tick 수 기준이었다.

**t5g0** (448 s, 동적 추종)

| 판단 / 정책 | 재승인 | 최장 연속 권한(s) | p50/p90(s) | 불필요 해제 | 일시 오류 자동 재개 | PAUSE→HOLD 전환 | 잘못된 재개 | 위험 중 이동 | 이동(s) |
|---|---|---|---|---|---|---|---|---|---|
| A legacy(배포) | 410 | 0.72 | 0.09 / 0.29 | 112 | 0 | 0 | 0 | 0 | 52.0 |
| E legacy | 81 | 26.8 | 0.77 / 4.5 | 37 | 0 | 0 | 0 | 0 | 185.1 |
| E pause_hold | 72 | 26.8 | 1.34 / 5.4 | 46 | 0 | 0 | 0 | 0 | 185.1 |
| E + PAUSE 0.5 s | 30 | 90.2 | 2.35 / 27.3 | 0 | 21 | 9 | 0 | 0 | 181.8 |
| **E + transient_pause(1 s, 관측 3)** | **26** | **155.3** | 2.35 / 7.7 | **0** | **24** | **9** | **0** | **0** | 181.7 |
| E + PAUSE 2 s | 26 | 155.3 | 2.35 / 7.7 | 0 | 24 | 9 | 0 | 0 | 181.7 |
| E + PAUSE 1 s, 관측 1 | 26 | 155.3 | 2.35 / 7.7 | 0 | 37 | 13 | 0 | 0 | 185.1 |
| E + PAUSE 1 s, 관측 10 | 30 | 101.0 | 2.24 / 26.4 | 0 | 14 | 10 | 0 | 0 | 173.9 |

**t15g1** (2,312 s, 정지·이탈 위주)

| 판단 / 정책 | 재승인 | 최장(s) | 불필요 해제 | 일시 오류 자동 재개 | 잘못된 재개 | 위험 중 이동 | 1 s 초과 단절 해제 지연 최대 |
|---|---|---|---|---|---|---|---|
| A legacy | 109 | 3.78 | 106 | 0 | 0 | 0 | 즉시 |
| E legacy | 20 | 17.8 | 16 | 0 | 0 | 0 | 즉시 |
| **E + transient_pause** | **8** | **32.8** | **0** | **10** | **0** | **0** | **1.045 s** |
| E + PAUSE 2 s | 7 | 33.8 | 0 | 11 | 0 | 0 | 2.055 s |

해석:
- **관측 수 기준과 HOLD 전환**
  - t5g0 재승인은 31(이전 tick 기준) → 26으로 줄었다. 최장 연속 권한은 94.5 → 155.3 s다.
  - 이전의 `transient_timeout` 5–6건은 모두 위 방위 일시정지 사례였고, 지금은 0건이다.
- **남은 해제(t5g0)는 모두 필요한 해제다.** `local_path_unobserved` 19, `target_lost` 4, `local_obstacle_detected` 3.
- **t15g1의 `transient_timeout` 5건**은 실제 1 s를 넘는 단절이다. 1.045 s 안에 해제됐고, 이후 자동 재개는 0건이다.
- **독립 검사기 결과는 모든 정책에서 0건이다.** 검사 항목은 대상 변경, 창 초과, 경로 1.1 m 미만, 새 관측 3회 미만, 비일시 사유 중 재개, 위험 중 이동이다.
- **1 s와 2 s의 차이는 t5g0에서 0건, t15g1에서 1건이다.** 데이터 없는 정지 시간이 2배가 되므로 1 s를 유지한다.
- **관측 1회는 재개가 빠르다.** 그러나 같은 증거가 한 프레임뿐이므로 채택하지 않는다.
- **한계:** 재생은 기록된 E 판단에 권한만 다시 적용한다. 운영자 정지와 robot_node 폴링 처리는 재생에 없고 Stub에서만 검증했다. 장애물 실물 시험은 없다.

## 3. Mock·Stub 시험

컨테이너 `/tmp/fms-dev/coverage-occl-1`, `/usr/bin/python -B`, ROS·로봇·모터 없음.

| 묶음 | 결과 |
|---|---|
| robot_control 전체(디렉터리 PYTHONPATH 포함) | 77건 통과 |
| control_interface 전체 | 55건 통과(5 skip, 기존) |
| `test_follow_state` | 28건. transient 시험 9건 포함: 3관측 재개, 반복·누락 관측 불인정, 전방 1.1 m, 1 s 초과 해제와 재개 없음, 해제 사유, 알 수 없는 대상, 운영자 정지, 방위 일시정지 전환·전환 불가 사례, 무작위 무허가 재개 |
| `test_robot_node_stub` | 6건, 3회 반복 통과 |
| `test_shadow` | F 상태 검사를 포함해 통과 |

robot_node Stub 시나리오(실제 robot_node 프로세스, loopback 가짜 API, ROS 대역):

| 시나리오 | 결과 |
|---|---|
| E + transient_pause: AI LiDAR는 STOP, vision intent는 FORWARD | 이동했다. AI LiDAR가 E를 막지 않는다. |
| 0.4 s 503 단절 | PAUSE·속도 0이 되었고, 새 관측으로 자동 재개했다. |
| 1.5 s 단절 | 1.02 s에 해제됐고, 복귀 후 이동 0이었다. |
| 단절 중 운영자 정지(sequence 2) | 복귀한 첫 응답에서 `control_released`, 이동 0이었다. |
| `--control-path E --shadow` | 거부됐다. |
| dry run Shadow 0.5 s 단절 | A·D·E는 FAULT로 해제됐다. F는 PAUSE(armed, 속도 0)였다. |

## 4. P0: 모터 정지 경로

### 4.1 실제 Dynamixel 확인 (읽기 전용)

방법:
- 시점: 2026-12-06 23:06 KST
- 사전 확인: `fuser`로 `/dev/ttyAMA4` 소유자가 없음을 확인했다.
- 실행: ping과 read 명령만 보냈다. write, reboot, factory reset은 보내지 않았다.

| 항목 | ID 1(왼쪽) | ID 2(오른쪽) |
|---|---|---|
| Model Number(0) | 1200 (XL330-M288-T) | 1200 |
| Firmware(6) | 53 | 53 |
| Baud(8) / Protocol(13) | 3(1 Mbps) / 2 | 같음 |
| Operating Mode(11) | 1(속도) | 1 |
| **Bus Watchdog(98)** | **0(비활성)** | **0** |
| Torque Enable(64) | 0 | 0 |
| Goal Velocity(104) | 445 | 445 |
| Velocity Limit(44) | 445 | 445 |
| Shutdown(63) | 53(과부하·전기충격·과열·전압) | 53 |
| Hardware Error(70) | 0 | 0 |
| Return Delay(9) | 250 | 250 |

ROBOTIS e-Manual(XL330-M288) 확인 내용:
- **Bus Watchdog 사양:** 98번, RAM, 1–127, 단위 20 ms, 0은 비활성과 오류 해제다.
- **트립 동작:** 모든 Instruction Packet이 통신으로 간주된다. 간격이 설정값을 넘으면 모터가 정지하고 98번이 −1이 된다. 이후 Goal Velocity 쓰기는 Data Range Error로 거부된다. 98번에 0을 써야 해제된다. Torque ON일 때만 동작한다.
- **매뉴얼에 없는 내용:**
  - 펌웨어 요구 버전
  - 트립 후 토크 유지 여부
  - Reboot 명령이 RAM 값(Goal Velocity, Bus Watchdog)을 초기화하는지
- 주소 98을 오류 없이 읽은 것은 레지스터가 있다는 근거다. 그러나 동작 확인은 아니다. 동작은 §5 시험에서 확인해야 한다.

추가 발견: **Goal Velocity 445**
- 전원을 다시 켠 뒤 Goal Velocity가 속도 상한값 445(약 102 rpm)로 읽혔다. 매뉴얼에는 초기값이 "-"로 되어 있다.
- vendor `initialize_motors()`의 순서는 다음과 같다.
  1. 모터마다 reboot, 속도 모드, 가속, **토크 ON**
  2. 1 s 대기
  3. 그 뒤에야 `set_double_rpm(0, 0)`을 보낸다.
- reboot 뒤 Goal Velocity가 445로 남는다면, 기동 직후 최대 1 s 동안 바퀴가 최대 속도로 돌 수 있다.
- 지금까지 기동 중 회전 보고는 없다. reboot가 0으로 되돌리는지는 확인되지 않았다.
- 바퀴를 띄운 시험에서 토크 ON 직전 값을 읽어 확인해야 한다. 전용 motor_node가 토크 ON 전에 Goal Velocity 0을 쓰도록 하는 것이 수정 후보다(vendor 코드 무수정, 전용 드라이버 래퍼에서).

### 4.2 종료 방식별 현재 동작 (코드 확인, 실기 미시험 항목 표시)

vendor 노드는 30 Hz(33 ms) 타이머로 피드백 Bulk Read를 보낸다. 이것도 Instruction Packet이므로 motor_node가 살아 있는 동안 Watchdog을 계속 갱신한다.

| 대상 | 종료 방식 | 현재 동작 | 정지 보장 | Bus Watchdog 설정 시 |
|---|---|---|---|---|
| robot_node | 정상·SIGTERM | 해제 후 0 명령을 발행한다. motor_node 300 ms lease도 있다. | 예 | 변화 없음 |
| robot_node | SIGKILL, 응답 정지, DDS 단절 | 0 발행이 없다. motor_node 5 ms 타이머가 lease 300 ms 만료 시 0을 쓴다. | 예, ≤ 약 0.3 s. 실기 L3는 미시험이다. 실기에서는 STOP 신호 후 약 0.4 s 안에 0을 확인했다(31 §7). | 변화 없음. motor_node가 계속 패킷을 보내므로 트립하지 않는 것이 맞다. |
| motor_node | 정상·SIGINT·SIGTERM | 플래그를 세우고 루프가 0.1 s 안에 끝난다. 이어서 `terminate()`가 0 rpm, 0.1 s 대기, 토크 OFF, 포트 닫기를 수행한다. | 예. 단, 직렬 쓰기가 성공해야 한다. | 같음 |
| motor_node | **SIGKILL** | 정리 코드가 실행되지 않는다. 마지막 Goal Velocity와 토크 ON이 유지된다. | **아니오.** 물리 전원 차단만 남는다. | 마지막 패킷 후 설정 시간 안에 정지한다. |
| motor_node | **응답 정지**(교착, SIGSTOP, GIL 정지) | 타이머가 돌지 않아 0을 쓰지 못한다. SIGTERM도 처리되지 않을 수 있다. | **아니오** | 정지한다. 패킷이 끊기기 때문이다. |
| motor_node | **직렬 통신 장애**(배선, UART 오류) | `stop()`이 0 쓰기를 재시도하지만 모터에 도달하지 못한다. | **아니오** | 정지한다. 모터 쪽 타이머로 동작하기 때문이다. |
| motor_node | 피드백 읽기 실패(통신은 됨) | `feedback_fault`가 되어 0을 쓰고, 이후 비영점 명령을 거부한다. | 예 | 같음 |
| 전원 | 모터 전원 차단 | 정지한다. | 예 | 같음 |

결론: 남은 정지 공백은 motor_node SIGKILL·응답 정지·직렬 장애의 세 경우다. 소프트웨어 Watchdog으로는 막을 수 없다. 모터 내부 Bus Watchdog만이 프로세스와 무관하게 동작한다.

### 4.3 적용안 (승인 대상, 미구현)

전용 motor_node의 드라이버 래퍼(`ObservedDriver`)에만 적용한다. vendor 패키지와 기존 `pinky_bringup`은 바꾸지 않는다.

1. **기동 순서:**
   1. 각 모터에 98번 = 0을 써서 이전 트립을 해제한다.
   2. Goal Velocity를 0으로 쓴다.
   3. vendor 초기화를 수행한다. 이때 토크 ON 전에 Goal Velocity 0을 쓰도록 `initialize_motors`를 래핑한다.
   4. 0 rpm을 쓴다.
   5. 98번 = N을 쓴다.
   6. 두 모터에서 N을 다시 읽어 확인한다. 하나라도 다르면 fail-closed로 기동을 거부한다.
2. **N 후보는 5(100 ms)다.**
   - 피드백 주기 33 ms의 3배다.
   - 0.05 m/s로 100 ms 동안 5 mm 이동한다.
   - 바퀴를 띄운 시험에서 피드백 간격 최대값을 측정한다. N×20 ms가 최대 간격의 3배보다 작으면 10(200 ms)으로 올린다.
3. **트립 감지:**
   - 속도 쓰기는 응답이 없는 Sync Write라 거부를 알 수 없다.
   - 98번을 10 Hz로 읽는다(Bulk Read에 포함하거나 별도 read).
   - −1이면 `feedback_fault`와 같게 처리한다. 즉 비영점 명령을 거부하고 health에 기록한다.
   - 자동 해제(0 쓰기)는 하지 않는다. 재개하려면 motor_node를 다시 기동해야 한다(운영자 절차).
4. **정상 종료:** 기존 `terminate()`(0 rpm, 토크 OFF)를 유지한다. 98번은 RAM이라 전원을 끄면 0으로 돌아간다.
5. **robot_node는 변경하지 않는다.** motor_node가 살아 있으면 300 ms lease가 정지를 담당한다.

## 5. 남은 순서와 시험 계획

### 5.1 F 기반 5분 Shadow (무주행)

- Pinky 스택을 복구하고 unified-ai `d43fc55` 패키지를 배포한다.
- dry run은 `--shadow`(기본 A, legacy)로 돌린다. E와 F는 Shadow에만 기록된다.
- 사람 추종 5분을 기록한다.
- 기록 지표: F의 재승인 횟수, 최장 연속 권한, PAUSE→재개, PAUSE→HOLD, `transient_timeout`, 잘못된 재개(재생기 독립 검사).

### 5.2 통신 장애와 자동 재개 (무주행 Shadow)

| 주입 | 기대 |
|---|---|
| 0.5 s | F가 PAUSE 후 재개한다. |
| 3 s, 10 s | F가 1.0–1.05 s에 해제되고, 복귀 후 재개하지 않는다. |
| 단절 중 다른 사람 잠금 | 복귀 tick에 `target_lock_mismatch`가 된다. |

운영자 정지는 Shadow가 처리하지 않으므로 Stub 결과로 대신한다. 실기 확인은 §5.4에서 한다.

### 5.3 실제 장애물 (무주행 Shadow)

- 상자를 0.9 m에 두면 F가 즉시 해제(`local_obstacle_detected`)해야 한다.
- 1.05 m에서는 PAUSE 재개가 없어야 한다(1.1 m 미만).
- 1.15 m에서만 새로 시작할 수 있다.
- 단절 중 상자를 넣은 경우, 복귀 tick에 해제돼야 한다.
- 사람의 손이나 다리는 쓰지 않는다.

### 5.4 바퀴를 띄운 모터 Watchdog 시험 (실기, 별도 승인)

전제 조건:
- 바퀴를 띄운 고정대를 쓴다.
- 접근 가능한 전원 차단 수단을 확보한다.
- 바퀴 주변에 사람이 없어야 한다.
- 기존 모터 노드를 정지하고 전용 motor_node만 실행한다. 이후 복구 절차는 31과 같다.
- §4.3 변경은 승인을 받은 뒤 구현하고 Mock 시험을 통과한 상태여야 한다.

| 단계 | 내용 | 통과 기준 |
|---|---|---|
| W0 | `--no-motion` 기동. 토크 ON 직전 Goal Velocity를 읽고 98번 되읽기를 확인한다. 피드백 간격을 60 s 기록한다. | 98 = N(두 모터), 토크 ON 직전 Goal = 0, 간격 최대 < N×20/3 ms |
| W1 | 0.05 m/s 명령 후 motor_node SIGTERM | 0.2 s 안에 정지, 토크 OFF |
| W2 | 0.05 m/s 명령 후 motor_node **SIGKILL** | N×20 ms + 여유 안에 정지. 0.5 s 뒤 읽기 전용 조회에서 98 = −1, 속도 0, 토크 상태를 기록한다. |
| W3 | 0.05 m/s 명령 후 motor_node **SIGSTOP**(응답 정지 대역) | W2와 같다. SIGCONT 뒤에도 비영점 명령이 거부되고 health에 fault가 남아야 한다. |
| W4 | 직렬 장애 | 배선을 뽑지 않는다. W3로 대신한다(모터 쪽에서는 패킷 단절로 같다). 배선 시험은 별도로 판단한다. |
| W5 | robot_node SIGKILL / SIGSTOP(motor_node는 정상) | lease 300 ms 안에 0을 쓰고, Bus Watchdog은 트립하지 않는다(98 = N 유지). |
| W6 | `transient_pause` + E, 바퀴를 띄운 상태, 통신 차단 0.5 s / 3 s | PAUSE 중 바퀴가 정지하고, 0.5 s에서는 자동 재개, 3 s에서는 1 s에 해제한다. |

기록할 것:
- 명령, 피드백 속도, odom
- motor_node·robot_node 로그와 health
- 종료 시각과 정지 시각(영상 포함)

### 5.5 0.05 m/s 실제 직선 추종 (별도 승인)

- 시점: §5.1–5.4 통과 뒤
- 장소: 비어 있는 3 m 이상 직선 통로
- 조합: `--control-path E --authority-policy transient_pause`, 회전 비활성, 0.05 m/s
- 시작: SIGUSR1 1회. 로컬 시간 제한은 기존 `motion_ops` 방식(T ≤ 10 s, 로봇 로컬 SIGUSR2)을 쓴다. 연속 추종 시간 목표를 늘리는 것은 1차 결과 뒤 판단한다.
- 대상: 사람이 1.5–2 m 앞에서 천천히 걸으며 멈춤·재출발을 반복한다.
- 장애물 확인: 상자로만 한다.
- 기록 지표: 연속 추종 시간, PAUSE·재개 횟수, 불필요 해제, 잘못된 재개, 정지 거리, odom

## 6. 잔여 위험

- 카메라 만료와 무선 지연(PF-11, PF-27)이 PAUSE의 주원인이다. PAUSE는 이를 흡수할 뿐 원인을 없애지 않는다.
- 단절 중에는 장애물 사유가 링크 실패에 가려진다. 동작은 안전 측이다(속도 0, 복귀 tick에 판단).
- 방위 일시정지 전환으로 단절 뒤 최대 10 s(단절 시작부터)까지 권한이 유지된다. 이 동안 속도는 0이다.
- motor_node SIGKILL·응답 정지·직렬 장애에서는 §4.3을 적용하고 W2–W3를 통과하기 전까지 물리 전원 차단이 유일한 수단이다.
- 기동 시 Goal Velocity 445 문제는 미확인이다(§4.1).
