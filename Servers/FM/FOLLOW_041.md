# 바구니 로봇 그래프 주행 (FollowPath) — 041 실주행 정리

> **참고용 기록:** 12-16 실주행 버전이다. 병합하지 않는다. 같은 주행 기능을 로봇 오케스트레이터(move_node)로 옮겨 다시 적용할 예정이다(043).

main `d60d840` 위에 바구니 로봇(mate2 · mate4)용 그래프 주행을 얹은 버전이다.
2026-12-16 현장 시험(ROS 도메인 14, mate2 = C1 · mate4 = C4, 상하차 작업 반복)에서 그래프 주행 · 선반 칸 도킹 · 충전 칸 출입이 동작했다.

- 켜는 법: `FM_LINK=follow`. 이 값이 없으면 로봇 링크는 main 그대로(cmd)다.

## 1. 기능

| 기능 | 파일 | 내용 |
|---|---|---|
| FollowPath 링크 | `ros_driver.py`, `dock_link.py` | 그래프 구간을 Nav2 `FollowPath`(RPP)로 보낸다. 칸 출입은 로봇 도킹 노드(`/mateN/dock`, `/mateN/cdock`)가 맡는다 |
| 모퉁이 호 | `graph_path.py`, `arc_fit.py` | 모퉁이마다 지도(1cm)로 몸이 가장 넉넉히 지나는 반지름(4~30cm)을 골라 호로 돈다. 좁은 통로 기준으로 고르고, 이웃 구간 길이까지 호를 쓸 수 있다(`long_arc`). trace `ARC` |
| 충전 칸 나오기 | `charger_out.py`, `ros_driver.py` | 곧게 나온 뒤 다음 노드가 정면(20° 안)이면 바로 그래프 주행한다(C1). 아니면 후진 호로 다음 노드를 향한다(C2 · C3 · C4) |
| 충전 칸 들어가기 | `charger_in.py` | CA 줄을 따라 V 시작점까지 간 뒤 로봇 `cdock`(라이다 V 도킹)에 넘긴다 |
| 출발 전 제자리 회전 | `ros_driver.py`, `turn_check.py` | 첫 방향이 30° 넘게 틀리면 먼저 천천히(`FM_TURN_W`) 돈다. 돈 뒤 라이다를 지도에 맞춰 보고, 8° 넘게 덜 돌았으면 AMCL 위치를 고친 다음 다시 돈다(바퀴 미끄러짐 대응) |
| 라이다 경로 감시 | `scan_follow.py`, `scan_monitor.py` | 경로 앞 장애물 · 위치 급변 · 스캔 지연이면 FollowPath를 취소해 세우고, 비면 남은 경로로 다시 보낸다. 사유는 `SCAN_PAUSE` · `SCAN_STOPPED` · `SCAN_RESUME`에 남는다 |
| 경로 끝 지남 | `scan_follow.py` | 경로 끝을 3cm 넘게 지나고 14cm 안이면 도착으로 본다(`PATH_END_OVERSHOOT`). 경로 추적 대기가 8초 넘으면 실패로 넘긴다 |
| 칸 옆 대기 | `manager.py` | 같은 줄 옆 칸에 다른 로봇이 들어가 있으면 그 로봇이 나갈 때까지 접근 노드에 들어가지 않는다(통로 교착 방지) |
| 라이다 정지 교착 풀기 | `manager.py` | A가 장애물로 서 있고 B가 A 때문에 5초 넘게 기다리면, A가 아직 안 간 앞 노드 예약을 B에게 양보한다. A는 다시 잡을 수 있을 때 출발한다. trace `SCAN_DEADLOCK` · `SCAN_REHOLD` |
| 오래 선 로봇 알림 | `manager.py` | 라이다 정지가 60초 넘으면 관리자 화면에 ALERT를 한 번 띄운다. trace `SCAN_LONG` |
| 순서 대기 줄이기 | `manager.py` | 계획(MAPF) 순서상 먼저인 로봇이 칸에서 일하는 중이고, 내 남은 길이 그 로봇이 나올 길과 겹치지 않으면 기다리지 않는다. trace `ORDER_SKIP` |
| 제자리 회전 못 하는 출발 | `navgraph.py`, `mapf.py` | 회전 못 하는 로봇(`FM_NO_ROTATE`)은 지도상 돌 수 없는 자리에서 30° 넘게 꺾이는 첫 간선으로 출발하지 않는다 |
| 충전 칸 출입 중 위치 끊김 | `ros_driver.py` | 위치(MP)가 0.8초 넘게 안 오면 세우고 기다린다. 8초 넘으면 실패로 처리한다. trace `POSE_STALE` · `POSE_BACK` |
| 관리자 화면 | `GUI/common/js/admin.js` | 작업 카드에 라이다 대기 사유를 보여 준다 |

## 2. main(cmd) 모드에도 영향 있는 것

아래 규칙은 `FM_LINK`와 관계없이 적용된다. 필요하면 끌 수 있다.

| 규칙 | 끄는 값 |
|---|---|
| 회전 못 하는 로봇의 모퉁이 처리(창고 밖 포함) | `FM_CORNER_PASS=area` |
| 칸 옆 대기 | `FM_SLOT_NEIGHBOR_WAIT=0` |
| 순서 대기 줄이기 | `FM_ORDER_SKIP_PARKED=0` |
| 출발 회전 지도 검사 | `FM_START_TURN_DEG=180` |

## 3. 주요 설정값

| 값 | 기본 | 뜻 |
|---|---|---|
| `FM_SCAN_GUARD` | 0 (현장 실행 1) | 라이다 경로 감시 |
| `FM_SCAN_TIMEOUT` | 0.40 | 스캔이 이만큼(초) 늦으면 정지. CPU가 바쁜 로봇은 0.6 |
| `FM_TURN_W` | 0.2 | 출발 전 제자리 회전 속도(rad/s). 현장 0.3 |
| `FM_TURN_FIRST_DEG` | 30 | 이보다 크게 틀리면 먼저 돈다 |
| `FM_TURN_CHECK` | 1 | 돈 뒤 라이다로 방향 확인 |
| `FM_ARC_FIT` · `FM_LONG_ARC` | 1 · 1 | 모퉁이별 반지름 고르기 · 긴 호 |
| `FM_EXIT_FWD_DEG` | 20 | 충전 칸에서 바로 그래프로 나가는 각도 한계 |
| `FM_PATH_END_TOL` · `FM_TRACK_GIVEUP_S` | 0.14 · 8 | 경로 끝 지남 허용 · 경로 추적 포기 시간 |
| `FM_SCAN_DEADLOCK_S` · `FM_SCAN_ALERT_S` | 5 · 60 | 교착 양보 · 알림 |
| `FM_POSE_STALE_S` · `FM_POSE_LOST_FAIL_S` | 0.8 · 8 | 충전 칸 출입 중 위치 끊김 |

현장에서 쓴 전체 값(관제 PC, `RUN_MODE=local`):

```bash
ROS_DOMAIN_ID=14 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET RUN_MODE=local \
FM_LINK=follow FM_NAV=follow FM_SCAN_GUARD=1 FM_PLANNER=mapf FM_HOME_ANY=0 FM_MA_START=0 FM_RETRY_MAX=1 \
FM_CHARGER_DOCK=lidar FM_REV_CONTROLLER=FollowPathReverse FM_REV_GOAL_CHECKER=reverse_goal_checker FM_ROBOT_TF=none \
FM_SCAN_TIMEOUT=0.6 FM_TURN_W=0.3 \
bash Servers/FM/fms.sh 2:C1 4:C4
```

## 4. 로봇 쪽 조건 (이 브랜치에는 로봇 코드 변경 없음)

- **Nav2**
  - `FollowPath`: RPP, `use_rotate_to_heading: false`, `allow_reversing: false`, `use_collision_detection: true`.
  - `FollowPathReverse`: RPP, `allow_reversing: true`.
  - `reverse_goal_checker`.
- **도킹 노드 두 개**
  - `dock_node --target bay --remote --corridor 35 --bays bays_mate2.yaml`
  - `dock_node --target park --remote --topic cdock --pick-lat 9 --idle-skip --start-wait 2 --d-stop 20.2 --lat-bias 0.6 --yaw-bias -1.4 --scan-timeout 0.8`
  - 충전 칸 도킹 옵션(`--topic` 등)은 12-14 이후 `farmmate_mission`에 있다. **mate4 설치본(12-10 빌드)은 이 옵션이 없어 cdock이 바로 죽는다.** 다시 빌드해야 한다.
- **도킹 노드 CPU**
  - numpy/scipy의 OpenBLAS가 쉬는 동안에도 스레드를 돌려 CPU 2~3개를 쓴다. 그러면 라이다 · AMCL이 밀려 관제가 멈칫하거나 도킹 중 `/scan 끊김`이 난다.
  - 도킹 노드를 켤 때 `OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1`을 주면 된다.

## 5. 현장에서 남은 것

- **mate4 출발 회전**
  - R6(충전소 앞)에서 제자리 회전이 가끔 30° 넘게 덜 돈다. 바퀴 오도메트리만 쓰기 때문이다.
  - 라이다 방향 확인이 잡아 고치지만, 바닥 상태를 확인해야 한다.
- **C3 · C4 출발**
  - 지도상 제자리 회전이나 전진 호로는 그래프에 합류할 수 없다. 그래서 후진 호가 필요하다.
  - C1만 직진으로 바로 합류한다.
- **도킹 속도**
  - 로봇 도킹 노드 안에 고정값으로 있다. 마지막 진입 1.5cm/s, 칸 도킹 한 번에 24~26초.
  - 관제에서는 바꿀 수 없다.
- **현장에서 아직 안 본 것** (12-16 마지막 실주행 뒤에 넣음)
  - 칸 옆 대기는 한 번 동작을 확인했다.
  - 라이다 정지 교착 풀기, 60초 알림, 순서 대기 줄이기, 충전 칸 출입 중 위치 끊김 정지는 아직 현장에서 보지 못했다.
- **도킹 노드 재시도 판정**
  - 재시도 때 이미 목표에 있어 0.1초 만에 끝나면 관제가 '요청을 안 받음'으로 본다(12-16 15:38 한 번).
