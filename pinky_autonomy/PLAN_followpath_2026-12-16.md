# 043 기획: 041 그래프 주행을 로봇 오케스트레이터(move_node)에 다시 넣기

작성 2026-12-16 · won5 + Claude. 구현 전에 확인받을 계획이다. 맨 아래 진행 기록은 작업하는 사람(AI)이 계속 이어 적는다.
이 문서는 작업 브랜치 `feat/orchestrator-followpath`(`feat/vision_avoid`에서 땀)의 `Hardware/Mate/pinky_autonomy/`에 두고 구현과 함께 올린다.

## 1. 목표

- 041은 **관제가 로봇에 직접** 주행 명령을 보냈다.
  - 관제가 호 경로를 만들어 Nav2 `FollowPath`로 보냈다.
  - 충전 칸 출입도 관제가 `cmd_vel`로 직접 움직였다.
- 043은 git 최신판처럼 바꾼다.
  - **관제는 노드 id만 보낸다** (`/mateN/move_cmd`, MoveCommand: MOVE · DOCK_IN · DOCK_OUT · STOP).
  - **로봇의 오케스트레이터(move_node)가 그 노드들로 그래프 주행**을 하고, 결과만 보낸다 (`/mateN/move_status`).
- 041에서 실주행으로 확인한 주행 품질을 로봇 쪽으로 옮긴다.
  - 모퉁이 호, 출발 전 회전과 라이다 방향 확인, 충전 칸 C1 직진 출발, 경로 끝 처리
- 041의 교통 규칙은 관제 쪽에 둔다.

## 2. 기준

| 쪽 | 기준 | 비고 |
|---|---|---|
| 로봇 | **`origin/feat/vision_avoid` `018bbdc`** (12-16 14:33, jiu: 라이다 정지 → 비전 비켜 가기, won5 비전 모듈)의 `Hardware/Mate/pinky_autonomy/operator/` | 오케스트레이터 연동이 늘어나 이 브랜치에서 작업하기로 함 (12-16 사용자). `move_node.py` · `move_core.py` · `orch_core.py` · `orchestrator.py` · `scan_monitor.py` · `move_config.yaml`. `farmmate_mission/core/`는 `sync.sh`가 만드는 복사본이라 원본(operator · dock)만 고친다 |
| 관제 | 같은 브랜치의 `Servers/FM` (main `d60d840`과 같음) | `FM_LINK=cmd` (move_cmd 링크) 그대로 |
| 041 | 브랜치 `review/followpath-graph-041` (`a378707`)의 `Servers/FM` | 옮길 기능의 출처 (12-16 실주행판, 참고용) |

**작업 장소**
- 브랜치 `feat/orchestrator-followpath` (`feat/vision_avoid` `018bbdc`에서 땀).
- `1216_jiu_testbranch`(`d52bc70`)는 vision_avoid 위에 사람 추종(person following v1~v3)과 추종 상태(`follow_cmd`, `FollowMode`)를 더한 브랜치다. 그 부분은 043 범위 밖이므로 가져오지 않는다. 나중에 두 브랜치가 합쳐질 때 `move_core` · `move_node`가 겹치므로, 추종 코드가 있는 자리는 피해서 고친다.
- `fms_repo_2`와 `branches/`는 건드리지 않는다.

## 3. 이미 feat/vision_avoid에 있는 것 (다시 만들지 않음)

- MOVE의 Nav2 주행: `NavSeg`, `NavigateThroughPoses`로 경유 노드를 묶는다.
- 라이다 정지 · 재개와 비전 비켜 가기 (`obstacle_stop` · `obstacle_avoid`, 기본 꺼짐, 실물 미시험)
  - 감시기 `scan_monitor.py`는 won5 026 · 041 계열을 수정 없이 복사한 것이다.
  - 비켜 가기는 비전 노드 `path_follow_onboard.py --lidar-guard --avoid-planner`가 맡고, 끝나면 Nav2 목표를 다시 보낸다.
- 충전 칸 들어가기: CA 정렬 → 줄 따라 V 시작점 → `cdock` (`charger_mode: lidar`)
  - 041의 `charger_in.py`와 같은 순서다.
- 충전 칸 나오기: 접근 노드까지 곧게 (`DriveSeg`)
- 선반 칸 도킹 · 나오기: dock 노드 (`bay_undock`, `undock_face`)

## 4. 옮길 것 (041 → 로봇 오케스트레이터)

| # | 041 기능 | 041 파일 | 로봇 쪽 자리 | 방법 |
|---|---|---|---|---|
| R1 | **FollowPath 그래프 주행** (노드 사이 직선 + 모퉁이 호, 경유 노드에서 안 섬) | `ros_driver._follow_path`, `graph_path.dense_path` | `orch_core`에 새 구간 `PathSeg` (kind `path`). `RosIO`에 `follow_path_send` 추가 (`FollowPath` 액션, controller `FollowPath`) | `move_core.plan()`이 이어진 MOVE 노드들을 `nav` 묶음 대신 `path` 한 구간으로 만든다. 설정 `drive_mode: path` (기본 `nav` = 지금 그대로) |
| R2 | **모퉁이별 반지름** (지도 1cm로 몸 여유가 가장 큰 4~30cm, 긴 호) | `arc_fit.py`, `footprint.py` | `operator/arc_fit.py` · `footprint.py` 복사 | 로봇이 `move_config`의 `map`으로 계산한다. scipy 필요 (로봇 확인) |
| R3 | **출발 전 제자리 회전** (30° 넘게 틀리면 먼저 천천히 돎, 지도로 돌 자리 확인) | `ros_driver._turn_first*`, `charger_out.sweep_ok` | `PathSeg` 앞 단계 (phase `turn`) | 기존 `AlignSeg.sweep`와 겹친다. 하나로 정리 |
| R4 | **돈 뒤 라이다 방향 확인** (8° 넘게 덜 돌았으면 AMCL `initialpose` 고치고 다시 돎) | `turn_check.py` | `operator/turn_check.py` + `PathSeg` phase `check` · `amcl` | 로봇에서 `/scan`과 지도를 바로 읽어 통신 지연이 없다 |
| R5 | **경로 끝 지남 = 도착** (3cm 넘게 지나고 14cm 안) · 추적 포기 8초 | `scan_follow._past_end` | `PathSeg.tick` | |
| R6 | **라이다 정지 · 재개 · 비켜 가기를 FollowPath에도** | `scan_follow.py` | `PathSeg`가 `NavSeg`의 `obstacle` · `avoid` 처리를 같이 씀 (취소 → 비면 남은 경로로 다시 보냄, 비켜 가기 `VisionSeg` 뒤에도 남은 경로로) | 남은 경로 = 지금 위치 이후의 dense 경로. 감시기에 넘기는 경로를 Nav2 `/plan` 대신 우리 dense 경로로 주면 더 정확하다 |
| R7 | **충전 칸 직진 출발** (C1: 다음 노드가 정면 20° 안이면 돌지 않고 그대로) | `charger_out.forward_ok` | DOCK_OUT 뒤 첫 MOVE의 `PathSeg` | 지금 위치(CA)에서 다음 노드 방향이 20° 안이면 회전을 건너뛴다 |
| R8 | **C2 · C3 · C4 후진 호 출발** | `charger_out.plan_exit`, `FollowPathReverse` | 첫 MOVE 앞에 `PathSeg(reverse)` | 지도상 이것만 들어간다(041 계산). Nav2 `FollowPathReverse` · `reverse_goal_checker` 필요 |
| R9 | **도킹 노드 CPU 줄이기** | (039 `dock_only.launch.py`) | `farmmate_mission/launch/mission.launch.py` | `OPENBLAS_NUM_THREADS=1` · `OMP_NUM_THREADS=1` |

## 5. 관제에 둘 것 (041 → `Servers/FM`, cmd 링크)

| # | 041 기능 | 파일 | 비고 |
|---|---|---|---|
| F1 | 칸 옆 대기 | `manager._aisle_wait` | 링크와 무관 |
| F2 | 순서 대기 줄이기 | `manager._order_skip` | 링크와 무관 |
| F3 | 회전 못 하는 자리에서 꺾이는 첫 간선 금지 | `navgraph.start_turn_ok`, `mapf` | 링크와 무관 |
| F4 | **모퉁이에서 MOVE를 끝내지 않기** (`CORNER_PASS`: 다음 노드까지 이어 보내거나 모퉁이 앞에서 대기) | `manager._stop_corner` | 로봇이 모퉁이에서 호를 그리려면 그 **다음 노드**를 알아야 한다. MOVE 끝 노드가 모퉁이면 로봇이 거기 서서 돌게 된다 |
| F5 | 라이다 정지 교착 풀기 · 60초 알림 | `manager._scan_deadlock`, `_scan_alert` | 로봇이 '장애물로 서 있음'을 관제에 알려야 한다. MoveStatus에 상태가 없으므로 6절 질문 1 |

041의 관제 직접 주행 코드(`scan_follow.py`, `charger_in.py`, `charger_out.py`, `ros_driver`의 follow 부분)는 가져오지 않는다.

## 6. 정한 것 (12-16 결정)

1. **장애물 정지를 관제에 알리기 → 기존 메시지 글자로.**
   - 로봇이 장애물로 서면 MoveStatus를 `ACCEPTED`(같은 cmd_no)로 다시 보낸다. `message`는 `OBSTACLE <이유>`다.
   - 다시 가면 `message`가 `RESUME`이다.
   - farmmate_msgs는 바꾸지 않는다. 관제는 이 글자로 F5(교착 풀기 · 60초 알림)와 화면 표시를 한다.
2. **MOVE 단위 → 지금처럼 2노드 + 모퉁이에서 안 끊기.**
   - 관제는 평소 2노드씩 보낸다.
   - 마지막 노드가 모퉁이(꺾임 45° 넘음)면 그 다음 노드까지 예약해 붙여 보낸다. 예약이 안 되면 모퉁이 앞에서 기다린다 (041 `CORNER_PASS`, F4).
   - 로봇은 새 MOVE가 오면 멈추지 않고 이어 간다.
3. **Nav2 설정 → 팀 Nav2 설정 파일에.**
   - 대상은 `Hardware/Mate/farmmate/config/param/nav2_basket.yaml`(바구니용 Nav2 설정)이다.
   - `FollowPath`(RPP) `use_rotate_to_heading: false` · `allow_reversing: false` · `use_collision_detection: true`를 넣는다.
   - `FollowPathReverse`(RPP `allow_reversing: true`)와 `reverse_goal_checker`를 추가한다.
   - 기존 Nav2 주행(`drive_mode: nav`)도 같은 `FollowPath` 값을 쓰게 되므로 실물에서 같이 확인한다.
4. **mate4 `farmmate_mission` 다시 빌드** → 운전팀 담당과 맞춘다 (결정 사항 아님).

## 7. 순서

1. `repo/` 복제와 `feat/vision_avoid`에서 작업 브랜치 `feat/orchestrator-followpath` 만들기. 로봇 쪽 PC 시험 `move_test.py` · `orch_test.py` · `orch_obstacle_test.py`가 지금 통과하는지 본다.
2. R2 · R1: `arc_fit` · `footprint` · `dense_path` 복사, `PathSeg` + `RosIO.follow_path_send`, `drive_mode: path`. 가짜 로봇 시험에 호 경로 검사를 추가한다.
3. R3 · R4 · R5 · R6: 출발 회전, 라이다 방향 확인, 경로 끝, 장애물 정지를 `PathSeg`에 넣는다.
4. R7 · R8: 충전 칸 출발(C1 직진, C2~C4 후진 호).
5. R9: launch 스레드 제한.
6. F1~F5: 관제 쪽 이식 (cmd 링크에서 동작 확인).
7. 실주행: mate2(C1) 한 대 → mate4(C4) 한 대 → 두 대. trace · `move_events.csv` · `move_trace/`로 확인한다.

## 8. 위험

- 로봇 CPU가 늘어난다. 호 계산은 명령마다 한 번이고 결과를 캐시하며, 라이다 방향 확인은 회전 뒤에만 한다.
  - 12-16 mate4는 도킹 노드만으로도 과부하였다. R9를 먼저 넣는다.
- 041에서 관제가 쓰던 `FM_SCAN_TIMEOUT` 같은 지연 허용값은 로봇 안에서 재면 대부분 필요 없다. 로봇 쪽 기본값으로 다시 정한다.
- `feat/vision_avoid`의 라이다 정지 · 비켜 가기는 실물 시험 전이다(12-16 CHANGES). FollowPath를 붙이는 것과 별개로, 먼저 `drive_mode: nav` 그대로 정지 · 비켜 가기를 실물로 확인하는 것이 좋다.
- 브랜치가 그 사이 바뀌면 다시 맞춰야 한다. `1216_jiu_testbranch`와 나중에 합쳐질 때 `move_core` · `move_node`가 겹친다.

## 진행 기록

- 2026-12-16: 계획 작성. 처음엔 `1216_jiu_testbranch` 기준으로 썼다.
- 2026-12-16: 사용자 결정으로 작업 브랜치를 `feat/vision_avoid`(`018bbdc`)로 바꿨다. 이 브랜치는 jiu 브랜치에서 추종 부분을 뺀 것이다(`move_core` −171줄 · `move_node` −135줄). `CHANGES_2026-12-16.md`를 읽고 3절 · R6에 반영했다. 구현 전 6절 확인 대기.
- 2026-12-16: 작업 브랜치 `feat/orchestrator-followpath`를 만들고 이 문서를 넣었다. 시작 전 PC 시험 `move_test.py` · `orch_test.py` · `orch_obstacle_test.py` 모두 통과. 구현과 함께 올린다.
- 2026-12-16: 6절 결정. 장애물 알림 = MoveStatus message 글자, MOVE = 2노드 + 모퉁이에서 안 끊기, Nav2 = 팀 설정 파일.
- 2026-12-16: 2단계(R2 · R1) 구현. 실물 미시험.
  - `operator/path_plan.py`: 041 관제의 `footprint` · `arc_fit` · `graph_path.dense_path`를 한 파일로 옮김. 같은 지도에서 모퉁이 반지름이 041과 같음(R4 4cm, R6 30cm, MB 26cm). 지도 읽기 0.06초.
  - `orch_core.PathSeg`(kind `path`): 지금 자리 → 남은 노드로 경로를 만들어 FollowPath로 보냄. 첫 방향이 30° 넘게 다르면 지도에서 돌 자리를 확인하고 먼저 제자리 회전(R3 일부). 경로 끝을 3cm 넘게 지나고 14cm 안이면 도착(R5 일부). 라이다 정지 · 비켜 가기는 NavSeg 것을 그대로 쓰고, 다시 갈 때는 지금 자리에서 경로를 새로 만듦(R6 일부). 경유 노드 PASSED는 보낸 경로에서 그 노드와 가장 가까운 점(모퉁이면 호 가운데)을 지날 때.
  - `RosIO.path_ready` · `path_send`(FollowPath 액션, controller `FollowPath`, goal checker `general_goal_checker`, 보낸 경로를 `/<ns>/orch/path`로도 냄). `MoveIO.path_send`는 목표 번호로 선점 처리. `obstacle_watch(goal, path=)`: path 구간은 감시 경로를 Nav2 `/plan` 대신 보낸 경로로.
  - `move_core`: `drive_mode`(기본 `nav`, 오타면 설정 읽을 때 에러) · `path_*` 설정. `path` 모드면 MOVE · DOCK_IN 접근 노드 · 충전 칸 CA 노드를 path로 만들고 이어진 것을 한 경로로 묶음(`merge_path`). 주행 중 다음 MOVE는 멈추지 않고 새 경로로 이어감(`keep_nav`).
  - `move_config.yaml`에 `drive_mode: nav` 추가(바꾸지 않음). `sync.sh`에 `path_plan` 추가, `package.xml`에 `python3-scipy`(mate2 · mate4 모두 scipy 1.11.4 있음 확인).
  - 시험 `operator/path_test.py`(가짜 로봇 FollowPath) 추가, 기존 `move_test.py` · `orch_test.py` · `orch_obstacle_test.py`와 함께 모두 통과.
  - 남은 것: `nav2_basket.yaml`의 FollowPath는 아직 `allow_reversing: true`. 4단계(R8 후진 호)에서 FollowPathReverse와 함께 고친다. turn_check(R4) · C1 앞으로 나오기(R7) · OPENBLAS(R9) · FMS(F1–F5)는 아직.
- 2026-12-16: 3단계(R3–R6) 마무리. 실물 미시험.
  - R4: `operator/turn_check.py`(041 그대로) + `PathSeg` 단계 `check` · `amcl`. 돈 뒤 0.5초 서고, 멈춘 뒤 0.6초 넘어 받은 스캔을 지도 벽에 맞춰 봄. 8° 넘게 틀리면 `/<ns>/initialpose`로 AMCL 방향만 고치고 같은 목표 방향까지 다시 돎(최대 2번). 스캔이 3초 안 오거나 계산이 안 되면 고치지 않고 감.
  - `RosIO.heading_check` · `set_heading`. 감시기(`setup_obstacle`)의 스캔 · 지도를 쓰므로 `drive_mode: path` + `path_turn_check`면 `obstacle_stop: false`여도 감시기를 준비만 함(감시는 안 켬).
  - R5 추적 포기: 라이다 감시가 '현재 경로상의 위치 미확인' · '지도 위치 급변'으로 세운 뒤 8초(`path_track_giveup`) 지나면 FAILED(장애물 30초를 기다리지 않음).
  - R3의 `AlignSeg` 돌기와 합치는 일은 하지 않았다. `PathSeg` 회전은 0.2 rad/s 고정 비례 제어로 짧고, 합치면 충전 칸 정렬 시험(move_test 21 · 27)까지 바뀐다.
  - 시험 `path_test.py`에 9) 미끄러짐(실제 2/3만 돎) → AMCL 고침 2번 → 실제 방향 북쪽 84°, 10) 추적 포기 10.1초, 11) 실제 지도에서 만든 스캔으로 turn_check 계산(AMCL 25° 틀림 → −25 · −24, 맞으면 없음) 추가. 네 시험 모두 통과.
- 2026-12-16: 4단계(R7 · R8) 구현. 실물 미시험. 사용자 방향: "C1 · C2는 그대로 앞으로 나와서 그래프 주행, C3 · C4는 로봇에 따라 제자리 회전 가능 여부를 확인해서 그렇게 그래프 간선 진입".
  - 지도 계산(041 바구니형 몸, 팀 Nav2 8점 몸 둘 다 같은 결과): C1 → N1, C2 → N3, C3 → N3은 CA에서 다음 노드가 정면이라 돌 필요 없음. C3 → R5, C4 → R6은 90° — 바구니형은 CA에서 제자리 회전 불가, 바구니 없는 몸(앞 4 · 뒤 7.5cm)은 가능.
  - 충전 칸 나오기(DOCK_OUT)는 지금처럼 앞으로 곧게 CA까지(`drive`). 다음 MOVE의 `path` 구간이 CA(또는 충전 칸)에서 출발하면 `rev_exit`: 첫 방향으로 돌 자리가 지도상 있으면 제자리 회전, 없으면 041 `charger_out.plan_exit`(조금 돌고 후진 호)로 다음 노드까지 FollowPathReverse → 그 노드에서 돌아 나머지 경로. 후진 길도 없으면 FAIL.
  - 몸은 `path_footprint`(기본 바구니형)로 로봇마다 다르게. 이 값으로 모퉁이 반지름 · 회전 가능 · 후진 호를 모두 판단.
  - `nav2_basket.yaml`: 3절 계획(FollowPath `allow_reversing: false`)과 달리 기존 `FollowPath`는 그대로 두고 `FollowPathGraph`(같은 값, 후진만 끔) · `FollowPathReverse`(026 · 041 값) · `reverse_goal_checker`를 더함. `drive_mode: nav`(bt_navigator)는 바뀌지 않게 하려고.
  - 첫 시험에서 작은 회전(+5°) 뒤 다시 찾으면 반대쪽(−5°)을 골라 계속 흔들림 → 돈 뒤에는 지금 자리에서 호만 다시 만들고 바로 보냄.
  - 시험 `path_test.py` 13) C4 · C3 바구니형 후진 호(몸이 지도에 다 들어감), 14) 바구니 없는 몸은 제자리 회전, 15) C1 · C2 · C3 → N3 정면, 16) `rev_exit`는 CA 출발 때만. 네 시험 모두 통과.
  - 주의: 팀 Nav2 footprint(앞 5.5 · 뒤 15.5cm)와 041 몸(앞 4 · 뒤 17cm)이 다르다. 회전 판단은 둘 다 같았지만 실물 바구니 치수를 한 번 재서 맞추는 게 좋다.
- 2026-12-16: 사용자 결정 — **관제(F1–F5)는 코드를 고치지 않고 참고 문서에만 적는다.** `Servers/FM/README_followpath.md`를 새로 만들었다(팀 `README.md`는 그대로).
  - 꼭 맞출 것: path 로봇에는 `FM_SKIP_CORNER=0`. 지금 관제는 바구니가 닿는 모퉁이 노드를 빼고 보내는데, path 로봇은 받은 노드를 곧게 이어 모퉁이를 질러가게 된다.
  - 041 규칙 F1(칸 옆 대기) · F2(순서 대기 줄이기) · F4(모퉁이에서 MOVE 안 끊기) · F5(교착 풀기 · 60초 알림)의 위치 · 기본값 · 실주행 결과. F3(출발 꺾임 제한)은 충전 칸 앞을 로봇이 처리하므로 줄여도 된다고 적음.
  - 로봇 쪽 6절 1번은 구현함: 라이다로 서면(비켜 가는 중 포함) `ACCEPTED` + `OBSTACLE <이유>`, 다시 가면 `ACCEPTED` + `RESUME` (`MoveRunner._obstacle_report`). 지금 관제는 `ACCEPTED`를 다시 받아도 `acked`만 다시 켜서 영향 없음(`manager._accepted`). `path_test.py` 6)에 검사 추가, 네 시험 모두 통과.
- 2026-12-16: 사용자 요청 — README 1번(`FM_SKIP_CORNER=0`)을 AI가 꼭 보게.
  - 저장소 맨 위 `AGENTS.md`(Codex 등이 먼저 읽음) + `CLAUDE.md`(`@AGENTS.md`, Claude Code가 읽음)를 새로 만들고, `Servers/FM/README.md` 맨 위에 한 줄 경고를 넣었다.
  - 로봇 안전장치: `move_core.fill_skipped` — path 모드에서 이어진 두 노드가 로봇 그래프에서 이웃이 아니면 사이 노드(최대 2개)를 채우고 PASSED도 보냄. 로그에 관제 설정 안내. `path_test.py` 17)(CA2 → [R4] → N3 채움, 모퉁이 9.9cm 안쪽으로 돎) 추가, 네 시험 모두 통과.
- 2026-12-16: 5단계(R9). `farmmate_mission/launch/mission.launch.py`에서 도킹 노드 두 개(`mission_dock` · `mission_cdock`)와 `mission_move`에만 `OPENBLAS_NUM_THREADS=1` · `OMP_NUM_THREADS=1` · `MKL_NUM_THREADS=1`(`additional_env`). 사용자 확인: 실행 파일 전체가 아니라 이 셋만, 비전 노드(onnxruntime 추론)는 뺌. launch 파일을 읽어 셋에만 붙고 `path_follow`에는 없는 것 확인. 로봇 빌드 · 실행은 아직.
  - 로봇 쪽 계획(R1–R9) 끝. 남은 것: 7단계 실주행 (먼저 mate4 `farmmate_mission` 다시 빌드 — 주행팀과 맞춤).
- 2026-12-16: jiu 쪽 검토 문서(`PLAN_followpath_review_2026-12-16.md`, 계획 `cc67492` 기준) 반영.
  - 1번(FollowPath 후진 끄면 nav 깨짐) · 2번(`/plan` 없어 감시기가 직선) · 6번(`AlignSeg` 그대로): 이미 구현에서 그렇게 했음(`FollowPathGraph` 따로, `obstacle_watch(path=)`, PathSeg 안 회전).
  - 3번(이어받을 때 지나친 노드): 재현해 보니 노드는 `fill_skipped`로 다시 들어갔지만, **가는 중인데 모퉁이 10cm 앞에서 15cm 앞 방향이 꺾여 제자리 회전을 하려 함**(앞 경로가 살아 있는 채로). 고침:
    - 가는 중 이어받은 구간(`moving`)은 제자리 회전 안 함(섰다가 다시 가면 다시 허용). 회전을 시작할 때는 앞 경로를 먼저 취소.
    - 첫 노드보다 다음 노드에 더 가까우면 이미 지난 것으로 빼고(041 prev 규칙), 첫 노드 10cm 안 + 거기서 크게 꺾이면 되돌아가지 않고 지금 자리에서 돎(041 R6 134°).
    - 시험 18)(관제 PASS_R 10cm 앞에서 다음 MOVE → 취소 · 회전 없이 R4 모퉁이를 돎) · 19) 추가.
  - 4번(scipy): 미리 계산 json 대신, 로봇에 이미 있는 OpenCV `distanceTransform`(정확 L2)을 먼저 씀 → scipy와 값 차이 0, 반지름 같음. `package.xml`에서 scipy 뺌(없으면 scipy로 대신).
  - 2번 덧붙임(041 `scan_monitor`가 더 새 판): 041 판으로 바꿈(경로 선 위 투영 추적, 스캔 지연을 추적보다 먼저, `trigger`). 지도 클래스는 로봇 `rpp_replay.OccupancyMap1cm`, `SCAN_TIMEOUT` 환경값(없으면 `FM_SCAN_TIMEOUT`, 기본 0.40). 시험 20)(실제 지도로 만든 스캔으로 호를 따라가며 헛정지 없음 · 호 위 물체에는 섬) 추가 — 이 이상적 시험은 옛 판도 통과하므로 차이는 실물에서 확인.
  - 5번(몸 크기 제각각): 041 몸(앞 4 · 뒤 17), 감시기 사각형(5.5 · 17.7, 여유 포함), 팀 Nav2(5.5 · 15.5). 실물 바구니를 재서 `path_footprint`와 Nav2 footprint를 맞추기로 남김.
  - 7번(관제 F4 · F5): 사용자 결정대로 관제 코드는 고치지 않고 `Servers/FM/README_followpath.md`에만.
  - 알려 둘 것: 감시기는 후진 중(`active_reverse`)에는 검사하지 않는다(041도 같음). 충전 칸 앞 후진 호(약 30cm, 0.04m/s) 동안은 Nav2 RPP 충돌 검사(`use_collision_detection`)에만 기댐.
- 2026-12-16 (jiu): 2차 검토(`PATH_mode_fixes_2026-12-16.md`) 반영.
  - 제자리 회전 중 라이다 감시(`path_turn_guard`, `RosIO.sweep_check`, `path_plan.sweep_hits`): 몸이 쓸고 갈 자리에 지도에 없는 점이 있으면 서서 기다림, 0.8초 비면 마저 돎, `obstacle_timeout` 넘으면 FAILED. FM 알림도 OBSTACLE/RESUME.
  - `RESUME`은 다시 간 뒤 `obstacle_resume_hold`(1.5초) 동안 안 서야 보냄(깜빡임 방지).
  - `body`(몸 꼭짓점 하나): 주면 라이다 감시 · 경로 검사 둘 다 이 값. 없으면 예전 그대로.
  - `nav2_no_basket.yaml`에 `FollowPathGraph` 추가(제자리 회전 끔, 후진 없음).
  - `path_test.py` 21–27: 회전 자리 물체 · 계속 막힘 · sweep 계산 · 알림 깜빡임 · body · path 모드 비켜 가기(F1 고랑, 모퉁이 앞).


### 12-16 mate4 첫 실주행 (drive_mode nav) — Nav2 설정 고침 (85fad91 · deploy 9bfda6a)
- `deploy/mate-followpath`를 mate4 `~/fms_repo_2`에 새로 받아 빌드(`mate.env`: mate4 · 도메인 14 · C4).
- C4 나오기(DOCK_OUT)는 정상. 그다음 MOVE R6 R5에서 Nav2가 매번 거부(`Failed to find goal checker name`) → 기다림 · 뒤로 물러나기 복구만 하다 멈춤.
- 원인: `goal_checker_plugins`에 `reverse_goal_checker`를 더해 둘이 되자, `goal_checker_id`가 없는 팀 BT의 FollowPath를 Nav2가 받지 않음.
- 고침: `reverse_goal_checker`를 빼고 후진 호도 `general_goal_checker`(5 cm · 0.22 rad)를 씀. 팀 BT는 그대로.
- 교훈: Nav2 설정에 플러그인을 더할 때는 bt_navigator 주행(drive_mode nav)도 실물로 한 번 확인한다.

### 12-16 mate4 path 실주행 1 — F1 줄 (작업 5: 1-1 상차 → F1W 하차 → C4)
- 잘 됨: C4 후진 호 출발(R6, 0.33 m) · R5→R4→R3 · R3→R2→G1 이어받기 · T1 → 1-1 도킹 · 나오기.
- 문제 1: F1 줄에서 Nav2 RPP `collision ahead` → `Controller patience exceeded`로 중단(17:41~). 실제 장애물 아님(좁은 줄, Nav2 몸 · 비용 지도 기준).
  → `FollowPathGraph`만 `use_collision_detection: false`, 대신 move_node 라이다 감시를 path 구간에 기본으로 켬(`path_obstacle_stop`).
- 문제 2: F1W에서 서쪽을 보고 선 뒤 관제(MAPF)가 F1M → F1E(동쪽)로 보냄. 줄 안 제자리 회전 불가 → 매번 FAILED, 관제 2.5초마다 다시 보냄.
  → 로봇: `path_back_out` — 줄 따라 후진(FollowPathReverse)해 돌 수 있는 첫 노드까지(없으면 끝 노드, 바구니가 줄 끝 벽에 닿기 전 10 cm 안에서 섬).
  → 관제: `Servers/FM/README_followpath.md` 7절 검토 의견(MAPF가 칸 수만 봐서 되돌아가는 길을 고름, 방향을 보는 길 찾기 제안).
- 남은 것: R4→N1 한 번 4초 만에 ABORTED(충돌 경고 없음, 원인 미확인). 이어받기 때 '관제가 모퉁이 노드를 뺐음' 로그 문구가 틀림(아직 안 지난 노드를 채운 것).
- 후진 중 라이다 감시 없음(감시기 `active_reverse`) — 줄 따라 후진은 Nav2 `FollowPathReverse` 충돌 검사(켜 둠)만. 좁은 줄에서 그 검사가 같은 오판을 하면 후진도 멈출 수 있음 → 실물 확인.

### 12-16 mate4 path 실주행 2 — 같은 작업 (1-1 → F1W → C4), 18:00
- 좋아짐: F 줄 Nav2 충돌 오판 없음. F1W에서 줄 따라 후진 1.42 m → F1E 동작.
- 문제: ① 후진 중 받은 MOVE를 이어받아(keep_nav) 서쪽을 본 채 앞으로 보냄 → 경로 위치 놓침 FAIL.
  ② F1E 모퉁이를 돌아 F2E로 후진 중 `FollowPathReverse` 충돌 판정(바구니가 앞장섬) → ABORTED.
  ③ 도킹에서 나온 직후 감시기가 38.8초 전 위치와 비교해 '지도 위치 급변' → FAIL(다음 명령은 정상).
- 고침: ① 후진 중엔 이어받지 않음. ③ 감시 시작 때 위치부터 새로 받음(orchestrator.obstacle_watch).
  ② 사용자 결정 — 후진은 곧은 줄 안에서만(A), 그리고 실패/긴 후진보다 **관제에 앞으로 갈 길을 다시 달라고 요청**:
     `path_reroute` → FAILED `REROUTE at=F1W fwd=F2W` (F1W에서 남쪽 F2W는 제자리 90° 가능). 앞으로 갈 이웃이 없을 때만 곧은 줄 후진.
  관제 쪽 처리는 README_followpath 7-5 (ros_driver가 message 전달 + manager가 금지 간선으로 다시 계획).
