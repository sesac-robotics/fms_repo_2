"""Build CODE.md: every source file, cut into its functions/classes (found with ast, so line numbers
follow the code), each block followed by its explanation from NOTES below.
    python3 tests/make_code_md.py        (run from the pf folder after changing code)
A block without a note is listed at the end as 'no explanation yet'."""
import ast
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
FILES = ['main.py', 'config.py', 'fsm.py', 'vision.py', 'sensors.py', 'nav.py', 'person_mode.py',
         'recorder.py', 'viewer.py', 'fms_link.py', 'run_log.py', 'ncnn_adapter.py', 'nav_map.launch.py']

INTRO = '''# 코드 설명 (CODE.md)

`README.md` = 실행·구조, `SPEC.md` = 무엇을 하는가, 이 문서 = **코드가 실제로 어떻게 하는가.**
모든 코드를 함수/클래스 단위로 **그대로**(행 번호 포함) 넣고 블록마다 설명을 붙였다.
이 문서는 `python3 tests/make_code_md.py`로 만든다. 코드를 고치면 다시 만들 것 (행 번호가 자동으로 따라감).

## 0. 한 프레임의 흐름

```
main.py  while 루프
 ├─ cam.capture_array()                 카메라 640x480
 ├─ model.detect()          ncnn_adapter 사람 박스 [x1,y1,x2,y2] (0~1)
 ├─ 넓은 박스 제거           config.max_aspect
 ├─ fsm.step()              fsm.py
 │   ├─ find()              대상 찾기 (추적 / 첫 잠금 / 옷 색으로 다시 잡기)
 │   ├─ seen_at() 또는 lost()   보이면 목격 기록, 놓치면 사라진 지점 → PURSUE/SEARCH
 │   ├─ 상태별 속도          FOLLOW: follow() = vision.command + VFH 회피 · PURSUE: pursue() (VFH/Nav2) · SEARCH: search()
 │   └─ guard()             안전: sensors.block → 정지/전진 0, Nav2 명령 전달, 제자리 회전 충돌 검사
 ├─ send()                  /cmd_vel (--drive 일 때만)
 └─ rec.frame()             recorder.py: CSV, 화면, 스냅샷, 터미널
```

## 0-1. ⚠️ LiDAR를 어디서 어떻게 쓰나

스캔은 **360° 전부 매번 받아 저장**한다 (`Sensors.on_scan`). 버리는 값은 없다. 상태마다 **움직임 결정에 쓰는 범위**가 다르다.

| 상태 | 쓰는 값 | 코드 | 결과 |
|---|---|---|---|
| FOLLOW 회피 (12-12 추가) | 대상보다 10cm 이상 가까운 점 (360°, `vfh_look` 안) | `Sensors.points` → `VFH.choose` ← `FSM.follow` | 대상 방향이 막히면 VFH가 고른 방향으로 비켜 감. 25°(`follow_dev`) 넘게 비켜야 하면 전진 0 (대상을 화면에서 놓치지 않게) |
| FOLLOW 안전 | 정면 ±`front_deg`(20°) 최소 거리 → `stop_dist` 안이면 전진 0 | `Sensors.block` ← `FSM.guard` | |
| FOLLOW 거리 (사람 모드만) | 박스 방향 ±3° | `Sensors.range_at` ← `vision.observe` | 사진 모드는 카메라만 |
| PURSUE (VFH) | 3m 안 360° 전부 | `Sensors.points` → `VFH.choose` | 옆 벽도 피함 |
| PURSUE (VFH) 안전 | 정면 ±30° → `hard_stop` | `Sensors.sector_min` ← `FSM.guard` | |
| SEARCH 회전 (12-12 추가) | 0.3m 안 점 | `Sensors.turn_blocked` ← `FSM.search` | 다음 5°·10° 회전에서 몸(직사각형)+`turn_margin`에 점이 들어오면 반대쪽으로, 양쪽 다 막히면 WAIT |
| 모든 제자리 회전 (12-12 추가) | 0.3m 안 점 | `Sensors.turn_blocked` ← `FSM.guard` | 전진 < 0.01일 때 회전이 부딪히면 회전 0 (`turn blocked`) |
| 모든 상태 | 0.5초 넘게 스캔 없음 → 전부 정지 | `Sensors.block` | `lidar_stale` |

12-11까지 FOLLOW는 정면 정지만 있었고(맵 위 주행에서 옆 벽에 박음) 회전 검사는 없었다. 12-12에 FOLLOW 회피와 회전 검사를 넣었다.

---
'''

NOTES = {
    # ---------------------------------------------------------------- main.py
    'main.py:header': '''- 맨 위 설명: 진입점, 실행법, 비상 정지 명령.
- `sys.path.insert`: 이 폴더의 모듈(config, fsm …)을 어디서 실행해도 찾게 함.''',
    'main.py:main': '''구동 함수. 순서대로
1. `config.parse()`: 옵션 (사람/사진 모드 기본값, 속도 상한 검사).
2. YOLO 모델 로드 (`ncnn_adapter.DirectNCNN`, CPU 2스레드). `repo` 경로는 예전 설치에서만 필요.
3. ROS: 시그널 처리 끔(Ctrl+C를 여기서 받아 **0을 먼저 보냄**), 노드, `/cmd_vel` 발행자, `--nav`면 `Nav`, `Sensors`, `FSM`.
4. `--nav`: Nav2 출력(`/cmd_vel_nav_out`)을 받아 `fsm.nav_cmd`에 저장만 함. 바퀴로 보내는 건 `FSM.guard`가 PURSUE일 때만.
5. ROS 콜백은 별도 스레드. Nav2 서버가 10초 안에 없으면 종료.
6. `send`: `--drive`일 때만 실제 발행 (dry run은 계산만). `stop_all`: 0을 5번. `pkill`(SIGTERM)도 잡음. **`kill -9`는 못 잡음 → bringup에 타임아웃이 없어 마지막 속도가 남을 수 있음.**
7. 카메라 640×480 RGB, **상하좌우 뒤집기**(Pinky 카메라가 거꾸로 달림). `queue=False`: 항상 최신 프레임.
8. 루프: 카메라 → 검출(FOLLOW 중엔 낮은 신뢰도도 받음) → 가로가 세로의 `max_aspect`배 넘는 박스 버림 → `fsm.step` → 발행 → 기록.
9. `finally`: 어떻게 끝나든 Nav2 목표 취소 → 0 → 카메라·로그·ROS 정리.''',
    # ---------------------------------------------------------------- config.py
    'config.py:header': '''- `OPTIONS`: 옵션 이름 = 사람 모드 기본값. 값의 형(float/int/str)이 그대로 옵션 형이 됨. 묶음: FOLLOW / 대상 / 놓침·추격·찾기 / 장애물·로봇 몸 / 입출력.
- `PHOTO`: 사진 모드에서 **바뀌는 값만**.
- 각 값의 뜻·출처(사용자/측정/Claude): SPEC_common.md H. `--help`에는 이름과 기본값만 나옴.
- 로봇 몸 `body_*`, `lidar_x`: Pinky 기본형(바구니 없음), 바퀴 축 기준 (pinky_pro_wiki, 사용자가 넣은 값).''',
    'config.py:parse': '''- `--mode`, `--drive`, `--nav`, `--distance-mode` + `OPTIONS` 전부를 argparse에 등록.
- `--mode photo`면 `PHOTO` 값으로 기본값을 바꾼 뒤 다시 읽음 → 명령줄에 직접 준 값이 항상 이김.
- **속도 상한:** `max_lin > 0.10`, `max_ang > 0.5`, `search_ang > 0.5`면 실행 거부 (12-08 급발진 사고 이후).''',
    # ---------------------------------------------------------------- fsm.py
    'fsm.py:header': '''- 로그 문구 전체는 SPEC_common.md G에만 둠 (코드와 같이 고칠 것).''',
    'fsm.py:FSM': '''상태 머신 클래스. 상태 변수:
- `state` 상태, `box` 지금 대상 박스, `last_seen_t` 마지막으로 본 시각
- `last_full` / `last_any`: 마지막 목격 기록(그때 로봇 위치·대상 방향·거리·출처·시각), 전신일 때 / 아무 때
- `ref` 잠근 대상의 옷 색, `goal` 사라진 지점(odom 좌표), `side` 찾을 방향(+1 왼쪽, −1 오른쪽)
- `cx_hist`: 최근 1초 대상의 **세계 기준 방향** (사라진 쪽 판단용)
- `hold`: 1~2프레임 놓쳤을 때 잠깐 유지할 직전 명령
- PURSUE용 `pursue_limit` 제한 시간, `prev_h` 직전 VFH 방향, `best_d` 가장 가까웠던 거리, `prog_t` 마지막 진척 시각, `wall_until` 벽 따라가기 끝
- SEARCH용 `srch_yaw`, `srch_turned` 누적 회전, `srch_flip` 막혀서 방향을 한 번 바꿨는지, `search_limit` 제한 시간
- `tgt`: 이번에 본 대상의 (방향, 거리) — FOLLOW 회피용
- `nav_cmd`: Nav2 최신 명령 (시각, 전진, 회전)''',
    'fsm.py:FSM.reset': '- 서버 명령(`fms_link`)용: Nav2 취소, WAIT, 박스·목표·찾기 초기화. `keep_target`가 아니면 기억한 옷 색도 지움 (새 대상 잠금).',
    'fms_link.py:header': '''- **서버(FMS) 연결, `--fms N`일 때만** (기본 꺼짐 = 혼자 동작, 예전과 같음).
- 기준: fms_repo_2 `Shared/API/ros_interface.md` (인터페이스 정의서 v5 ROS2 부분). `UPDATE_TIMEOUT` 0.6초는 정의서 값.
- 보내는 `follow_status`는 정의서에 없음 → **임시 (FMS 관리자와 협의 필요)**.''',
    'fms_link.py:FmsLink': '- `farmmate_msgs`가 없으면 안내 후 종료. `/mateN/follow_cmd` 구독, `/mateN/follow_status` 발행 (둘 다 Reliable, 서버 코드와 같음).',
    'fms_link.py:FmsLink.on_cmd': '- ROS 스레드에서 불림 → 명령을 쌓기만 함 (메인 루프의 `fsm.step`과 동시에 상태를 바꾸지 않게). 다른 로봇 번호는 무시.',
    'fms_link.py:FmsLink.hold': '''매 프레임 메인 루프에서:
- 쌓인 명령 적용: START(NONE=새 대상 / FOUND·RESUMED=같은 대상) → 따라가기, UPDATE → 살아 있음 시각, PAUSE → 정지·대상 유지, STOP → 정지·대상 잊음.
- 따라가는 중 UPDATE가 0.6초 넘게 없으면 정지(`stale`) + WAIT. UPDATE가 다시 오면 옷 색으로 다시 잠금.
- 반환: 서 있어야 할 이유(이때 `fsm.step`은 안 돌고 0 전송) 또는 None.''',
    'fms_link.py:FmsLink.send': '- 상태나 이유 첫 단어가 바뀔 때만 JSON 한 번: 로봇 번호, 상태, 이유, 대상 방향(°)·거리(m, FOLLOW일 때), odom 위치, 시각.',
    'fsm.py:FSM.find': '''이번 프레임에서 대상 박스 찾기. 반환 (박스 또는 None, 이유, 참고).
- **FOLLOW:** 직전 박스와 겹치거나(IoU ≥ 0.3) 가깝고 크기 비슷한 박스 중 가장 많이 겹치는 것. **옷 색은 안 봄** (빠른 추적).
- **WAIT, 아직 잠근 적 없음:** 박스가 **딱 1개**이고 전신이 화면 안이면 잠금 + 옷 색 저장. **첫 잠금은 옷 색 비교 없음** (만화 남자 오인식 원인).
- **그 외 (PURSUE/SEARCH/놓친 뒤 WAIT):** 높이 > `relock_min_h`인 전신 박스만 옷 색 비교 → 가장 비슷한 게 `reid_thresh` 미만이면 다시 잡음(`relock from …`), 아니면 `other person ignored`.''',
    'fsm.py:FSM.seen_at': '''대상이 보인 프레임.
- 다른 상태였으면 방향 기록을 비우고, PURSUE 중이었으면 Nav2 목표 취소. 상태 FOLLOW.
- `observe`로 방향·거리 → `tgt`에 저장(odom 없어도) → 로봇 방향 + 대상 방향 = 세계 기준 방향을 1초치 저장.
- 목격 기록 저장 (거리는 `max_goal`로 제한). 전신이면 `last_full`도 갱신하고 옷 색 기준을 10%씩 천천히 갱신 (조명 변화 따라감).''',
    'fsm.py:FSM.lost': '''FOLLOW에서 `grace_s` 넘게 안 보일 때 한 번 호출.
- 기록 선택: 최근 `last_full_s` 안의 전신 기록 우선, 없으면 아무 기록. 없거나 odom 없으면 WAIT.
- **사라진 지점** = 그때 로봇 위치 + (거리 − `arrive_dist`) × 그 방향. `arrive_dist`는 12-12부터 0 = 마지막으로 본 위치 그대로. odom에 고정 → 로봇이 움직여도 안 변함.
- **찾을 방향:** 최근 1초 세계 기준 방향이 2° 넘게 변했으면 그쪽, 아니면 마지막 박스가 화면 왼쪽/오른쪽이었는지. (화면 위치만 쓰면 로봇 회전 때문에 반대로 나옴 — 12-10 수정)
- 마지막 거리 < `near_lost` → 바로 SEARCH (옆·뒤로 지나감). 아니면 PURSUE: 제한 시간 = 거리 ÷ 최고속도 × 2 + `pursue_timeout`, 진척 기록 초기화, `--nav`면 Nav2에 목표.''',
    'fsm.py:FSM.follow': '''**FOLLOW 속도.**
**사진 모드 (12-12, Nav2):** 카메라로 카드 방향 `b`·거리 `d` (카메라 기준, 카메라는 축보다 `camera_x` 0.035 앞) → 카드 위치 → 바퀴 축이 설 곳 = 카메라와 카드 사이가 `d_stop`이 되는 곳 (12-15 보정) → odom 좌표의 목표 (Nav2가 map으로 바꿔 씀) = 로봇에서 `b` 방향으로 `d − d_stop`(0.25m 앞에서 멈춤) → `nav.go`.
- 목표는 `nav_period`(0.5s)마다 최대 한 번, Nav2가 멈춰 있거나 카드가 `nav_move`(5cm) 넘게 움직였을 때만 다시 보냄 (계속 보내면 Nav2가 경로를 계속 새로 짬).
- 우리 쪽 명령은 0 (속도는 `guard`가 Nav2 명령을 전달). 벽은 Nav2 코스트맵이 피함.
- 카메라 명령이 "도착/가까움"이면 Nav2 목표 취소 → 카메라 회전만으로 카드를 가운데. `turn_first`(14° 넘게 벗어남)는 목표 유지 (Nav2가 돌면서 감).
**사람 모드 (VFH):**
1. `vision.command`로 카메라 명령 (전진·회전·이유).
2. **대상보다 10cm 이상 가까운 LiDAR 점만** VFH에 넣음 → 대상(사람 다리, 카드 잡은 손)은 장애물로 안 봄. 대상 너머의 벽도 무시.
3. VFH가 대상 방향 `b`로 가는 칸을 고름:
   - 틈 없음 → 전진 0 (`| no gap`), 회전은 카메라 명령 그대로
   - 고른 방향이 대상에서 `follow_dev`(25°) 넘게 벗어남 → 전진 0 (`| blocked toward target`). 화면 폭이 ±26°라 더 비키면 대상을 놓침
   - 5° 넘게 벗어남 → 회전을 `k_ang × 고른 방향`으로 바꿔 비켜 감 (`| avoid ±Ndeg`)
   - 그 외(막힌 게 없음) → 카메라 명령 그대로 (예전과 같음)
4. 전진은 그 방향 빈 거리로도 제한: `0.5 × (빈 거리 − stop_dist)`.''',
    'fsm.py:FSM.pursue': '''PURSUE 속도. 반환 (전진, 회전, 이유).
- odom 없음 → 0. 지점까지 `goal_tol` 안 → SEARCH. 제한 시간 초과 → WAIT.
- 진척 검사(아래)는 Nav2에도 적용 (12-12): 지점 0.8m 안에서 `stuck_s` 동안 못 다가가면 SEARCH.
- 사진 모드(Nav2): Nav2 상태가 끝(succeeded/failed/rejected/canceled)이면 SEARCH, 아니면 상태만 표시 (속도는 `guard`가 Nav2 명령 전달).
- VFH:
  - 진척: 가장 가까웠던 거리보다 5cm 더 가까워지면 진척. `stuck_s` 동안 없으면 → 지점 0.8m 안이면 SEARCH(`cannot get closer`), 멀면 `stuck_s` 동안 벽 따라가기(목표 가중치 5 → 0.5).
  - `VFH.choose(360° 점, 목표 방향, 직전 방향)` → 갈 방향 `h`, 그 방향 빈 거리 `clr`. 틈 없으면 찾을 쪽으로 제자리 회전.
  - 회전 = 1.5 × h (상한 `max_ang`). 전진 = |h| > 0.6rad(34°)면 0, 아니면 `max_lin × (1 − |h|/0.6)`, 다시 `0.5×(clr−stop_dist)`(앞 빈 거리가 정지 거리에 가까우면 감속, 12-12 전엔 0.2 고정)와 `0.5×거리+0.03`으로 제한.''',
    'fsm.py:FSM.search': '''SEARCH 회전.
- 사진 모드: 시작할 때 PURSUE 목표 취소 후 **Nav2 Spin**(`side × search_deg`) 요청. Nav2가 코스트맵으로 회전 충돌을 검사. Spin 성공 → 끝, 실패/거절 → 반대쪽.
- odom 방향 변화를 절댓값으로 **누적** (180° 넘어도 셈).
- `search_deg` 넘거나 `search_limit` 초과 → WAIT.
- **12-12 추가:** 도는 쪽이 `turn_blocked`면 반대쪽으로 돌기 시작 (`search blocked -> other way`). 반대쪽도 막혔거나 이미 한 번 바꿨으면 WAIT (`search blocked both ways`). → 좁은 통로에선 돌 수 있는 만큼만 좌우로 훑음.
- 아니면 `side × search_ang`로 제자리 회전. 이번 프레임에 대상이 보였으면 아무것도 안 함.''',
    'fsm.py:FSM.guard': '''안전 검사 후 최종 명령. 반환 (전진, 회전, 이유).
- `sensors.block()`: `lidar_stale` / `odom_stale` / `obstacle`(정면 ±`front_deg`, `stop_dist`).
- **PURSUE + VFH:** `obstacle` 대신 정면 ±30° `hard_stop`만 봄 (VFH가 이미 몸 여유를 지킴).
- `obstacle`/`hard stop` → **전진만 0, 회전 허용.** `lidar_stale`/`odom_stale` → **전부 0.** 이유 뒤에 `| 사유`.
  - 12-11 맵 주행 130초 `approach h=0.26 | obstacle 0.09m` = 전진 0·회전만 → "cmd_vel은 나가는데 안 감".
- **Nav2 운전 중(사진 모드의 FOLLOW·PURSUE·SEARCH, `nav.driving()`):** 0.3초 안의 Nav2 명령을 상한 걸어 전달 (후진 금지). 정면 막힘이면 전진 0. 센서 끊김·Nav2 명령 없음이면 0 (이유에 표시).
- **12-12 추가, 모든 상태:** 전진 < 0.01(제자리)인데 회전하려 할 때 `turn_blocked`면 회전 0 (`| turn blocked`).''',
    'fsm.py:FSM.step': '''한 프레임 = `find` → `seen_at`/`lost` → 상태별 속도 → `search` → `guard`.
- 카메라 프레임이 `frame_timeout`보다 늦었으면 0 (`frame_late`, Nav2 운전 중은 예외).
- **FOLLOW 보임: `follow()` (카메라 명령 + VFH 회피).** 잠깐 안 보임: 0.3초 안이면 직전 명령 유지, `grace (unseen)`.
- 마지막에 FOLLOW 명령을 `hold`로 저장.''',
    # ---------------------------------------------------------------- vision.py
    'vision.py:header': '''- `EDGE = 0.02`: 화면 가장자리 2%.''',
    'vision.py:wrap': '- 각도를 −π~+π로 (350° → −10°).',
    'vision.py:clamp': '''- 값을 ±m 안으로 자름 (회전 상한).''',
    'vision.py:full_view': '- 박스 네 변이 모두 가장자리 2% 안쪽 = 전신이 화면 안.',
    'vision.py:iou': '- 두 박스 겹친 넓이 ÷ 합친 넓이.',
    'vision.py:same_target': '- IoU ≥ 0.3이거나, 중심 거리 < 직전 높이×0.6이고 크기 비율 0.67~1.5배 → 같은 대상 (작은 박스는 프레임마다 튐).',
    'vision.py:command': '''**FOLLOW 속도 전부. 입력은 박스 하나 (LiDAR 없음).**
- `h` 박스 높이, `err` 박스 중심 − 0.5.
- 회전: `|err| < center_deadband`면 0, 아니면 `−k_ang × err` (상한 `max_ang`).
- `gap = stop_height − h` (양수 = 아직 멂).
- 머리가 화면 위에 닿고 (gap이 작거나 발도 잘림) → 전진 0 `close(head at top)`.
- `gap ≤ height_deadband` → 전진 0 `arrived`. `|err| > 0.25` → 전진 0, 회전만 `turn_first`.
- 그 외 → 전진 `min(max_lin, k_lin × gap)` `approach`.
  - 사진 모드(`k_lin 0.3`, 목표 0.35): h=0.20 → 0.045m/s, h=0.30 → 0.015m/s → **목표 근처에서 매우 작아짐.**''',
    'vision.py:observe': '''박스 → (방향, 거리, 출처, 잘림).
- 방향 = −atan((박스 중심 − 0.5) × 640 / fx). 왼쪽 +.
- 잘림: 위끝이 화면 위 3% 안 또는 아래끝이 아래 2% 안.
- 카메라 거리 = 대상 높이 × fy ÷ (박스 높이 × 480). 사진 모드 대상 높이 0.091m.
- `distance_mode camera`(사진): 카메라 값만.
- 사람 모드: 전신 + 그 방향 LiDAR가 카메라 값의 0.7~1.3배 → LiDAR. 잘렸는데 LiDAR가 0.3m 이상이고 카메라보다 가까움 → LiDAR. 아니면 카메라.''',
    'vision.py:appearance': '- 박스의 상체(높이 20~45%)·하체(60~85%), 가로 가운데 40%만 잘라 Lab 색 중앙값 2개.',
    'vision.py:appearance_dist': '- 두 옷 색의 차이 (밝기는 절반만 반영). 같은 사람 4~10, 다른 것 25+ (사람 시험). 12-11 사진 시험에선 같은 카드가 10~29.',
    # ---------------------------------------------------------------- sensors.py
    'sensors.py:header': '',
    'sensors.py:Sensors': '- `/scan`, `/odom` 구독. 콜백은 ROS 스레드에서 돎.',
    'sensors.py:Sensors.on_scan': '''- 유효한 점(측정 실패 0/inf 제외)을 **전부** (로봇 기준 각도, 거리)로 저장.
- `lidar_yaw`(π): Pinky LiDAR가 뒤를 보게 달려 있어 180° 돌려 맞춤.
- `front` = 정면 ±`front_deg` 최소 거리 (FOLLOW 정지 판단은 이 값 하나).''',
    'sensors.py:Sensors.on_odom': '- 쿼터니언 → yaw. 위치 (x, y, yaw)와 받은 시각.',
    'sensors.py:Sensors.sector_min': '- 두 각도 사이 최소 거리. 아직 스캔이 없으면 0 (= 막힘으로 취급).',
    'sensors.py:Sensors.range_at': '- 특정 방향 ±3° 최소 거리 (사람 거리 보정). 스캔이 0.5초 넘었으면 None.',
    'sensors.py:Sensors.points': '- 3m 안의 점 전부 → VFH 입력.',
    'sensors.py:Sensors.turn_blocked': '''**제자리 회전 충돌 검사 (12-12 추가).**
- 0.3m 안 LiDAR 점을 **바퀴 축(회전 중심) 기준**으로 옮김 (LiDAR는 축보다 1.7cm 뒤, `lidar_x`).
- 이미 몸 안에 있는 점은 버림 (로봇 자기 몸에 맞은 값 / 이미 닿은 것).
- 로봇을 도는 쪽으로 5°, 10° 돌렸다고 치고, 몸 직사각형(앞 `body_front` 4.2, 뒤 `body_rear` 7.6, 좌우 `body_half` 7.7cm) + `turn_margin` 안에 점이 하나라도 들어오면 True.
- 기본형 Pinky의 회전 반경은 뒤 모서리 약 10.8cm → 25cm 통로 가운데에서 여유 약 1.7cm.''',
    'sensors.py:Sensors.block': '- 순서대로 `lidar_stale`(스캔 0.5초 없음), `odom_stale`, `obstacle Xm`(front < stop_dist). 아니면 None.',
    # ---------------------------------------------------------------- nav.py
    'nav.py:header': '',
    'nav.py:Nav': '- Nav2 `navigate_to_pose`·`spin` 액션 클라이언트. `live`(=`--drive`)가 아니면 아무것도 안 보내고 상태 `dry`.',
    'nav.py:Nav.go': '- 목표 위치·방향을 **odom 좌표계**로 만들어 `send`.',
    'nav.py:Nav.spin': '- 제자리 회전 목표(+ 왼쪽, rad)와 제한 시간. Nav2가 코스트맵으로 충돌 검사.',
    'nav.py:Nav.send': '''- `seq`를 올려 예전 목표의 늦은 응답은 무시.
- 안쪽 함수 `accepted`: 받으면 `active` 후 결과 대기, 거절이면 `rejected`. `done`: 결과 코드 4/5/6 → `succeeded/canceled/failed`.''',
    'nav.py:Nav.driving': '- 목표를 보냈거나 진행 중이면 True → `guard`가 Nav2 명령을 전달.',
    'nav.py:Nav.cancel': '- 진행 중 목표 취소, `idle`.',
    # ---------------------------------------------------------------- person_mode.py
    'person_mode.py:header': '- **사람 모드 전용 코드는 전부 여기.** `fsm.py`가 사진 모드면 Nav2를 쓰는 자리에서 이 함수들을 부름. VFH+ 요약: 5° 칸, 점마다 ±asin(R/r) 막음, 비용 최소 방향.',
    'person_mode.py:VFH': '''- 360°를 5° × 72칸. `R` = 로봇 반경 + 여유 (사람 0.13+0.07).''',
    'person_mode.py:make_vfh': '- 옵션(`vfh_look`, `robot_radius`, `vfh_margin`)으로 VFH 만들기.',
    'person_mode.py:follow_steer': '- FOLLOW: 대상보다 가까운 장애물만 보고 VFH로 피함. 대상 쪽 길이 막히면 전진 0, 회전만.',
    'person_mode.py:pursue_steer': '- PURSUE: 마지막 위치 쪽으로 VFH. 진척 없으면 `wall_until`까지 벽 따라가기(목표 가중치 0.5).',
    'person_mode.py:search_turn': '- SEARCH: 제자리 회전 속도 = 방향 × `search_ang`.',
    'person_mode.py:guard_pursue': '- guard: VFH로 PURSUE 중이면 `hard_stop`보다 가까운 정면 장애물만 전진을 막음.',
    'person_mode.py:VFH.choose': '''1. **막힘:** `look` 안의 점마다 그 거리에서 몸 반폭 R이 차지하는 각도 ±asin(R/r)의 칸을 막힘 표시.
2. **선택:** 안 막힌 칸 중 `비용 = w_goal×|목표−칸| + 2×|칸| + 2×|직전−칸|` 최소 (`w_goal` 5, 벽 따라가기 0.5).
3. **빈 거리:** 고른 방향으로 폭 2R 통로를 그었을 때 가장 가까운 점까지 거리 (없으면 무한). 전진 속도 제한에 씀.
- 다 막혔으면 (None, 0).''',
    # ---------------------------------------------------------------- recorder.py
    'recorder.py:header': '- 화면(`--view`)·터미널 출력. CSV·스냅샷은 `run_log.py`가 **있을 때만** (실험용, git에는 안 올림). 중요한 전환(`KEY_EVENTS`)은 0.5초를 안 기다리고 바로 출력.',
    'recorder.py:Recorder': '- `run_log.py`가 있으면 기록 시작, `--view`면 브라우저 서버 시작.',
    'recorder.py:Recorder.close': '- 기록 파일 닫기 (`main`이 정지 명령을 먼저 보낸 뒤 부름).',
    'run_log.py:header': '- **실험용 기록, git에 안 올림** (`.gitignore`). 이 파일을 지우면 `recorder`가 그냥 기록을 안 함. 운전에 영향 없음.',
    'run_log.py:RunLog': '- 시작 시 이전 스냅샷 삭제, `logs/chase_월일_시분초.csv` 열기.',
    'run_log.py:RunLog.row': '- CSV 한 줄: 시간, 프레임 처리 ms, 사람 수, 상태, 속도, 이유, 로봇 위치, 목표점(PURSUE·SEARCH), 박스들.',
    'run_log.py:RunLog.snap_due': '- 마지막 스냅샷 뒤 1초 지났나.',
    'run_log.py:RunLog.snap': '- 박스·글자 그린 그림을 `logs/snaps/<초>.jpg`로 저장.',
    'run_log.py:RunLog.close': '- CSV 닫기.',
    'recorder.py:Recorder.frame': '''매 프레임:
- CSV 한 줄 (`run_log` 있을 때).
- `--view`이거나 스냅샷 1초 됐으면 그림: 사람 박스 빨강, 대상 초록, 위에 `시간 상태 이유`, 아래 `h=`.
- 터미널: 0.5초마다, 또는 중요한 순간(`KEY_EVENTS`)은 바로.''',
    # ---------------------------------------------------------------- viewer.py
    'viewer.py:header': '- 브라우저로 보기만 하는 MJPEG 서버. 받는 입력 없음.',
    'viewer.py:update': '- 그림을 JPEG로 (초당 최대 8장, 화질 60).',
    'viewer.py:_Handler': '- HTTP 요청 처리 클래스.',
    'viewer.py:_Handler.log_message': '- 접속 로그를 터미널에 안 찍음.',
    'viewer.py:_Handler.do_GET': '- `/` 요청에 0.12초마다 최신 JPEG를 이어서 보냄 (브라우저가 닫히면 끝). 다른 경로 404.',
    'viewer.py:start': '- 모든 주소의 포트에서 백그라운드 스레드로 서버 시작.',
    # ---------------------------------------------------------------- ncnn_adapter.py
    'ncnn_adapter.py:header': '- 팀원 코드 (fms_repo_2 feature/person-following-v2), 수정 없음. numpy만 씀.',
    'ncnn_adapter.py:preprocess': '- 640×480 → 320×320 안에 비율 유지 축소 + 회색(114) 여백. BGR→RGB, 0~1, CHW.',
    'ncnn_adapter.py:decode_end2end': '- (x1,y1,x2,y2,점수,클래스) 행에서 사람(0)·신뢰도 이상만 → 여백 빼고 원래 화면 0~1 좌표로.',
    'ncnn_adapter.py:DirectNCNN': '- ncnn 모델 로드 (GPU·fp16 끔, CPU 스레드 1~4). 파일·입출력 이름 검사.',
    'ncnn_adapter.py:DirectNCNN.detect': '- 전처리 → 추론 → `decode_yolo26_raw`. 결과 `[{bbox_xyxy, confidence, class_id}]`.',
    'ncnn_adapter.py:decode_yolo26_raw': '- 출력 84×2100 = 후보 2100개 × (x,y,w,h + 80클래스 확률). 사람이 1등인 후보 중 신뢰도 이상 → 겹침 0.7 넘는 중복 제거(NMS) → `decode_end2end`.',
    # ---------------------------------------------------------------- nav_map.launch.py
    'nav_map.launch.py:header': '''- 저장된 맵 + AMCL + Nav2 (`--nav`용). 설정은 `nav_map.yaml` (맨 위 주석에 원본 대비 바뀐 키).
- `cmd_vel` → `cmd_vel_nav` → velocity_smoother → **`cmd_vel_nav_out`**. `/cmd_vel`로는 아무것도 안 나감.''',
    'nav_map.launch.py:generate_launch_description': '''- `map_server` 맵 발행, `amcl` 맵 위 위치(시작 시 RViz 2D Pose Estimate 필요), 위치추정 lifecycle 자동 시작.
- `controller_server`/`behavior_server` 출력 이름 바꿈, `planner_server` 경로, `bt_navigator` 목표 처리, `velocity_smoother` → `cmd_vel_nav_out`, 내비 lifecycle 자동 시작.''',
}


def blocks(path):
    """[(key, start, end)] covering every line: header (before first def/class), each top-level
    function, each class header and each method."""
    src = path.read_text()
    tree, n = ast.parse(src), len(src.split('\n'))
    out, name = [], path.name
    first = min((nd.lineno - len(nd.decorator_list) for nd in tree.body
                 if isinstance(nd, (ast.FunctionDef, ast.ClassDef))), default=n + 1)
    out.append((f'{name}:header', 1, first - 1))
    top = [nd for nd in tree.body if isinstance(nd, (ast.FunctionDef, ast.ClassDef))]
    for i, nd in enumerate(top):
        start = nd.lineno - len(nd.decorator_list)
        end = (top[i + 1].lineno - len(top[i + 1].decorator_list) - 1) if i + 1 < len(top) else n
        if isinstance(nd, ast.ClassDef):
            meths = [m for m in nd.body if isinstance(m, ast.FunctionDef)]
            m1 = [m for m in meths if m.name != '__init__']
            cut = (m1[0].lineno - len(m1[0].decorator_list) - 1) if m1 else end
            out.append((f'{name}:{nd.name}', start, cut))
            for j, m in enumerate(m1):
                ms = m.lineno - len(m.decorator_list)
                me = (m1[j + 1].lineno - len(m1[j + 1].decorator_list) - 1) if j + 1 < len(m1) else end
                out.append((f'{name}:{nd.name}.{m.name}', ms, me))
        else:
            out.append((f'{name}:{nd.name}', start, end))
    return out


def main():
    md, missing = [INTRO], []
    for f in FILES:
        p = ROOT / f
        lines = p.read_text().split('\n')
        md.append(f'\n## `{f}` ({len(lines)}줄)\n')
        for key, a, b in blocks(p):
            while b > a and not lines[b - 1].strip():
                b -= 1
            if b < a or not any(l.strip() for l in lines[a - 1:b]):
                continue
            title = key.split(':', 1)[1]
            body = '\n'.join(f'{i:4d}  {lines[i - 1]}' for i in range(a, b + 1))
            md.append(f'\n### {title} ({a}~{b}행)\n```python\n{body}\n```\n')
            note = NOTES.get(key)
            if note is None:
                missing.append(key)
                note = '- (설명 없음)'
            if note:
                md.append(note + '\n')
    md.append('\n---\n설정 파일(`nav_map.yaml` 등)과 셸 스크립트(`run.sh`, `setup.sh`)는 README.md 참고.\n')
    if missing:
        md.append('\n**설명 없는 블록:** ' + ', '.join(missing) + '\n')
    (ROOT / 'CODE.md').write_text(''.join(md))
    print('CODE.md written;', 'missing notes: ' + ', '.join(missing) if missing else 'every block explained')


if __name__ == '__main__':
    main()
