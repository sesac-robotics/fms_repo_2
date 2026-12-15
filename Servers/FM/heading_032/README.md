# 032: 바구니형 꺾임 제한 (검토용)

기준 main 72c88c4. 바구니형 로봇(mate2 · mate4)이 **창고 · 재배지 안에서 제자리 회전하지 않도록** FM 경로 계획만 바꿨습니다.
CBS 충돌 해결, `aisle.py`, 배차, 충전소, 웹 API는 그대로입니다.

## 규칙
- 대상: `FM_NO_ROTATE`(기본 `2,4`, 번호 = `/mateN`). 다른 로봇은 main과 같은 경로입니다. `FM_NO_ROTATE=`(빈 값)이면 main과 같은 결과입니다.
- 대상 로봇이 창고 · 재배지(`areas`) 노드에 있을 때:
  - U턴, `FM_TURN_MAX_DEG`(120°) 넘는 꺾임, `map/turns_032.json`의 못 지나는 꺾임 7개를 경로에 넣지 않습니다.
  - 45° 넘게 꺾는 모퉁이 노드에 세우지 않습니다. 다음 노드까지 예약되면 이어서 보내고, 안 되면 모퉁이 앞에서 기다립니다(`CORNER_HOLD`).
- 중앙통로와 칸 출입(dock.py가 돎)은 제한하지 않습니다.
- 제한으로 길이 없으면 제한 없이 다시 찾고 `HEADING_FALLBACK`을 기록합니다.

## 코드

| 파일 | 변경 |
|---|---|
| `navgraph.py` | `NO_ROTATE`, `turn_ok()`, `astar(..., yaw, prev, no_rotate)`(상태 = (노드, 직전 노드)), `turns_032.json` 읽기 |
| `mapf.py` | `Agent.yaw` · `Agent.no_rotate`, `_search()` 상태에 직전 노드 |
| `manager.py` | Agent와 `_astar()`에 방향 전달, 모퉁이 정지 방지, `_stop_corner()` |
| `map/turns_032.json` | `check_turns.py`(1cm 지도 RPP 재생)로 만든 목록. **그래프가 바뀌면 다시 만들어야 합니다** |

새 인자는 모두 기본값이 있고, 대상이 아닌 로봇은 바뀐 코드를 타지 않습니다.

## main 원본(72c88c4)과 차이 · 비교

**코드:** main `72c88c4` 위의 코드 변경 커밋은 `7e4e839`입니다. `navgraph.py` · `mapf.py` · `manager.py`에서 추가 104줄, 삭제 23줄이고, `map/turns_032.json`이 새로 생겼습니다.

**동작 (바구니형만 달라짐)**

| | main 72c88c4 | 이 브랜치 |
|---|---|---|
| 창고 · 재배지 안 U턴 · 급한 꺾임 | 허용 (로봇이 서서 돈다고 가정) | 금지 → 다른 길 |
| 창고 · 재배지 모퉁이에서 정지 | 있음 | 없음 (이어 보내거나 앞에서 대기) |
| 다른 로봇 | — | 같음 |

**수치** (모의, 2대, 상차 + 하차 동시 요청, 칸 조합 12가지. 원본은 cmd 연결로 회전 0초 · 충돌 검사 없음 가정)

| | main 72c88c4 (cmd) | main 72c88c4 + FollowPath | **이 브랜치 + FollowPath** |
|---|---|---|---|
| 완료 | 12/12 | 10/12 (U턴에서 멈춤) | **12/12** |
| 끝 평균 | 101.6초 | — | 109.5초 (+7.8%) |
| 대기 (판당) | 25.1초 | 42.0초 | **15.3초 (−39%)** |
| 순서 대기 (상대가 멀리 있음, 12판 합) | 236초 | 420초 | **92초** |
| 두 대 동시 진행률 | 70% | — | **85%** |
| 이동 거리 (두 대 합) | 9.8m | — | 11.6m (+18%, 우회) |
| 창고 · 재배지 제자리 회전 | 23번 | 0 | **0** |

- cmd 연결에 이 브랜치를 쓰면 3-2 · 3-3이 100.9초에서 110.1초가 됩니다. `FM_NO_ROTATE=`(빈 값)이면 100.9초로 원본과 같습니다.
- CBS 계산 시간은 원본과 같습니다(중간값 0.1~0.2ms, 500ms 초과는 원본 · 수정 모두 2번).
- 원본이 빠른 것은 회전을 0초로 셌기 때문입니다. 실제 로봇 두 대 시험은 아직 하지 않았습니다.

## 알고 있는 한계 · 제안
- `traffic.py` 교착 풀기와 `allocator.py` 배차 거리는 꺾임 제한을 모릅니다.
- C4 출발: FollowPath로 CA4에서 꺾을 때 벽에 닿습니다. CA4를 x 2.23(6cm 서쪽)으로 옮기면 해결됩니다(그래프 생성 쪽).
- TM · MB 모퉁이: 못 지나는 꺾임 7개 중 5개가 여기 있어 우회합니다(이동 거리 +18%). 노드 자리 조정을 제안합니다.
- 로봇 연결(FollowPathReverse, dock.py)은 이 브랜치에 없습니다.

## 실행 (`Servers/FM/heading_032`, 파이썬에 numpy · pillow · pyyaml · httpx · fastapi 필요)
```
python3 -B check_turns.py                                    # 꺾임 목록 다시 만들기
python3 -B sim_main_follow.py --runs 3 --out 결과/follow      # FollowPath + 제한
FM_NO_ROTATE= python3 -B sim_main_cmd.py --runs 3 --out 결과/cmd   # main 원본과 같은 동작
./sweep_all.sh sim_main_follow.py 결과/조합                   # 칸 조합 12가지
python3 render.py 결과/follow/run1 --out follow.mp4           # 영상 (ffmpeg)
```
