# 사람·사진 추종: FM 연동 정리 (12-16)

FM 서버 담당자에게 보내는 문서.
**명세 그대로인 것**과 **바꾸자는 것(제안, 협의 필요)**을 나눠 적음.
FM 반영은 협의 전이다. Pinky의 12-16 예외 처리 옵션은 코드에 반영됐고 기본은 꺼져 있다.

근거
- Confluence Interface Specification v14 (12-08), System Architecture,
  State Diagram, Sequence 4-1·4-2
- fms_repo_2 main `72c88c4` (12-15): `Servers/FM/manager.py`,
  `ros_driver.py`, `camera.py`, `ai_client.py`, `FollowCommand.msg`

표시: 📄 명세 그대로 / ✏️ 바꾸자는 것 / ➕ 명세에 없어서 추가 / ❓ 확인 필요

---

## 12-16 · 사진 추종 연동 조건 (아래 일반 제안보다 우선)

| Pinky에서 켠 옵션 | 정지 조건과 보고 | FM이 할 일 |
|---|---|---|
| `--pursue-hold 1` | PURSUE 실패·거절·외부 취소, 진척 없음, 시간 초과 → `WAIT(blocked)` | 작업자 재개 대기. 도착·정상 성공만 기존 SEARCH |
| `--depth-reason R` | `PAUSE(R)` → `WAIT(depth)` | FM AI가 위험을 판정하고 FM이 정지 명령을 보낼 때만 동작. 이유 번호·발신부·모델은 미정 |
| `--yield-wait 1` | `PAUSE(YIELD=5)` → `WAIT(yield)` | 통행 조정 뒤 `START(YIELD)`. 옆으로 피하는 동작은 없음 |

- 사람이 [다시 따라오기]를 누르면 `START(RESUMED)`를 보낸다. `blocked/depth/paused`만 이 명령으로 재개 절차를 시작한다. FM `manager.py`의 기존 재개 조건은 `wait_reason == paused`이므로 두 신규 사유를 수동 대기로 연결하거나 허용 목록을 늘려야 한다. YIELD 해제는 이 대기를 풀지 않는다.
- 위 세 옵션 중 하나라도 켜면 최초 등록 때의 비어 있지 않은 `person_id`와 발행 시각을 확인한다. 위 대기 상태들에서는 해당 START만으로 움직이지 않는다. START 다음에 FM AI가 **기존 카드**를 새로 확인해서 동일 ID의 `UPDATE(NONE)`와 유효한 방향·양의 거리를 보내야 한다. 재등록하지 않는다. STOP은 작업 종료다.
- `stamp`는 FM 발행 시각이다. ROS 시계를 맞추고 증가하는 시각으로 발행해야 한다. 0.6초를 넘긴 메시지, 미래 시각, 재전송은 재개에 쓰지 않는다. 과거 촬영 영상을 새로 발행한 것인지 Pinky만으로는 알 수 없으므로 FM·AI에서 재개 전 프레임과 결과를 버려야 한다.
- 별도 `--pursue-max-lin V`는 PURSUE 전진만 제한하고 전체 기한도 감속에 맞춘다. 번호와 속도는 임의로 정하지 않는다. 상세는 `SPEC_exceptions.md` 첫 절 참조.

## 요약: 바꾸자는 것

| # | 항목 | 명세 | 제안 |
|---|---|---|---|
| 1 | 놓쳤을 때 | AI 5프레임 못 찾음 → FM이 PAUSE(LOST) → Pinky 정지 | Pinky가 마지막 지점 이동·회전으로 다시 찾음, 실패하면 Pinky가 "놓침" 보고 |
| 2 | 못 찾았을 때 UPDATE | 안 보냄 | 0.2초마다 계속 보냄, **UPDATE + reason LOST** (5장) |
| 3 | Pinky → FM 상태 | 없음 | 상태 보고 메시지 추가 |
| 4 | reason | 로그용 | Pinky 동작 판단에도 씀 |
| 5 | 시각 | `stamp` = FM 보낸 시각 | 사진 찍은 시각도 |
| 6 | 거리 | Pinky가 LiDAR로 잼 | 사진 카드는 AI 거리 사용 |
| 7 | 카드 모드 | `mode: "follow"`만 | 사진 카드 구분 |
| 8 | 영상 부하 | 항상 초당 10장, 중단 중에도 AI 요청 | 필요할 때만 빠르게, 중단 중 AI 요청 생략 |
| 9 | `cmd_vel` | 언급 없음 | Nav2 하나, FM 이동과 추종은 순서로 나눔 |
| 10 | 다른 로봇 | 언급 없음 | FM에서 교통 정리, 추종 Pinky는 양보 정지 및 재개 |

---

## 1. 세 곳의 역할 📄

```
Pinky 카메라 ─UDP 영상─▶ FM 서버 ─HTTP 사진─▶ FM AI 서버
                           │      ◀ 찾음·θ·거리 ┘
                 follow_cmd│▲ 상태 보고 (➕ 제안)
                           ▼│
                       Pinky 제어
```

| | FM AI 서버 | FM 서버 | Pinky |
|---|---|---|---|
| 하는 일 | 사진에서 사람·카드 찾기, 추종자 등록(person_id), 같은 사람 확인, θ·거리 계산 | 작업 배정·호출지 이동, 영상 받아 0.2초마다 AI에 전달, AI 결과로 `follow_cmd` 만들어 보냄, 작업자 버튼 처리, 화면·LCD 갱신 | 카메라 영상 전송, θ·거리로 따라가기 (사진: Nav2, 사람: VFH), 놓치면 추격·회전 (제안), 장애물 정지·속도 상한, UPDATE 0.6초 끊기면 정지 |
| 판단 | 사람이 어디 있나 (찾음, θ, 거리, person_id) | 작업 상태 (등록 / 추종 / 추종 대기 / 완료), 무슨 명령 보낼지 | 어떻게 움직이나, 안전 |
| 받는 것 | 사진 (FM) | 영상 (Pinky), AI 결과, 작업자 조작 | `follow_cmd` |
| 주는 것 | 찾음·θ·거리 (FM) | 사진 (AI), `follow_cmd` (Pinky), 화면 상태 | 영상, ➕ 상태 보고 |

---

## 2. `follow_cmd` 📄

FM 서버 → Pinky, `/mate{N}/follow_cmd`, `farmmate_msgs/FollowCommand`,
Reliable, 추종 중 0.2초. (명세 [MF], 저장소 `FollowCommand.msg`, FM `ros_driver._follow`)

| 필드 | 뜻 |
|---|---|
| `robot_id` | 로봇 번호 |
| `action` | 1 START / 2 UPDATE / 3 PAUSE / 4 STOP |
| `reason` | 0 NONE / 1 LOST / 2 PAUSED / 3 FOUND / 4 RESUMED / (5 YIELD, 아래) |
| `person_id` | AI가 준 추종자 ID |
| `theta_deg` | 방향 (°, 정면 0, 왼쪽 +) |
| `distance_m` | 거리 (m, 카메라 추정) |
| `stamp` | FM이 보낸 시각 |

**5 YIELD (제자리 양보 정지):** FM 코드(`ros_driver.py`, `manager.py`)에는 이미 있는데
`FollowCommand.msg`에는 없음. FM 주석: "REASON_YIELD=5 추가 필요 (로봇 팀)".
→ Pinky는 상수가 없으면 5로 해석한다. 공유 메시지의 `uint8 REASON_YIELD=5` 추가는 FM·로봇 패키지 버전을 맞춘 뒤 협의한다. 이 변경에는 포함하지 않았다.

**왜 `cmd_vel`이 아니라 `follow_cmd`인가** 📄
- Pinky 모터(`pinky_bringup`)는 `cmd_vel`이 끊겨도 마지막 속도로 계속 감.
  와이파이가 끊기면 위험.
- 장애물 판단에 필요한 LiDAR·odom·Nav2가 Pinky 안에 있음.
- 사진→AI 지연이 0.5~1초라, 속도 계산은 Pinky가 초당 10~20번 하는 게 맞음.
- FM 이동(호출지·충전소)도 바퀴 속도가 아니라 Nav2 목표를 보내는 것과 같은 원칙.

---

## 3. reason: 같은 action, 다른 상황

📄 명세: reason은 "로그용".
✏️ 제안: **Pinky 동작을 가르는 데 씀.** action만으로는 구분이 안 됨.

| action | reason | 상황 | Pinky |
|---|---|---|---|
| PAUSE | LOST | 사람 놓침 | 다시 찾기 (제안) / 정지 (명세) |
| PAUSE | PAUSED | 작업자 [잠깐 멈춤] | **무조건 정지** |
| START | NONE | 처음 등록 끝 | 새 대상, 이전 기록 지움 |
| START | FOUND | 놓쳤다가 다시 찾음 | 같은 대상, 이어서 |
| START | RESUMED | 작업자 [다시 따라오기] | 추가 대기 옵션 사용 시 동일 카드 새 UPDATE 대기 |
| UPDATE | NONE | 찾음 | θ·거리로 FOLLOW |
| UPDATE | LOST | **못 찾음 (제안, 새 조합)** | PURSUE / SEARCH 계속 |
| PAUSE | YIELD | 다른 로봇이 지나가야 함 | 양보 옵션 사용 시 제자리 정지 |
| START | YIELD | 다른 로봇이 지나감 | 양보 대기에서만 동일 카드 새 UPDATE 대기 |

예시

```
사람이 코너 뒤로 사라짐
  action 3 (PAUSE), reason 1 (LOST), θ 0, 거리 0

작업자가 [잠깐 멈춤]
  action 3 (PAUSE), reason 2 (PAUSED), θ 0, 거리 0

처음 등록 끝
  action 1 (START), reason 0 (NONE), "p3", θ 4.0, 1.2m

코너 뒤에서 다시 보임
  action 1 (START), reason 3 (FOUND), "p3", θ -10.0, 1.5m

작업자 재개
  action 1 (START), reason 4 (RESUMED), "p3", θ 5.0, 1.3m
```

---

## 4. 놓쳤을 때 ✏️ (가장 중요한 제안)

**📄 명세 (지금 FM 코드: `LOST_N = 5`)**

| 시점 | FM 상태 | `follow_cmd` | Pinky |
|---|---|---|---|
| AI 못 찾음 1~4번 | 추종 | 안 보냄 | 0.6초 지나면 정지 |
| 5번 연속 | 추종 대기 (lost) | PAUSE(LOST) | 정지 |
| AI가 다시 찾음 | 추종 | START(FOUND) | 추종 |

→ 사람이 코너를 돌거나 잠깐 가려지면 **약 1초 만에 멈춤.**
AI는 계속 사진을 보지만 로봇이 서 있어서, 사람이 카메라 밖에 있으면 못 찾음.

**✏️ 제안**

| 시점 | FM 상태 | `follow_cmd` | Pinky |
|---|---|---|---|
| AI 못 찾음 | 추종 | UPDATE(LOST) | PURSUE: 마지막으로 본 지점으로 |
| 지점 도착 | 추종 | UPDATE(LOST) | SEARCH: 떠난 쪽으로 최대 360° 회전 |
| 회전 중 AI가 찾음 | 추종 | UPDATE θ·거리 | FOLLOW로 복귀 |
| 끝까지 못 찾음 | → 추종 대기 (lost) | Pinky가 "놓침" 보고 | WAIT (정지) |
| 대기 중 AI가 찾음 | 추종 | START(FOUND) | FOLLOW |

- 사람을 찾는 판단은 **여전히 AI 서버.** Pinky는 움직이기만 하고,
  찾았는지는 AI가 보낸 θ·거리로 앎.
- PURSUE·SEARCH는 별도 상태가 아니라 **추종의 일부** (끊기지 않게 하는 동작).
  FM 상태는 "추종" 그대로, 화면은 "추종자 찾는 중".
- 작업자 중단(PAUSED)은 명세 그대로 바로 정지.

**Pinky가 사라진 지점을 아는 방법**
- 마지막으로 **찾았을 때** 받은 θ·거리 + 그때 로봇 위치(odom)로 사라진 지점을
  **바닥의 고정된 점**으로 한 번 계산해 저장.
- 그 뒤 "못 찾음" UPDATE는 이 저장값을 덮어쓰지 않음.
- PURSUE 동안은 `distance_m`을 쓰지 않고, **odom으로 그 점까지 남은 거리**를 매번 계산.
  남은 거리 < 도착 기준(사진 0.06m, 사람 0.15m)이면 SEARCH.
  기본은 막히거나 시간 초과도 SEARCH. 사진 + FM에서 `--pursue-hold 1`이면 실패 시 WAIT(blocked).
- 마지막 거리가 아주 가까웠으면(사진 0.2m, 사람 0.5m 미만) 바로 SEARCH.
- PURSUE 중 다시 찾으면 그 자리에서 바로 FOLLOW (Nav2 이동 취소).
  FOLLOW 중 또 사라지면 새 사라진 지점을 계산해 다시 PURSUE.

코드 위치 (`fsm.py`)

| 변수 | 만드는 곳 | 내용 |
|---|---|---|
| `last_any` | `seen_at`, 찾을 때마다 | 그때 로봇 위치(odom), 방향 θ, 거리, 시각 |
| `last_full` | `seen_at`, 대상 전체가 화면 안일 때만 | 같은 내용 (더 믿을 만함) |
| `cx_hist` | `seen_at` | 최근 1초 대상 방향 → 떠난 쪽 |
| `goal` | `lost`, 놓친 순간 한 번 | 사라진 지점 (odom x, y). `last_full`이 3초 안이면 그것, 아니면 `last_any` |
| `side` | `lost` | SEARCH 회전 방향 |

`seen_at`은 한 곳(`step`)에서만 불림: 대상을 찾은 프레임마다.
`last_any`는 매번, `last_full`은 전체가 보일 때만 갱신.

**FM 쪽 변경 (FM 담당자 협의)**
- 지금 FM은 AI가 5번(약 1초) 못 찾으면 PAUSE(LOST)를 보냄 → Pinky가
  PURSUE·SEARCH 하다가도 1초 만에 멈춤.
- 이 규칙을 빼고, 못 찾아도 UPDATE를 계속 보냄 (5장).
- 놓침으로 인한 대기는 SEARCH까지 실패하고 "놓침"을 보고했을 때. 별도로 위 중단·양보 사유가 생기면 즉시 대기한다.
- Pinky는 두 방식을 다 받음: PAUSE(LOST)가 오면 정지 (FM 안 바꿨을 때),
  "못 찾음" UPDATE가 오면 PURSUE.

---

## 5. 못 찾았을 때 UPDATE ✏️

- 📄 명세: AI가 찾았을 때만 UPDATE. 0.6초 넘게 없으면 Pinky 정지.
- ✏️ 제안: 못 찾아도 0.2초마다 UPDATE.
- 이유: 안 보내면 Pinky가 "사람이 안 보임"과 "통신 끊김"을 구분 못 함.
  둘 다 0.6초 뒤 정지가 됨.
- **"못 찾음" 표시 (정함): UPDATE + reason LOST.** msg를 안 바꿈.
  - PAUSE(LOST) = 멈춰 / UPDATE(LOST) = 계속 찾는 중 → 구분됨.
  - `theta_deg`, `distance_m`에는 **마지막으로 찾았을 때 값**을 넣음.
    `distance_m`은 계속 "대상까지 거리" 뜻 유지 (Pinky는 이미 저장한 값을 씀).
  - 검토했던 다른 방법: 거리 0 (뜻이 섞임), `bool found` 추가 (msg 수정 필요).


---

## 6. Pinky → FM 상태 보고 ➕

- 📄 명세: 없음.
- ➕ 제안: Pinky 추종 상태를 FM에 보고. FM이 화면 표시, 놓침 판단에 씀.

| Pinky 보고 | 언제 | FM 상태 | 화면 |
|---|---|---|---|
| WAIT | START 전, PAUSE·STOP 받은 뒤 | 등록 중 / 추종 대기 / 완료 (FM 그대로) | FM 그대로 |
| FOLLOW | 따라가는 중 | 추종 | 추종 중 |
| PURSUE / SEARCH | 사람 놓친 뒤 찾는 중 | 추종 | 추종자 찾는 중 |
| 놓침 (WAIT + wait lost) | SEARCH 실패, 한 번 | 추종 대기 (lost) | 추종자를 놓쳤어요 |

**WAIT 이유 (`follow_status`의 wait, reason은 세부 설명)**

| wait | 원인 |
|---|---|
| idle | START 전 |
| no_target | 추종 명령 후 유효한 대상 대기 |
| blocked | 자동 추격 실패, 작업자 재개 필요 |
| depth | FM 위험 정지, 작업자 재개 필요 |
| yield | FM 양보 정지, FM 양보 해제 필요 |
| paused | PAUSE(PAUSED) 받음 |
| lost_fm | PAUSE(LOST) 받음 (FM이 놓침 판단, 명세 방식) |
| stopped | STOP 받음 |
| stale | 0.6초 넘게 `follow_cmd` 없음 |
| **lost** | SEARCH 실패 (Pinky 판단) → FM이 추종 대기로 |

FM → Pinky 쪽의 UPDATE(LOST)와 별개로, 낭떠러지·턱 경고를 사용할 경우 PAUSE의 새 이유 번호를 합의해야 한다.

**순서:** FM이 `follow_cmd` 보냄 → Pinky 판단 → 상태가 바뀌면 `follow_status` 보냄.

- 방향이 반대라 `follow_cmd`와 **다른 토픽**: `follow_cmd` = FM → Pinky,
  `follow_status` = Pinky → FM. 이름은 팀 규칙(`/mate{N}/…`)을 따름.
- UDP가 아니라 ROS2 토픽 (다른 Pinky → FM 보고 `robot_pose`, `robot_event`,
  `move_status`와 같은 방식). FM `ros_driver.py`에 구독 추가 필요.
- 지금 Pinky 쪽 임시 구현: `/mate{N}/follow_status`, `std_msgs/String` JSON,
  바뀔 때만.
  `{robot_id, state, wait, reason, bearing_deg, distance_m, x, y, yaw, t}`
- 정할 것: 새 msg(`FollowStatus.msg`) / JSON, 주기, 필드, 좌표(odom / map).

---

## 7. 사진 찍은 시각 ➕

- 📄 명세: `stamp` = FM이 `follow_cmd`를 보낸 시각.
- ➕ 제안: 사진 찍은 시각도 전달 (UDP 헤더 또는 `follow_cmd`).
- 이유: 사진 → FM → AI → FM → Pinky 사이 0.5~1초. 그동안 로봇이 돌았으면
  θ가 어긋남. 찍은 시각을 알면 Pinky가 그때 방향으로 보정.

---

## 8. 거리 출처, 사진 카드 모드 ✏️

- 📄 명세: "로봇이 θ 방향으로 돌며 **LiDAR로 거리를 잰다**", `mode: "follow"`.
- ✏️ 사진 모드(맵 위 농부 카드 9.1cm):
  - LiDAR는 바닥에서 12.5cm 높이 한 줄만 봄 → **카드는 LiDAR에 안 잡힘**.
  - 그래서 카드는 **AI 거리**를 써야 함. 카드 높이 0.091m로 계산해야 맞음.
  - AI 요청에 사진 카드 모드 구분 필요.
- ❓ AI 서버 모델이 카드를 인식하는지, 거리를 카드 크기로 계산하는지.

참고 (지금 Pinky 코드의 계산): 거리 = 대상 높이 × 634 ÷ 박스 높이(px),
640×480, 사람 1.7m / 카드 0.091m.

---

## 9. 영상 흐름과 부하 ✏️

**📄 지금 (명세 + FM 코드)**

| 구간 | 언제 |
|---|---|
| Pinky → FM 영상 | 항상 (명세 초당 10장) |
| FM → AI | 등록·추종·추종 대기 중 0.2초마다 |
| 작업자 중단 중 | AI에 보내지만 결과는 버림 (`track_result`: paused면 return) |

인식 시작 = 호출지 도착 후 "등록 중"부터 (`_arrived` → REGISTERING).

**부담 (추정, 실측 아님)**
- 640×480 JPEG 한 장 약 30~50KB × 초당 10장 ≈ 로봇 1대당 0.3~0.5MB/s, 항상.
  로봇 4대 + CCTV면 와이파이 부담이 큼.
- AI 요청은 추종 관련 로봇 1대당 초당 5장. 바쁘면 429로 거절됨.

**✏️ 제안**
- A. 필요할 때만 빠르게 보내기: 평소는 아주 느리게(화면 확인용), 등록·추종·순찰 때만 빠르게.
  FM → Pinky "영상 속도" 명령 필요 (명세에 없음).
  웹에서 늘 영상을 보는 기능이 있으면 끄지 말고 느리게.
- C. 작업자 중단 중에는 AI 요청 생략, 재개(START RESUMED) 후 다시.
- B. (필요하면) 해상도·화질 낮추기. 카드 인식률 시험 후.
- 값(평소 초당 몇 장, 해상도)은 측정 후 정함.

---

## 10. `cmd_vel` 충돌 ➕

- 📄 명세: 언급 없음.
- 문제: 팀 Nav2(`pinky_navigation/launch/navigation_launch.xml`)는 출력을
  `/mate{N}/cmd_vel`로 바로 보냄. 추종 프로그램도 `cmd_vel`을 냄.
  둘이 동시에 내면 로봇이 두 명령 사이에서 덜컥거림.
- ➕ 제안
  - **Nav2는 팀 것 하나만** 씀. 사진 모드 추종도 팀 Nav2에 목표만 보냄.
  - **FM 이동과 추종은 순서로 나눔:** 추종 중(START~STOP)에는 FM이 그 로봇에
    Nav2 이동을 안 보냄. 추종 프로그램은 START 전·STOP 뒤에 `cmd_vel`을 안 냄.
  - 추종 프로그램도 `/mate{N}` 이름표를 씀.
- 정할 것: Pinky 안전 검사(정면 정지, 회전 검사, 속도 상한)를 팀 Nav2 출력에도
  걸지 (`cmd_vel_nav` → 안전 검사 → `cmd_vel`).

---

## 11. 다른 로봇 ➕

- 📄 명세: 언급 없음.
- 문제 1: LiDAR 높이(12.5cm)에는 다른 Pinky의 LiDAR 본체(지름 약 5.6cm)만 보임.
  실제 몸(폭 약 15cm)보다 좌우 약 4.9cm 작게 보여서 Nav2가 바짝 붙음 → 옆 충돌.
- 문제 2: 25cm 통로에서 다른 Pinky가 길을 막으면 추종이 끊김.
- 12-16 결정: 다른 로봇의 통행·우회 경로 판단은 FM에서 한다. 추종 로봇에 다른 로봇의 크기·위치 전달, 가상 장애물, 수동 조작은 추가하지 않는다.
- 📄 이미 FM에 있는 것: 운반·순찰 로봇이 추종 로봇에 0.9m(`YIELD_R`) 안으로 오고
  추종 로봇이 그 길 위에 있으면 `PAUSE(YIELD)`, 지나가면 `START(YIELD)`.
  양보 옵션 사용 시 Pinky는 제자리에서 멈춘다. 통로가 좁아 옆으로 지나갈 수 없으면 FM이 우회 등을 판단해야 한다.

---

## 12. 아직 없는 것 · 확인할 것 ❓

| # | 무엇 | 상태 | 담당 |
|---|---|---|---|
| 1 | 카메라 전송 `cam_udp.py` | **mate3 `~/mate3/cam_udp.py`에 있음** (12-09, FM 형식, 기본 초당 10장). 저장소에는 없음 → 올려야 함. 로봇마다 포트 다르게 | Pinky |
| 2 | Pinky `follow_cmd` 받는 코드 | **12-15 구현** (`fms_link.py`, `--fms N`): θ·거리로 추종, UPDATE(LOST)·PAUSE(LOST) 둘 다 처리, `follow_status` 보고. 로봇 없이 가짜 FM 서버로 시험 통과, 실제 로봇 시험 전 | Pinky |
| 3 | 추종 모델 서버 `/follow/register`, `/follow/track` | AI 서버(`feat/ai-server_v3-pipeline`)는 `FOLLOW_AI_URL`로 넘기기만, 없으면 503. 명세대로 된 서버 없음 | AI 담당 |
| 4 | 영상 초당 장수 | 명세·`cam_udp.py` 10장 / FM README 2장 (옛 값 추정) → 일단 10장, 측정 후 조정 | FM |
| 5 | 중단 중 AI 요청 | 결과를 버리는데 계속 보냄. 일부러인지 | FM |
| 6 | `REASON_YIELD=5` | FM은 쓰는데 msg에는 없음. Pinky는 5로 대체, 공통 상수 추가는 협의 후 | FM + Pinky |
| 7 | AI 처리량 | AI 서버(192.168.15.114:8200) 12-15 꺼져 있음, `--workers 1`. 모델별 한 장 처리 시간 측정 필요 | AI 담당 |
| 8 | 4~11번 제안 반영 | 협의 후 | FM + Pinky |

---

## 13. AI 처리량 ❓

**우리 코드에 필요한 AI 결과 속도: 최소 초당 3장, 권장 5장 (FM 기본 0.2초 그대로).**
- 연동은 **사진 모드만** 씀 (12-15 결정). 사진 모드는 혼자 돌 때도 Nav2 때문에 초당 2~3장이었음 → 초당 5장이면 충분, FM 주기 변경 요청 없음.
- 0.5초(`grace_s`) 못 보면 놓침 판단 → 0.2초 간격이면 한 번 빠져도 버팀.
- 혼자 모드 실측 (12-10, mate5, 로봇 안 YOLO): 보통 **초당 11~15장**
  (사진 나이 약 85ms), 부하 클 때 초당 5장 (가끔 0.4~0.9초 멈춤).
- 초당 5장이면 갱신 횟수는 혼자 모드의 절반. 로봇이 느려서(전진 5~8cm/s,
  회전 0.3rad/s) 0.2초 동안 1~1.6cm, 3.4°만 움직임 → 횟수는 충분.
  **문제는 횟수보다 지연(14장).**

- FM은 로봇마다 마지막 사진 한 장만 들고, 로봇마다 답을 기다리는 요청은 하나.
  AI가 느리면 중간 사진은 **버려짐(누락)**, 쌓이지 않음.
  지연은 안 늘지만 그 로봇의 갱신 횟수가 줄어듦 (추종이 굼떠지고, 0.6초 넘으면 Pinky 정지).
- 기능마다 장수가 달라도 FM 구조상 가능. 다 처리되는지는 AI 컴퓨터 성능.
- 계산: GPU 하나면 `Σ(초당 장수 × 한 장 ms) < 1000ms`, 여유를 두려면 700ms 이하.
- 필요한 값: GPU 종류, 모델별(추종·딸기·주행) 한 장 처리 시간 (다른 모델 끈 채로 따로 측정).
- 우선순위: 바쁠 때 주행 > 추종 > 딸기처럼 정할지 협의.

---

## 14. 지연 타임라인 (사진 한 장 → 상태 보고) ❓

1칸 = 10ms (짧은 구간은 최소 2칸). 시간은 **추정**, ⑤는 **가정값**. 실측 필요.

```
사람 모드 (약 330ms + AI)
|1--|2|3--------|4|5----|6|7|8|9|10|

사진 모드 (약 580ms, Nav2 목표 대기 포함)
|1--|2|3--------|4|5----|6|7|8|9------------------------|10|

비교: 혼자 모드 실측 (12-10)
|1------|2|   약 85ms (촬영+YOLO, 로봇 안)
```

| # | 구간 | 어디 | 시간 | 비고 |
|---|---|---|---|---|
| 1 | 촬영 + JPEG 압축 | Pinky `cam_udp.py` | 약 40ms | 사진 나이 최대 0.1초 (초당 10장) |
| 2 | UDP 전송 (약 30조각) | 와이파이 | 약 20ms | 조각 하나 빠지면 그 사진 버림 |
| 3 | AI 보낼 차례 기다림 | FM | 0~200ms (평균 100) | **버려짐:** 마지막 한 장만 보관 |
| 4 | HTTP 전송 (사진 base64) | FM → AI | 약 20ms | |
| 5 | 사람 찾기·확인, θ·거리 | AI | **모름 (60ms 가정)** | **병목 후보:** 느리면 3에서 더 버려짐 |
| 6 | 응답 + FM 판단 | AI → FM | 약 20ms | |
| 7 | `follow_cmd` 전송 | FM → Pinky (ROS2) | 약 20ms | `stamp` = 여기 시각 |
| 8 | Pinky 다음 주기까지 | Pinky | 0~50ms | 주기 아직 안 정함 |
| 9 | 판단 → `cmd_vel` | Pinky | 약 5ms | **사진 모드: Nav2 목표 0.5초에 한 번 → 0~500ms** |
| 10 | `follow_status` 전송 | Pinky → FM | 약 20ms | 상태 바뀔 때만 |

- **가장 큰 구간:** 사진 모드 9 (Nav2 목표 간격 `nav_period` 0.5초) → 우리 쪽에서 줄일 수 있음.
- **그다음:** 3 (FM 0.2초 주기) → FM 주기를 줄이면 평균 대기 감소, 대신 AI 부하 증가.
- **모르는 것:** 5 (AI 처리) → AI 서버 측정 필요.
- 와이파이 구간(2, 4, 7, 10)은 각 약 20ms로 작음 (노트북 → AI 컴퓨터 ping 27ms 실측).
- 사진 찍은 시각(7장)을 받으면 1~7 동안 로봇이 돈 만큼 θ를 보정할 수 있음.

---

## 부록: Pinky 쪽 상태 (참고)

| Pinky | 설계 상태 | 움직임 |
|---|---|---|
| WAIT | 등록 중 / 추종 대기 | 정지 |
| FOLLOW | 추종 | θ·거리로 따라감 (사진: Nav2로 카드 25cm 앞까지, 사람: 장애물 피하며) |
| PURSUE | 추종 (제안) | 마지막으로 본 지점으로 |
| SEARCH | 추종 (제안) | 제자리 회전 |

안전 (항상): 센서 끊김·정면 장애물 정지, 제자리 회전 충돌 검사, 속도 상한
(전진 0.10m/s·회전 0.5rad/s 넘는 설정은 실행 거부), UPDATE 0.6초 끊기면 정지.
