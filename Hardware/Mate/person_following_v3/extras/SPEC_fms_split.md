# FMS 연동: 코드 나누기 (방식 A, 12-15)

방식 A = **사람 인식은 FM AI 서버, 추종 동작 판단·이동은 Pinky,
Pinky가 자기 상태를 FM에 보고.**

근거
- 명세: Confluence Interface Specification v14 (12-08),
  System Architecture / State Diagram / Sequence 4-1·4-2 그림
- 저장소: fms_repo_2 main `c9f662c` (12-15),
  AI 브랜치 `feat/ai-server_v3-pipeline`,
  팀원 브랜치 `feature/person-following-v2`
- 아직 코드는 안 바꿈. 아래는 나누는 계획.

```
Pinky 카메라 ─UDP─▶ FM 서버 ─HTTP─▶ FM AI 서버
                      │   ◀─ 찾음, θ, 거리 ─┘
                      │ follow_cmd (0.2초)
                      ▼
Pinky: FOLLOW / PURSUE / SEARCH
  └─ 상태 보고 ─▶ FM 서버 (화면)
```

---

## 1. FM AI 서버로 가는 것 (① 사람이 어디 있나)

AI 서버가 이미 자기 모델이 있으면 **참고용**.
없으면 이 코드를 옮겨 쓰면 됨.

| 코드 | 하는 일 | AI 서버에서 |
|---|---|---|
| `main.py` 감지 줄 (`model.detect` + 가로세로 필터) | YOLO로 사람 박스, 넓은 박스 버림 | 사람 박스 찾기 |
| `ncnn_adapter.py` | YOLO26n 실행 (팀원 코드) | 서버 모델로 대체 가능 |
| `fsm.find` | 처음 잠금(1명·전신), 다시 잡기(옷 색) | `/follow/register`, `/follow/track` 판단 |
| `vision.full_view` | 박스가 화면 안에 다 들어왔나 | 등록·재잠금 조건 |
| `vision.iou`, `vision.same_target` | 프레임 사이 같은 박스 잇기 | 추적 |
| `vision.appearance`, `vision.appearance_dist` | 상의·하의 색으로 같은 사람 확인 | person_id 유지 |
| `vision.observe` | 박스 → 방향 θ, 거리 | 응답 `theta_deg`, `distance_m` |
| `fsm.seen_at` 중 색 갱신 부분 | 조명 변화에 맞춰 기억한 색 조금씩 갱신 | 추적 |

**AI 서버에 같이 알려 줄 값**
- 카메라 초점거리 634px, 640×480, 상하좌우 반전 (Pinky 카메라)
- 거리 = 대상 높이 × 634 ÷ 박스 높이px
  - 사람 1.7m, **사진 카드 0.091m** (카드 모드 필요)
- 박스 버림: 가로÷세로 > 0.8 (사진), 9 (사람)
- 신뢰도: 잠금 0.35 / 추적 0.25 (사진), 0.25 / 0.15 (사람)
- 옷 색 기준 15 (같은 사람 4~10, 다른 것 25+)

---

## 2. Pinky에 남는 것 (② 어떻게 움직이나)

| 코드 | 하는 일 | 바뀌는 점 |
|---|---|---|
| `fms_link.py` | `follow_cmd` 받기, 상태 보고 | **θ·거리를 FSM에 넣도록 고침** |
| `fsm.seen_at` | 본 위치 기록 (사라진 지점 계산용) | 박스 대신 θ·거리 |
| `fsm.lost` | 놓침 → 사라진 지점, 찾을 쪽 | 그대로 |
| `fsm.follow` | 사진: Nav2 목표 / 사람: VFH | 그대로 |
| `fsm.pursue` | 사라진 지점까지 (Nav2 / VFH) | 그대로 |
| `fsm.search` | 제자리 회전 (Nav2 Spin) | 그대로 |
| `fsm.guard` | 안전 (센서 끊김, 정면, 회전 검사) | 그대로 |
| `fsm.step` | 한 주기 흐름 | 입력이 박스 → θ·거리 |
| `fsm.reset` | 서버 시작·정지 | 그대로 |
| `vision.command` | 박스 높이·중심 → 속도 | **θ·거리 버전으로 새로 씀** (도착 = 거리 ≤ 멈출 거리) |
| `vision.wrap`, `clamp` | 각도·범위 | 그대로 |
| `sensors.py` 전부 | LiDAR, odom, 회전 검사 | 그대로 |
| `nav.py` 전부 | Nav2 목표·Spin | 그대로 |
| `vfh.py` | 사람 모드 회피 | 그대로 |
| `config.py` | 옵션 | 카메라·YOLO 옵션은 `--fms`에서 안 씀 |
| `main.py` | 실행 | `--fms`면 카메라·YOLO 끄고 서버 입력으로 |
| `recorder.py`, `viewer.py` | 터미널·화면 | 화면은 카메라가 없으니 글자만 |
| `run_log.py` | 실험 기록 (git 제외) | 그대로 |
| `nav_map.launch.py`, `nav_map.yaml` | 맵·AMCL·Nav2 | 그대로 |
| **새로 만듦: 카메라 전송** | 카메라 → UDP 5000 (Camera Controller) | 명세의 `cam_udp.py`, 저장소에 없음 |

`--fms` 없이 실행하면 지금처럼 Pinky 혼자 (실험용).

---

## 3. FM 서버로 가는 것

우리 코드가 옮겨 갈 건 없음. **FM 쪽 로직 변경**만 필요 (4번 표).

---

## 4. 명세에 없는 것 (담당자와 정할 것)

| # | 내용 | 지금 명세 | 필요한 것 |
|---|---|---|---|
| 1 | Pinky → FM 추종 상태 보고 | 없음 | 상태(FOLLOW/PURSUE/SEARCH/놓침) 메시지. 지금 임시: `/mate{N}/follow_status` JSON |
| 2 | 놓침 판단 | AI 5프레임 못 찾음 → FM이 PAUSE(LOST) → 정지 | **Pinky가 추격·찾기 후 "놓침" 보고 → 그때 추종 대기** |
| 3 | 못 찾았을 때 UPDATE | 안 보냄 (Pinky는 0.6초 뒤 정지) | 못 찾아도 0.2초마다 UPDATE, `distance_m = 0` = 못 찾음 |
| 4 | 사진 찍은 시각 | `stamp` = FM 보낸 시각 | 사진 시각도 전달 (지연 0.5~1초 보정) |
| 5 | 거리 출처 | "로봇이 LiDAR로 잰다" | 카드(9.1cm)는 LiDAR 높이(12.5cm)보다 낮아 못 잼 → **AI 거리 사용, 카드 크기로 계산** |
| 6 | 카드 모드 | `mode: "follow"`만 | 사진 카드 추종 구분 (대상 높이 0.091m) |
| 7 | 화면 문구 | 추종 중 / 추종자 찾는 중 | PURSUE·SEARCH = "찾는 중", 놓침 = 추종 대기 |
| 8 | 사진 속도 | 명세 초당 10장, FM README 초당 2장 | 어느 쪽인지 |
| 9 | 다른 로봇 위치 | 없음 | 다른 Pinky 위치·크기를 각 로봇에 (LiDAR엔 작게 보임, 예외 4번) |
| 10 | 길 막힘·교통 정리 | 없음 | 막은 게 로봇인지 / 양보 (예외 3번) |

---

## 5. 아직 구현 안 된 것 (저장소 확인, 12-15)

| # | 무엇 | 담당 | 상태 |
|---|---|---|---|
| A | Pinky의 `follow_cmd` 받는 코드 | Pinky | 저장소에 없음 → **우리 `fms_link.py`** (θ·거리 연결만 추가) |
| B | 카메라 UDP 전송 `cam_udp.py` | Pinky (Camera Controller) | 명세에 이름만, **모든 브랜치에 없음** → 만들어야 함 |
| C | 추종 모델 서버 (`/follow/register`, `/follow/track`) | FM AI | AI 서버는 `FOLLOW_AI_URL`로 넘기기만 함. 팀원 브랜치 API(`/api/sessions` 등)는 경로가 다름 → **명세대로 된 서버 없음** |
| D | Pinky 상태 보고 받기·화면 | FM / Web | 없음 (4번 #1) |
| E | 못 찾아도 UPDATE, 놓침 판단 이동 | FM | 없음 (4번 #2, #3) |

**우리가 만들어 붙일 것:** A, B, θ·거리용 `vision.command`.
**C는 AI 담당자와 상의:** 담당자가 안 만들면 1번 표 코드로 우리가 만들 수 있음.

---

## 6. 정할 값 (아직 안 정함)

- 상태 보고 주기 (바뀔 때만 / 0.5초)
- 못 찾음 표시 방법 (`distance_m = 0` / 새 필드)
- θ·거리로 도착 판단할 멈출 거리 (지금 사진 0.25m, 사람 약 3.0m)
