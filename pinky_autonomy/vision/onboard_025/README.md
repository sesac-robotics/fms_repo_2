# onboard_025 — 비켜 가기용 비전 주행 노드 (로봇)

won5 025 온보드 주행(`path_follow_onboard.py --short-test-state AUTO --lidar-guard`)을 mate4 `~/path_follow_025`에서
그대로 옮겨 왔다(12-17 jiu). 오케스트레이터(move_node)가 라이다로 선 뒤 비켜 갈 때 씀. 실행은 `operator/run_025_orch.sh`.

- 모델: `../to_robot/path_v4.onnx` (같은 파일, 여기엔 두지 않음)
- 원본과 다른 점: `path_follow_onboard.py` 에 `--idle` · `--warm-topic` · `--warm-timeout` 만 더함. 옵션을 안 주면 025 그대로.

## --idle (12-17)

025 는 주행 허가가 없어도 새 영상마다 모델을 돌렸다(로봇 CPU 를 늘 씀 → 12-16 19:28 · 19:38 영상 지연으로 비켜 가기 실패).
`--idle` 이면:

| 신호 | 비전 노드 | 상태 |
|---|---|---|
| 없음 | 영상 변환 · 추론 안 함, 0.1초마다 쉼 | `IDLE (쉼 …)` 0.5초마다 |
| `/path_follow/warm` (Bool 하트비트, 1초) | 추론만 (영상 · 판단을 채움), 주행 안 함 | `PAUSED …` |
| `/path_follow/enable` (Bool 하트비트, 1초) | 주행 (025 그대로) | `WAITING` → `DRIVING …` |

오케스트레이터는 라이다로 서서 비켜 가기를 기다리는 동안(`obstacle_wait` 2초) warm 을 보내고, 비켜 갈 때 enable 을 보낸다.
warm 없이 바로 enable 이 와도 025 의 "출발 후 새 영상 대기(WAITING)"로 시작한다(예전 오케스트레이터와 호환).

가짜 ROS 시험(사진 한 장, 0–3s 없음 → 3–6s warm → 6–9s enable → 9–12s 없음): 추론 수 0 · 20 · 20 · 6(허가 끊긴 뒤 1초),
`--idle` 없으면 20 · 20 · 18 · 20 (원본 025 와 같음). warm 없이 enable 만이면 WAITING 약 1.5초 뒤 DRIVING.
