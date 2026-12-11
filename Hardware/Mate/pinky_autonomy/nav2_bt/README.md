# nav2_bt — Nav2 BT (제자리 회전 없음)

로봇의 `~/nav2_bt_no_spin/` 에 그대로 복사합니다. Nav2 설정(`~/mateN/test/nav2_custom_back_04.yaml`)이 이 경로를 읽습니다.

```yaml
default_nav_to_pose_bt_xml: "/home/pinky/nav2_bt_no_spin/nav_to_pose_no_spin.xml"
default_nav_through_poses_bt_xml: "/home/pinky/nav2_bt_no_spin/nav_through_poses_no_spin.xml"
navigators: ["navigate_to_pose", "navigate_through_poses"]
```

| 파일 | 쓰는 곳 |
|---|---|
| `nav_to_pose_no_spin.xml` | 가서 서기 (NavigateToPose) — 칸 앞, DOCK_OUT 뒤 접근 노드 등 |
| `nav_through_poses_no_spin.xml` | 지나가기 (NavigateThroughPoses) — FM MOVE 의 경유 노드 (move_core `nav_through`) |

## 2026-12-11 지나가기 BT 변경

FM `MoveCommand` 는 경유/목표를 따로 표시하지 않고, MOVE 의 마지막 노드 = 목표(섬), 그 앞 = 경유(지나감).
오케스트레이터가 이어진 경유 노드를 NavigateThroughPoses 한 번으로 보냅니다.

- `RemovePassedGoals radius` 0.7 → **0.15** — 노드 간격이 15~40cm 라 0.7m 면 경유 노드를 건너뜀.
  너무 작으면 경유 지점을 비켜 지났을 때 되돌아가므로 그럴 땐 0.2 로.
- `RemovePassedGoals` 를 `RateController` 밖으로 (매 틱 검사). 예전엔 3초마다라 그사이 지나친 노드를 놓침
- 경로 다시 계산 0.333Hz → 1Hz (가서 서기와 같음)

바꾼 뒤에는 `start.sh` 를 다시 켜야 적용됩니다 (Nav2 가 켤 때 읽음).
