# AI 작업 안내 (AGENTS.md)

AI 도구(Codex · Claude Code 등)가 이 저장소에서 작업할 때 먼저 읽는다. 사람이 읽어도 된다.

## 꼭 지킬 것

### 1. 로봇 그래프 주행(`drive_mode: path`)에는 관제가 모퉁이 노드를 빼면 안 된다 — `FM_SKIP_CORNER=0`

- 관제(`Servers/FM/manager.py` `_send_nav`, trace `SKIP_CORNER`)는 기본으로 지나가는 모퉁이 노드 일부를 로봇에 보내지 않는다.
  - 그 노드에서 다음 노드를 보면 바구니가 벽에 닿을 때다.
  - Nav2(NavigateThroughPoses)가 그 앞에서부터 알아서 둥글게 꺾게 하려는 것이다.
- 로봇 `move_node`가 `drive_mode: path`(`Hardware/Mate/pinky_autonomy/operator/move_config.yaml`)면 **받은 노드를 이어 모퉁이 호 경로**를 만든다.
  - 노드가 빠지면 앞뒤 노드를 곧게 이어 모퉁이를 질러가는 경로가 된다(예: CA2 → R4가 N3를 건너뜀).
- 그래서 path 로봇을 쓰는 관제는 `FM_SKIP_CORNER=0`으로 켠다.
  - 로봇도 이웃이 아닌 노드 사이를 자기 그래프로 채운다(`move_core.fill_skipped`, 로그에 '채움'). 하지만 관제와 로봇 그래프가 다르면 틀릴 수 있으니 관제에서 막는 게 맞다.
- 관제 · 로봇 어느 쪽이든 **노드를 빼거나 합치는 코드를 고칠 때 이 규칙을 확인한다.**
- 자세한 내용: `Servers/FM/README_followpath.md` 1절, 계획: `Hardware/Mate/pinky_autonomy/PLAN_followpath_2026-12-16.md`.
