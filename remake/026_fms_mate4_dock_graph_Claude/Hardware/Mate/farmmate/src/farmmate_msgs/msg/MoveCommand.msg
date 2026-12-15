# [MC] 이동 명령 — FM → 로봇, /mate{N}/move_cmd, 구간마다 (Reliable)
# FM 이 교통(노드 예약 · MAPF)을 보고 예약된 노드 1 ~ 2개씩 보낸다. 주행(Nav2) · 도킹은 로봇이 알아서 한다
# 새 명령이 오면 앞 명령은 버리고 새 것을 따른다 (MOVE → MOVE 는 멈추지 말고 이어서)
uint8 MOVE=1                       # nodes 를 순서대로 지나 마지막 노드에 선다
uint8 DOCK_IN=2                    # nodes 앞쪽(접근 노드)을 지나 마지막 = slot_id 칸 좌표로 들어간다 (예 [SA_M, S10])
uint8 DOCK_OUT=3                   # slot_id 칸에서 나와 nodes[0](칸 앞 길 노드) 에 선다
uint8 STOP=4                       # 그 자리에 선다 (nodes 비움)

uint8     robot_id                 # 1 ~ 4
uint32    cmd_no                   # 명령 번호 (계속 늘어남). 로봇은 MoveStatus 에 그대로 넣는다
uint8     type                     # 위 MOVE ~ STOP
string[]  nodes                    # 노드 이름 순서 ["S1", "S2"]
float32[] x                        # 노드 좌표 (m, map) — nodes 와 길이 같음
float32[] y
float32[] yaw                      # 노드에서 바라볼 방향 (rad, 다음 노드 쪽)
string    slot_id                  # DOCK_IN · DOCK_OUT 의 칸 이름 ("PAD_3"), 아니면 ""
builtin_interfaces/Time stamp
