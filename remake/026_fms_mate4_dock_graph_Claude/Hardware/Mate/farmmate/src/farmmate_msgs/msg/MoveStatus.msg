# [MS] 이동 상태 — 로봇 → FM, /mate{N}/move_status, 일이 생길 때 (Reliable)
uint8 ACCEPTED=1                   # 명령 받음 (움직이기 시작)
uint8 PASSED=2                     # node 를 지남 (마지막 노드 전의 노드마다)
uint8 ARRIVED=3                    # MOVE 의 마지막 node 에 섬
uint8 DONE=4                       # DOCK_IN · DOCK_OUT 끝 (node = 마지막 nodes)
uint8 FAILED=5                     # 못 함 (message 에 이유). FM 이 2초 뒤 다시 보낸다

uint8   robot_id
uint32  cmd_no                     # 받은 MoveCommand 의 cmd_no
uint8   state                      # 위 ACCEPTED ~ FAILED
string  node                       # 지난 · 선 노드 이름
string  message                    # FAILED 이유, 평소 ""
builtin_interfaces/Time stamp
