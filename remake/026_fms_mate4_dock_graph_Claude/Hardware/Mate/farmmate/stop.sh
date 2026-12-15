#!/bin/bash
# 로봇 끄기 (다른 창에서): start.sh 창에서 Ctrl+C 한 것과 같다 → bringup 이 모터 토크를 풀고 정상 종료.
#   ~/mateN/stop.sh
# 강제 종료(kill · pkill 기본값)로 bringup 을 죽이지 말 것: 모터 토크가 안 풀려 잠기고, 다음에 켤 때 포트가 꼬인다.
P="sllidar_node|pinky_bringup/bringup|bringup_robot.launch|component_container|report_node|robot_state_publisher|joint_state_publisher|farmmate_bringup/start_mate|path_follow_onboard.py"
running() { pgrep -f "$P" >/dev/null; }
running || { echo "켜진 것 없음"; exit 0; }
echo "끄는 중 (최대 25초)…"
pkill -TERM -f "farmmate_bringup/start_mate"                      # start.sh 가 받아서 하위 프로그램에 Ctrl+C 를 보내 차례로 끈다 (최대 15초)
for i in $(seq 1 25); do running || break; sleep 1; done
if running; then                                                  # start.sh 없이 따로 켜진 것들 (원래 bringup 등)
  pkill -INT -f "$P"; sleep 8; pkill -KILL -f "$P"; sleep 1
  echo "모터 토크 끄기 (정상 종료가 안 된 경우)"
  python3 -c "
from dynamixel_sdk import PortHandler, PacketHandler
p = PortHandler('/dev/ttyAMA4'); h = PacketHandler(2.0)
if p.openPort() and p.setBaudRate(1000000):
    for i in (1, 2): print('  모터', i, '토크 끔' if h.write1ByteTxRx(p, i, 64, 0)[0] == 0 else '응답 없음')
    p.closePort()" 2>&1 | tail -2
fi
running && { echo "아직 남은 것:"; pgrep -af "$P" | cut -c1-120; } || echo "다 꺼짐"
