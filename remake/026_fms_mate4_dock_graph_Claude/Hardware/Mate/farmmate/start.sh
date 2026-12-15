#!/bin/bash
# mateN 켜기: bringup(모터 · 라이다 · 배터리) + Nav2 + 보고 노드, 모두 /mateN 이름표.  끄기: Ctrl+C
#   ~/mateN/start.sh          주행 (Nav2, 지도 MAP).  끄기: 이 창에서 Ctrl+C, 또는 다른 창에서 ~/mateN/stop.sh
#   ~/mateN/start.sh slam     지도 만들기 (SLAM). 키보드로 몰고 PC 에서 저장 (pc/slam.sh)
#   START_POSE="0.5 2.3 -1.57" ~/mateN/start.sh   이번만 다른 자리에서 시작 (지도 m, rad)
# 처음 한 번:  cd ~/mateN && ./build.sh
# 로봇마다 다른 값은 mate.env 한 파일.  Pinky 원본(~/pinky_pro)은 그대로 쓴다.
DIR="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
export FARMMATE_ROOT="$DIR"
POSE_NOW="${START_POSE:-}"                 # 명령 앞에 준 START_POSE 가 있으면 mate.env 보다 우선
set -a; . "$DIR/mate.env"; set +a
[ -n "$POSE_NOW" ] && export START_POSE="$POSE_NOW"
. /opt/ros/jazzy/setup.bash
. "${PINKY_WS:-$HOME/pinky_pro}/install/setup.bash"
[ -f "$DIR/install/setup.bash" ] || { echo "아직 빌드 안 됨: cd $DIR && ./build.sh"; exit 1; }
. "$DIR/install/setup.bash"
[ "${1:-}" = slam ] && export SLAM=1
exec "$(ros2 pkg prefix farmmate_bringup)/lib/farmmate_bringup/start_mate"     # ros2 run 을 거치지 않음 (끌 때 신호가 바로 가게)
