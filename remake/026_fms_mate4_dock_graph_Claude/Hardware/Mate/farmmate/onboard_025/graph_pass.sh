#!/usr/bin/env bash
# [로봇에서 실행] 그래프 주행이 부르면 025로 장애물을 비켜 간다. 부르지 않는 동안에는 쉰다. 끄기: Ctrl+C
#   graph_pass.sh mate3 basic      바구니 없음
#   graph_pass.sh mate2 basket     바구니 있음
# 먼저 ~/farm_011/start_farm.sh 와 카메라 서버를 켜 둔다. onboard_drive.sh(Enter로 달리는 것)와 같이 켜지 않는다.
set -e
robot=${1:-} kind=${2:-}
[[ $robot =~ ^mate[0-9]+$ ]] || { echo "사용: graph_pass.sh mate3 basic|basket" >&2; exit 2; }
case "$kind" in basic) overhang=5 ;; basket) overhang=16 ;; *) echo "둘째 칸은 basic(바구니 없음) 또는 basket" >&2; exit 2 ;; esac
pgrep -f '^python3 -B path_follow_onboard.py' >/dev/null && { echo "좁은길 주행이 이미 켜져 있습니다. 그 창에서 Ctrl+C로 끈 뒤 다시 실행하세요." >&2; exit 1; }
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-${DOMAIN:-$((10 + ${robot#mate}))}}"      # fms_repo_2 start_mate(ROS_DOMAIN_ID) 및 단독 실행(DOMAIN) 모두 호환
cd -- "$(dirname -- "$(readlink -f -- "$0")")"
echo "graph_pass robot=$robot $kind domain=$ROS_DOMAIN_ID"
exec python3 -B path_follow_onboard.py --model path_v4.onnx --camera-url http://127.0.0.1:5003/video_feed --corridor-cm "${CORRIDOR_CM:-50}" \
    --no-nudge --scan-front-deg 180 --robot-half-width 0.055 --lidar-guard --rear-overhang-cm "$overhang" \
    --topic "/$robot/camera/image_raw" --scan-topic "/$robot/scan" --odom-topic "/$robot/odom" \
    --cmd-topic "/$robot/cmd_vel_nav" --enable-topic "/$robot/aisle_drive_test/enable" --graph-pass "/$robot/aisle_pass" \
    --short-test-state AUTO --speed-cm-s 6 --max-ang 0.2 --max-time 60 --debug-hz 4 --cv-threads 2
