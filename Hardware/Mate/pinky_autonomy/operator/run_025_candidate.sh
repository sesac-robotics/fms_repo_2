#!/bin/bash
# 050: 025 온보드 주행을 오케스트레이터(move_node) 비켜 가기용으로 띄움. 025 코드는 그대로 (~/path_follow_025).
#   로컬 request/state 세션 사용. 050 후보 설정 전용. 
#   속도 명령은 Nav2 velocity_smoother 입력(cmd_vel_nav)으로 — 025 는 smoother 가 그 토픽을 받아야 움직임.
#   --max-time 은 025 가 꼭 요구해서 넉넉히 (켤 때마다 새로 셈). 바구니 없으면 --rear-overhang-cm 5.
# 사용: ~/run_025_candidate.sh [mate4] [통로 폭 참고값 cm, 기본 50 — 로봇이 잼]
#   영상: 기본 = ROS /<robot>/camera/image_raw (camera_ros, 카메라 서버 없이). camera_ros 를 025 와 같은 화각으로 먼저 켤 것:
#     source ~/camera_ws/install/setup.bash && ros2 run camera_ros camera_node --ros-args -r __ns:=/<robot> \
#       -p format:=RGB888 -p width:=640 -p height:=360 -p sensor_mode:=1296:972 -p "ScalerCrop:=[0,243,2592,1458]"
#     (= pi_camera_server_light --full-fov --send-width 640 와 같은 화면, 12-16 mate4 사진 비교: 어긋남 0.2px · 배율 1.0003.
#      camera_ros 는 뒤집히지 않은 영상 → 025 --rotate 180 (카메라 서버가 하던 회전))
#   CAM=url 이면 예전처럼 카메라 서버 http://127.0.0.1:5003/video_feed (회전은 서버가 함)
set -euo pipefail
robot=${1:-mate4}
corridor=${2:-50}
# ROS 도메인 · 환경은 팀 mate.env 에서 (없으면 지금 셸 값). 임무 노드와 도메인이 다르면 켜기 신호를 못 받음
ENV=${MATE_ENV:-$HOME/fms_repo_2/farmmate/mate.env}
set +u
if [ -f "$ENV" ]; then set -a; . "$ENV"; set +a; fi
source /opt/ros/jazzy/setup.bash
set -u
echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}  request=/$robot/path_follow/request  cmd=/$robot/cmd_vel_nav"
if [ "${CAM:-topic}" = url ]; then cam=(--camera-url "${CAM_URL:-http://127.0.0.1:5003/video_feed}")
else cam=(--topic "/$robot/camera/image_raw" --rotate 180); fi
echo "영상: ${cam[*]}"
bridge="$(dirname "$(realpath "$0")")/bridge025.py"
export HANDOFF_NS="/$robot/path_follow"
cd ~/path_follow_025
# (12-16 19:28) nice 10 은 뺌: CPU 가 찬 상태에서 영상 받기가 0.5초 넘게 밀려 'camera frame expired' 로 3번 섬.
#   (19:38) 카메라 8장으로 줄여도 실제로 3.7장/s, 0.5s 넘는 틈 15초에 5번 (CPU 부하로 영상 늦게 옴) → 17장으로 되돌리고
#   --stale 1.0 (025 원래 옵션: 영상이 1초 넘게 끊기면 정지. 6cm/s 라 1초 6cm, 앞은 라이다 가드)
exec python3 -B "$bridge" --model path_v4.onnx --corridor-cm "$corridor" \
    --no-nudge --scan-front-deg 180 --robot-half-width 0.056 --lidar-guard --robot-width-cm 11.2 --rear-overhang-cm 16 \
    "${cam[@]}" --scan-topic "/$robot/scan" --odom-topic "/$robot/odom" \
    --cmd-topic "/$robot/cmd_vel_nav" --enable-topic "/$robot/path_follow/legacy_disabled" \
    --short-test-state AUTO --speed-cm-s 6 --max-ang 0.2 --max-time 600 --stale 1.0 --debug-hz 4 --cv-threads 2
