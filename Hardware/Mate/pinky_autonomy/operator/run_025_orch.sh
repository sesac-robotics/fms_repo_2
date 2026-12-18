#!/bin/bash
# 044: 025 온보드 주행을 오케스트레이터(move_node) 비켜 가기용으로 띄움.
#   12-17 jiu: 025 코드를 저장소 pinky_autonomy/vision/onboard_025 로 옮김 (mate4 ~/path_follow_025 그대로 + --idle).
#   --idle: 평소엔 추론 · 영상 변환을 쉼(IDLE). 오케스트레이터가 라이다로 서서 기다리는 동안 /path_follow/warm 으로 추론만 미리 켜고,
#   비켜 갈 때 /path_follow/enable 로 주행. 예전처럼 늘 추론하려면 IDLE=0. 코드 폴더 · 모델은 VISION_DIR · MODEL 로 바꿈
#   출발/정지는 오케스트레이터가 /path_follow/enable 하트비트로 함 (Enter 출발 --local-start 안 씀).
#   속도 명령은 Nav2 velocity_smoother 입력(cmd_vel_nav)으로 — 025 는 smoother 가 그 토픽을 받아야 움직임.
#   --max-time 은 025 가 꼭 요구해서 넉넉히 (켤 때마다 새로 셈). 바구니 없으면 --rear-overhang-cm 5.
# 사용: ~/run_025_orch.sh [mate4] [통로 폭 참고값 cm, 기본 50 — 로봇이 잼]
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
# 12-17 jiu: 비전 토픽을 로봇 이름표 아래로 (/<robot>/path_follow/enable · warm · status) — 같은 도메인 여러 대에서 섞이지 않게.
#   임무 노드(move_node · orchestrator --ns)도 같은 이름을 씀. 바구니 없는 로봇은 REAR=5 (몸 뒤로 튀어나온 cm, 기본 16 = 바구니)
VT="/$robot/path_follow"
REAR=${REAR:-16}
echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}  enable=$VT/enable  cmd=/$robot/cmd_vel_nav  뒤 ${REAR}cm"
if [ "${CAM:-topic}" = url ]; then cam=(--camera-url "${CAM_URL:-http://127.0.0.1:5003/video_feed}")
else cam=(--topic "/$robot/camera/image_raw" --rotate 180); fi
echo "영상: ${cam[*]}"
REPO=${REPO:-$HOME/fms_repo_2/pinky_autonomy}
VISION_DIR=${VISION_DIR:-$REPO/vision/onboard_025}
[ -d "$VISION_DIR" ] || VISION_DIR=$HOME/path_follow_025          # 저장소를 아직 안 받았으면 예전 자리
MODEL=${MODEL:-$REPO/vision/to_robot/path_v4.onnx}
[ -f "$MODEL" ] || MODEL=$VISION_DIR/path_v4.onnx
idle=(--idle --warm-topic "$VT/warm")
[ "${IDLE:-1}" = 0 ] && idle=()
grep -q -- '--warm-topic' "$VISION_DIR/path_follow_onboard.py" || idle=()   # --idle 없는 예전 025
st=(--status-topic "$VT/status")
grep -q -- '--status-topic' "$VISION_DIR/path_follow_onboard.py" || { st=(); echo "!! 예전 025 (상태 토픽이 /path_follow/status) — 임무 노드와 이름이 달라 상태를 못 받음. 저장소 vision/onboard_025 를 쓰세요"; }
echo "비전 코드: $VISION_DIR  모델: $MODEL  ${idle[*]:-(늘 추론)}"
cd "$VISION_DIR"
# (12-16 19:28) nice 10 은 뺌: CPU 가 찬 상태에서 영상 받기가 0.5초 넘게 밀려 'camera frame expired' 로 3번 섬.
#   (19:38) 카메라 8장으로 줄여도 실제로 3.7장/s, 0.5s 넘는 틈 15초에 5번 (CPU 부하로 영상 늦게 옴) → 17장으로 되돌리고
#   --stale 1.0 (025 원래 옵션: 영상이 1초 넘게 끊기면 정지. 6cm/s 라 1초 6cm, 앞은 라이다 가드)
exec python3 -B path_follow_onboard.py --model "$MODEL" --corridor-cm "$corridor" "${idle[@]}" \
    --no-nudge --scan-front-deg 180 --robot-half-width 0.055 --lidar-guard --rear-overhang-cm "$REAR" \
    "${cam[@]}" --scan-topic "/$robot/scan" --odom-topic "/$robot/odom" \
    --cmd-topic "/$robot/cmd_vel_nav" --enable-topic "$VT/enable" "${st[@]}" \
    --short-test-state AUTO --speed-cm-s 6 --max-ang 0.2 --max-time 600 --stale 1.0 --debug-hz 4 --cv-threads 2
