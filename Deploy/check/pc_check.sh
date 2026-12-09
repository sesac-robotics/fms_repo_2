#!/bin/bash
# 관제 PC 에서 로봇이 보내는 값 확인 (PC 의 ROS 버전과 상관없이 Docker 이미지 fms-jazzy 의 Jazzy 로 본다). 아무것도 보내지 않고 듣기만 한다.
#   Deploy/check/pc_check.sh mate2
# 도메인을 바꿔 보려면:  ROS_DOMAIN_ID=12 Deploy/check/pc_check.sh mate2
NS="${1:-}"
[[ "$NS" =~ ^mate[0-9]+$ ]] || { echo "사용: $0 mate2"; exit 1; }
SRC="$(cd "$(dirname "$(readlink -f "$0")")/../../Hardware/Mate/farmmate/src" && pwd)"
docker run --rm --net=host --ipc=host --user "$(id -u):$(id -g)" -e HOME=/tmp -e NS="$NS" \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-10}" -e ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}" \
  -v "$SRC/farmmate_msgs:/src/farmmate_msgs:ro" --entrypoint bash "${SF_IMAGE:-fms-jazzy}" -c '
  source /opt/ros/jazzy/setup.bash; mkdir -p /tmp/ws/src && cp -r /src/farmmate_msgs /tmp/ws/src && cd /tmp/ws
  echo "farmmate_msgs 빌드 중 (약 15초)…"; colcon build >/tmp/build.log 2>&1 || { tail -5 /tmp/build.log; exit 1; }
  source install/setup.bash
  echo "== 도메인 $ROS_DOMAIN_ID 에서 보이는 로봇 (topic 수)"
  L="$(ros2 topic list --no-daemon --spin-time 5)"
  echo "$L" | grep -E "^/mate[0-9]+/" | cut -d/ -f2 | sort | uniq -c
  echo "== 이름이 안 붙고 샌 topic (없어야 정상)"; echo "$L" | grep -v -E "^/(mate[0-9]+|farm[0-9]+)/|^/(rosout|parameter_events|diagnostics)$"
  for t in battery_status robot_pose; do echo "== /$NS/$t"; timeout 12 ros2 topic echo --once --qos-reliability best_effort --qos-durability volatile /$NS/$t farmmate_msgs/msg/$([ $t = battery_status ] && echo BatteryStatus || echo RobotPose) || echo "12초 동안 안 옴"; done'
