#!/bin/bash
# 관제 PC 에서 RViz 로 로봇 보기 (Docker fms-jazzy). 지도 · 관제 그래프 · 노드 예약 · 로봇 모델 · Nav2 경로 · 라이다
#   ROS_DOMAIN_ID=10 Servers/FM/rviz.sh 1 2        끄기: RViz 창 닫기
#   ROS_DOMAIN_ID=10 Servers/FM/rviz.sh nav2 2     Nav2 기본 화면 (로봇 한 대: costmap · 2D Pose Estimate · Navigation2 Goal · Nav2 패널)
#   지도 = MAP_DIR/map_farm_1cm.yaml (기본 Servers/FM/map). 시험용 로봇 (fms.sh … fake) 은 ROS_DOMAIN_ID=77
WS="$(cd "$(dirname "$(readlink -f "$0")")/../.." && pwd)"
NAV2=0; [ "${1:-}" = nav2 ] && { NAV2=1; shift; [ $# -eq 1 ] || { echo "사용: $0 nav2 <로봇 번호 하나>  (예: $0 nav2 2)"; exit 1; }; }
IDS="${*:-1 2}"; IDS="${IDS// /,}"
F="$WS/Hardware/Mate/farmmate"; PY="$WS/Servers/FM/fleet_rviz.py"; [ -f "$PY" ] || { echo "없음: $PY"; exit 1; }
MD="$(readlink -f "${MAP_DIR:-$WS/Servers/FM/map}")"
xhost +local: >/dev/null 2>&1
docker rm -f fms_rviz >/dev/null 2>&1
exec docker run --rm --init --name fms_rviz --net=host --ipc=host --user "$(id -u):$(id -g)" -e HOME=/tmp \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-10}" -e ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}" \
  -e DISPLAY="${DISPLAY:-:0}" -e QT_X11_NO_MITSHM=1 -v /tmp/.X11-unix:/tmp/.X11-unix -v /usr/share/fonts:/usr/share/fonts:ro \
  -v "$PY:/fleet_rviz.py:ro" -v "$F/src/farmmate_msgs:/src/farmmate_msgs:ro" -v "$MD:/map:ro" -e FLEET_MAP=/map/map_farm_1cm.yaml -v "$WS/Hardware/Mate/pinky_description:/pinky_description:ro" \
  $( [ -e /dev/dri ] && echo --device /dev/dri ) $(getent group video render | cut -d: -f3 | sed 's/^/--group-add /') \
  --entrypoint bash fms-jazzy -c "source /opt/ros/jazzy/setup.bash; mkdir -p /tmp/ws/src && cp -r /src/farmmate_msgs /tmp/ws/src && cd /tmp/ws
  echo '[rviz] farmmate_msgs 빌드 (약 15초, 로봇 위치 표시용)…'; colcon build >/tmp/build.log 2>&1 && source install/setup.bash || tail -3 /tmp/build.log
  A=/tmp/ament; mkdir -p \$A/share/ament_index/resource_index/packages && touch \$A/share/ament_index/resource_index/packages/pinky_description
  ln -sfn /pinky_description \$A/share/pinky_description; export AMENT_PREFIX_PATH=\$A:\$AMENT_PREFIX_PATH   # 로봇 3D 모델 (package://pinky_description)
  if [ $NAV2 = 1 ]; then echo '[rviz] Nav2 기본 화면 · mate$IDS'; exec ros2 launch nav2_bringup rviz_launch.py namespace:=mate$IDS use_namespace:=True rviz_config:=/opt/ros/jazzy/share/nav2_bringup/rviz/nav2_namespaced_view.rviz; fi
  exec python3 -u /fleet_rviz.py $IDS"
