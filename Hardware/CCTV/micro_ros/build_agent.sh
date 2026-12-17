#!/usr/bin/env bash
set -eo pipefail
CCTV_MICRO_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# rosidl on this installation fails when source/build paths contain spaces.
CCTV_AGENT_WS="${CCTV_AGENT_WS:-$HOME/cctv_jazzy_agent_ws}"
mkdir -p "$CCTV_AGENT_WS/src"
for package in micro-ROS-Agent micro_ros_msgs; do
  if [ ! -d "$CCTV_AGENT_WS/src/$package" ]; then
    cp -a "$CCTV_MICRO_DIR/agent_ws/src/$package" "$CCTV_AGENT_WS/src/"
  fi
done
source /opt/ros/jazzy/setup.bash
cd "$CCTV_AGENT_WS"
colcon build --symlink-install --cmake-args -DBUILD_TESTING=OFF
