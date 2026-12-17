#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source "${CCTV_AGENT_WS:-$HOME/cctv_jazzy_agent_ws}/install/local_setup.bash"
CCTV_MICRO_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export ROS_LOG_DIR="$CCTV_MICRO_DIR/logs"
export ROS_DOMAIN_ID=0
exec ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200 -v4
