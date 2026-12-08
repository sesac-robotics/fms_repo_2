#!/bin/bash
# 빌드 (Pinky 원본 ~/pinky_pro 위에).  로봇: cd ~/mateN && ./build.sh
# 메시지 farmmate_msgs 는 src 안에 있다 (관제도 이것을 빌드).
DIR="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"; cd "$DIR" || exit 1
. /opt/ros/jazzy/setup.bash
. "${PINKY_WS:-$HOME/pinky_pro}/install/setup.bash"
colcon build --symlink-install --base-paths src --cmake-args -DBUILD_TESTING=OFF 2>&1 | tail -4
# 필요한 ROS 패키지가 로봇에 있는지
. install/setup.bash
for p in pinky_bringup pinky_navigation sllidar_ros2; do ros2 pkg prefix $p >/dev/null 2>&1 && echo "  있음 $p" || echo "  없음 $p  ← ~/pinky_pro 를 먼저 빌드"; done
for p in nav2_bringup slam_toolbox; do ros2 pkg prefix $p >/dev/null 2>&1 && echo "  있음 $p" || echo "  없음 $p  ← sudo apt install ros-jazzy-${p//_/-}"; done
