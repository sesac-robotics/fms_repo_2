#!/bin/bash
# 빌드 (Pinky 원본 ~/pinky_pro 위에).  로봇: cd ~/mateN && ./build.sh
# 메시지 farmmate_msgs 는 src 안에 있다 (관제도 이것을 빌드).
# 사용법: ./farmmate/build.sh
set -e

# Workspace 경로 설정
DIR="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
WS="$(cd "$DIR/.." && pwd)"

cd "$WS"

echo "[Build] Workspace: $WS"

# ROS2 Jazzy 환경 로드
. /opt/ros/jazzy/setup.bash

# colcon 설정 파일 확인
if [ ! -f "$WS/colcon_defaults.yaml" ]; then
    echo "[Error] colcon_defaults.yaml 파일이 없습니다."
    exit 1
fi

# 통합 Workspace 빌드
colcon build

# 빌드 결과 로드
. "$WS/install/setup.bash"

# Pinky 및 FarmMate 패키지 확인
echo ""
echo "========== Workspace Packages =========="

MISSING=0

for p in \
    pinky_bringup \
    pinky_navigation \
    pinky_lamp_control \
    sllidar_ros2 \
    farmmate_bringup \
    farmmate_msgs \
    farmmate_navigation \
    farmmate_robot
do
    if PREFIX="$(ros2 pkg prefix "$p" 2>/dev/null)" \
        && [[ "$PREFIX" == "$WS/install/"* ]]; then
        echo "  [OK] $p"
    else
        echo "  [ERROR] $p - 신규 Workspace 설치 확인 필요"
        MISSING=1
    fi
done

# 시스템 의존 패키지 확인
echo ""
echo "========== System Dependencies =========="

for p in nav2_bringup slam_toolbox
do
    if ros2 pkg prefix "$p" >/dev/null 2>&1; then
        echo "  [OK] $p"
    else
        echo "  [ERROR] $p"
        echo "    sudo apt install ros-jazzy-${p//_/-}"
        MISSING=1
    fi
done

echo ""

if [ "$MISSING" -ne 0 ]; then
    echo "[ERROR] 필수 패키지를 확인해 주세요."
    exit 1
fi

echo "[SUCCESS] FarmMate workspace build completed."
echo "source $WS/install/setup.bash"