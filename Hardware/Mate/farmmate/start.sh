#!/bin/bash
# mateN 켜기: bringup(모터 · 라이다 · 배터리) + Nav2 + 보고 노드, 모두 /mateN 이름표.  끄기: Ctrl+C
#   ~/mateN/start.sh          주행 (Nav2, 지도 MAP).  끄기: 이 창에서 Ctrl+C, 또는 다른 창에서 ~/mateN/stop.sh
#   ~/mateN/start.sh slam     지도 만들기 (SLAM). 키보드로 몰고 지도 저장 (map_saver_cli)
#   START_POSE="0.5 2.3 -1.57" ~/mateN/start.sh   이번만 다른 자리에서 시작 (지도 m, rad)
# 처음 한 번:  cd ~/mateN && ./build.sh
# 로봇마다 다른 값은 mate.env 한 파일.  Pinky 원본(~/pinky_pro)은 그대로 쓴다.
set -e

DIR="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
WS="$(cd "$DIR/.." && pwd)"

POSE_NOW="${START_POSE:-}"

if [ ! -f "$DIR/mate.env" ]; then
    echo "mate.env 파일이 없습니다."
    exit 1
fi

set -a
. "$DIR/mate.env"
set +a
export MATE_FARMMATE_DIR="$DIR"

[ -n "$POSE_NOW" ] && export START_POSE="$POSE_NOW"

. /opt/ros/jazzy/setup.bash

if [ ! -f "$WS/install/setup.bash" ]; then
    echo "아직 빌드되지 않았습니다."
    echo "cd $WS && colcon build"
    exit 1
fi

. "$WS/install/setup.bash"

[ "${1:-}" = slam ] && export SLAM=1

CONFIG_DIR="$DIR/config"

# Map 경로 자동 설정
if [ -n "${MAP:-}" ]; then
    if [[ "$MAP" != */* ]]; then
        MAP="$CONFIG_DIR/maps/${MAP%.yaml}.yaml"
    fi

    if [ ! -f "$MAP" ]; then
        echo "[ERROR] 지도 파일 없음: $MAP"
        exit 1
    fi

    export MAP="$(realpath "$MAP")"
fi

# Nav2 설정 경로 자동 설정
if [ -n "${NAV2_PARAMS:-}" ]; then
    if [[ "$NAV2_PARAMS" != */* ]]; then
        NAV2_PARAMS="$CONFIG_DIR/param/${NAV2_PARAMS%.yaml}.yaml"
    fi

    if [ ! -f "$NAV2_PARAMS" ]; then
        echo "[ERROR] Nav2 설정 파일 없음: $NAV2_PARAMS"
        exit 1
    fi

    export NAV2_PARAMS="$(realpath "$NAV2_PARAMS")"
fi

exec "$(ros2 pkg prefix farmmate_bringup)/lib/farmmate_bringup/start_mate"
