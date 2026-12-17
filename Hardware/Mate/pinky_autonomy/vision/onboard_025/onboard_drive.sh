#!/usr/bin/env bash
# [로봇에서 실행] 카메라 판단·LiDAR·주행 명령을 모두 로봇 안에서 처리한다. 끄기: Ctrl+C
# 025: 폭은 로봇이 LiDAR로 잰다. --corridor-cm은 '이보다 4cm 넘게 넓으면 통로가 아님'이라는 참고값이라 안 넣어도 된다(기본 50).
#      한쪽 벽이 LiDAR 높이(약 12cm)보다 낮은 통로에서만 잰 폭을 넣는다.
# 015: 한쪽 벽이 LiDAR보다 낮아도 달린다. --corridor-cm에 실제로 잰 벽~벽 폭을 넣는다.
# 014: 옵션 없이 켜면 빈 길은 가운데로, 장애물은 피하고, 지나면 가운데로 돌아온다.
# 023: 화살표 파랑 = 서 있지만 출발할 수 있음, 초록 = 가는 중, 회색 = 못 감(이유 표시).
# 먼저 주행 프로그램(start_my.sh)과 카메라 서버를 켜 둔다. 이 창에서 Enter = 출발/정지. PC는 필요 없다(watch_from_pc.sh는 보기용).
set -e
robot=mate3 mode=AUTO corridor_cm=50 seconds=30 speed=6 overhang=16 camera=http://127.0.0.1:5003/video_feed
usage='Usage: onboard_drive.sh [--robot mate3] [--clear | --avoid] (기본: 모드 하나로 빈 길·회피·복귀) [--corridor-cm 50 (가장 넓을 때의 폭. 실제 폭은 로봇이 잰다)] [--seconds 30] [--speed-cm-s 6] [--rear-overhang-cm 16]'
while (( $# )); do
    case "$1" in
        --clear) mode=GO ;;
        --avoid) mode=AVOID ;;
        --robot|--corridor-cm|--seconds|--speed-cm-s|--rear-overhang-cm)
            [[ -n ${2:-} && $2 != --* ]] || { echo "$1 requires a value" >&2; exit 2; }
            case "$1" in
                --robot) robot=$2 ;; --corridor-cm) corridor_cm=$2 ;; --seconds) seconds=$2 ;;
                --speed-cm-s) speed=$2 ;; --rear-overhang-cm) overhang=$2 ;;
            esac
            shift ;;
        -h|--help) echo "$usage"; exit 0 ;;
        *) echo "$usage" >&2; exit 2 ;;
    esac
    shift
done
awk -v w="$corridor_cm" 'BEGIN { exit !(w >= 24 && w <= 55) }' || { echo "--corridor-cm 은 24~55 (잰 벽~벽 폭)" >&2; exit 2; }     # 024
[[ $robot =~ ^[A-Za-z][A-Za-z0-9_]*$ ]] || { echo "Invalid robot name: $robot" >&2; exit 2; }
source /opt/ros/jazzy/setup.bash
cd -- "$(dirname -- "$(readlink -f -- "$0")")"
extra=()
[[ $mode == AVOID ]] && extra+=(--lidar-pass)
echo "onboard robot=$robot mode=$mode domain=${ROS_DOMAIN_ID:-0} corridor=${corridor_cm}cm"
exec python3 -B path_follow_onboard.py --model path_v4.onnx --camera-url "$camera" --corridor-cm "$corridor_cm" \
    --no-nudge --scan-front-deg 180 --robot-half-width 0.055 --lidar-guard --rear-overhang-cm "$overhang" \
    --topic "/$robot/camera/image_raw" --scan-topic "/$robot/scan" --odom-topic "/$robot/odom" \
    --cmd-topic "/$robot/cmd_vel_nav" --enable-topic "/$robot/aisle_drive_test/enable" \
    --short-test-state "$mode" --speed-cm-s "$speed" --max-ang 0.2 --max-time "$seconds" --debug-hz 4 --local-start --cv-threads 2 "${extra[@]}"
