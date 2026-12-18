#!/usr/bin/env bash
# 터미널 1에서 ./start.sh 실행 후 터미널 2에서 ./start_mission.sh
# VISION=0 ./start_mission.sh 또는 BUILD=1 ./start_mission.sh
# 정차 후 Ctrl+C로 이 창에서 시작한 프로세스만 종료한다.
set -eo pipefail
dir=$(dirname "$(realpath "$0")")
ws=$(dirname "$dir")
vision_override=${VISION-}
build_override=${BUILD-}
set -a
source "$dir/mate.env"
set +a
ns=${MATE_NS:?mate.env에 MATE_NS 필요}
[[ $ns =~ ^mate[1-4]$ ]] || { echo "잘못된 MATE_NS: $ns"; exit 1; }
vision=${vision_override:-${VISION:-1}}
source /opt/ros/jazzy/setup.bash
log="$HOME/mission_log/start_mission"
mkdir -p "$log"
exec 9>"$log/$ns.lock"
flock -n 9 || { echo "$ns start_mission 실행 중"; exit 1; }
if pgrep -f "farmmate_mission/move_node --ns $ns|mission.launch.py ns:=$ns" >/dev/null; then
    echo "$ns 미션이 이미 실행 중입니다."; exit 1
fi
if [[ $vision == 1 ]] && pgrep -f '[p]ath_follow_onboard.py|[p]i_camera_server_light.py|[c]amera_ros/camera_node' >/dev/null; then
    echo "기존 카메라 또는 비전 프로세스를 확인하세요."; exit 1
fi
if [[ ${build_override:-${BUILD:-0}} == 1 ]]; then
    (cd "$ws" && colcon build --packages-select farmmate_mission)
fi
source "$ws/install/setup.bash"
if [[ ${NAV2_PARAMS:-} == *no_basket* ]]; then
    config=move_config_no_basket.yaml; stop=11.5; rear=5
else
    config=move_config.yaml; stop=20.2; rear=16
fi
prefix="$log/$(date +%m%d_%H%M%S)_$ns"
echo "[$ns] 설정 ${MISSION_CONFIG:-$config} · 로그 ${prefix}_*.log"
groups=()
launch_group() {
    local label=$1
    shift
    setsid env --default-signal=INT "$@" </dev/null >"${prefix}_$label.log" 2>&1 9>&- &
    groups+=("$!")
}
cleanup() {
    trap '' INT TERM HUP
    set +e
    local sig pid
    for sig in INT TERM KILL; do
        for pid in "${groups[@]}"; do
            kill -s "$sig" -- "-$pid" 2>/dev/null
        done
        for _ in {1..30}; do
            local alive=0
            for pid in "${groups[@]}"; do
                kill -0 -- "-$pid" 2>/dev/null && alive=1
            done
            (( alive )) || return 0
            sleep 0.1
        done
    done
}
trap cleanup EXIT
trap 'exit 130' INT TERM HUP

case "$vision" in
1)
    if [[ -z ${CAM:-} ]]; then
        if [[ -f $HOME/camera_ws/install/setup.bash ]]; then CAM=topic; else CAM=url; fi
    fi
    case "$CAM" in
    topic)
        launch_group camera bash -ec 'source "$HOME/camera_ws/install/setup.bash"
            exec ros2 run camera_ros camera_node --ros-args -r __ns:="/$1" -p format:=RGB888 -p width:=640 -p height:=360 -p sensor_mode:=1296:972 -p "ScalerCrop:=[0,243,2592,1458]"' camera "$ns" ;;
    url)
        launch_group camera python3 "$HOME/pi_camera_server_light.py" --full-fov --send-width 640 --port 5003 ;;
    *) echo "CAM은 topic 또는 url이어야 합니다."; exit 1 ;;
    esac
    # mate.env는 이미 읽었으므로 025에서 중복으로 덮어쓰지 않는다.
    launch_group vision MATE_ENV=/dev/null CAM="$CAM" REAR="${REAR:-$rear}" REPO="$ws/pinky_autonomy" \
        bash "$ws/pinky_autonomy/operator/run_025_orch.sh" "$ns"
    ;;
0) echo "카메라·비전 없이 실행합니다. 비전 회피는 사용할 수 없습니다." ;;
*) echo "VISION은 0 또는 1이어야 합니다."; exit 1 ;;
esac

# 주행 준비 전에 move_cmd를 받지 않도록 미션 launch만 보류한다.
echo "[$ns] Nav2 active 및 robot_pose.localized 대기 중 (별도 창에서 start.sh 실행)"
launch_group ready timeout 480 bash -ec '
    for node in bt_navigator amcl controller_server; do
        until timeout 10 ros2 lifecycle get "/$1/$node" | grep -q "^active"; do
            echo "$node 대기"; sleep 2
        done
    done
    ros2 topic echo "/$1/robot_pose" farmmate_msgs/msg/RobotPose --once --qos-reliability best_effort --filter "m.localized"
' ready "$ns"
ready=$!
if ! wait -n -p finished "${groups[@]}" || [[ $finished != "$ready" ]]; then
    echo "준비 실패 또는 프로세스 종료"; tail -n 6 "${prefix}"_*.log; exit 1
fi
unset 'groups[-1]'
launch_group mission ros2 launch farmmate_mission mission.launch.py ns:="$ns" \
    config:="${MISSION_CONFIG:-$config}" charger_stop:="${CHARGER_STOP:-$stop}"
echo "[$ns] 미션 실행 · Ctrl+C로 종료 (start.sh 유지)"
setsid env --default-signal=INT tail -n +1 -F "${prefix}"_*.log 9>&- &
groups+=("$!")
wait -n "${groups[@]}" || true
echo "프로세스가 종료되어 미션을 정리합니다. ${prefix}_*.log 확인"
exit 1
