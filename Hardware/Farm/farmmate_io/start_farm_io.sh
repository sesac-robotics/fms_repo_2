#!/bin/bash
# 재배지 IO 켜기: micro-ROS agent (ESP 두 대가 붙는 곳) + farmmate_bridge.py (센서 ↔ LCD ↔ FM).   끄기: Ctrl+C
# ESP 는 전원만 켜 두면 된다. agent 가 켜지면 ESP 가 스스로 붙는다 (늦게 켜도, 재시작해도).
#
#   Hardware/Farm/farmmate_io/start_farm_io.sh            FMS 연동 (FarmStatus 발행 · FarmDisplayState 구독)
#   FARM_IO_FMS=0 Hardware/Farm/farmmate_io/start_farm_io.sh   FMS 없이 센서 → LCD 만
#
# 바꾸기:  ROS_DOMAIN_ID (기본 10, FMS 와 같게) · FARM_ID (기본 1 → /farm1/...) · AGENT_PORT (기본 8888, ESP 설정과 같게)
#          MICRO_ROS_WS (micro_ros_agent 를 빌드한 폴더, 기본 ~/micro_ros_ws). 없으면 Docker 이미지 microros/micro-ros-agent:jazzy 로 띄운다
# fms.sh 안에서 부를 때는 farmmate_msgs 가 이미 source 되어 있으므로 빌드를 건너뛴다.
set -u
IO="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"            # Hardware/Farm/farmmate_io
WS="$(cd "$IO/../../.." && pwd)"                                  # 저장소 맨 위
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-10}" ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}"
FARM_ID="${FARM_ID:-1}"; AGENT_PORT="${AGENT_PORT:-8888}"; FARM_IO_FMS="${FARM_IO_FMS:-1}"
MICRO_ROS_WS="${MICRO_ROS_WS:-$HOME/micro_ros_ws}"; AGENT_IMAGE="${AGENT_IMAGE:-microros/micro-ros-agent:jazzy}"
AGENT_NAME="farmmate_io_agent_$(id -u)"
PIDS=(); DOCKER_AGENT=0

cleanup() {
  trap - EXIT INT TERM
  [ ${#PIDS[@]} -gt 0 ] && kill "${PIDS[@]}" 2>/dev/null
  [ $DOCKER_AGENT = 1 ] && docker rm -f "$AGENT_NAME" >/dev/null 2>&1
  wait 2>/dev/null
  echo "[farm-io] 꺼짐"
}
trap cleanup EXIT
trap 'exit 0' INT TERM

[ -f /opt/ros/jazzy/setup.bash ] || { echo "[farm-io] ROS 2 Jazzy 가 없습니다 (/opt/ros/jazzy)"; exit 1; }
set +u; source /opt/ros/jazzy/setup.bash; set -u

# 1) farmmate_msgs (FMS 연동할 때만 필요)
if [ "$FARM_IO_FMS" = 1 ] && ! python3 -c "from farmmate_msgs.msg import FarmStatus, FarmDisplayState" 2>/dev/null; then
  B="/tmp/farmmate_msgs_ws_io_$(id -u)"
  echo "[farm-io] farmmate_msgs 빌드 (약 15초)…"
  rm -rf "$B"; mkdir -p "$B/src"; cp -r "$WS/Hardware/Mate/farmmate/src/farmmate_msgs" "$B/src"
  (cd "$B" && colcon build >"$B/build.log" 2>&1) || { tail -5 "$B/build.log"; exit 1; }
  set +u; source "$B/install/setup.bash"; set -u
fi

# 2) micro-ROS agent (UDP $AGENT_PORT)
if ss -uln 2>/dev/null | grep -q ":$AGENT_PORT "; then
  echo "[farm-io] UDP $AGENT_PORT 을 이미 쓰는 중 → agent 가 켜져 있는 것으로 보고 그대로 씀"
elif [ -f "$MICRO_ROS_WS/install/local_setup.bash" ]; then
  echo "[farm-io] agent 켜기 (UDP $AGENT_PORT, $MICRO_ROS_WS)"
  ( set +u; source "$MICRO_ROS_WS/install/local_setup.bash"; exec ros2 run micro_ros_agent micro_ros_agent udp4 --port "$AGENT_PORT" ) &
  PIDS+=($!)
elif command -v docker >/dev/null 2>&1; then
  echo "[farm-io] agent 켜기 (UDP $AGENT_PORT, Docker $AGENT_IMAGE)"
  docker rm -f "$AGENT_NAME" >/dev/null 2>&1
  docker run --rm --net=host --name "$AGENT_NAME" "$AGENT_IMAGE" udp4 --port "$AGENT_PORT" &
  PIDS+=($!); DOCKER_AGENT=1
else
  echo "[farm-io] micro_ros_agent 가 없습니다. MICRO_ROS_WS 를 알려 주거나 Docker 를 설치하세요 (README '준비')"; exit 1
fi

# 3) 브리지
ARGS=(--farm-id "$FARM_ID"); [ "$FARM_IO_FMS" = 1 ] && ARGS+=(--enable-fms)
echo "[farm-io] 브리지 켜기 (도메인 $ROS_DOMAIN_ID, farm$FARM_ID, FMS 연동 $([ "$FARM_IO_FMS" = 1 ] && echo 켬 || echo 끔))"
python3 -u "$IO/host/farmmate_bridge.py" "${ARGS[@]}" &
PIDS+=($!)

echo "[farm-io] 켜짐. ESP 가 붙으면 agent 에 'session established' 가 나오고 LCD 에 센서값이 뜹니다. 끄기 Ctrl+C"
wait -n "${PIDS[@]}"
echo "[farm-io] agent 나 브리지 하나가 꺼져서 나머지도 끕니다" >&2
exit 1
