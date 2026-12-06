#!/usr/bin/env bash
# Pinky에서 카메라 MJPEG 스트림과 읽기 전용 스캔 브리지를 시작·종료한다. 모터 출력은 없다.
# usage: run_sensors.sh start|stop|status
# 환경 변수
#   FOLLOW_HOME             person_following/ 패키지가 있는 디렉토리 (기본 $HOME)
#   PROFILE                 로봇 프로필 경로 (start에 필요, config/mate1.example.yaml 참고)
#   FOLLOW_CAMERA_KEY_FILE  로봇 전용 32바이트 촬영 서명 키 (권한 0600, start에 필요, AI Server로 보내지 않는다)
#   CAMERA_HOST             카메라 바인딩 주소 (기본 127.0.0.1, 외부 공개 시 로컬 네트워크 정책 확인)
#   CAMERA_PORT, BRIDGE_PORT  기본 5000, 5091 (브리지는 항상 127.0.0.1에 바인딩)
#   PINKY_WS                Pinky ROS 워크스페이스 (기본 $HOME/pinky_pro)
#   RUN_DIR                 로그·PID 디렉토리 (기본 $FOLLOW_HOME/person_following/logs/sensors)
set -euo pipefail
FOLLOW_HOME=${FOLLOW_HOME:-$HOME}
RUN_DIR=${RUN_DIR:-$FOLLOW_HOME/person_following/logs/sensors}
CAMERA_PORT=${CAMERA_PORT:-5000}
BRIDGE_PORT=${BRIDGE_PORT:-5091}

owned() {  # PID 파일의 프로세스가 아직 해당 모듈이면 PID를 출력한다
  local pid; pid=$(cat "$RUN_DIR/$1.pid" 2>/dev/null) || return 1
  tr '\0' ' ' < "/proc/$pid/cmdline" 2>/dev/null | grep -q "$2" && echo "$pid"
}

case "${1:-}" in
start)
  : "${PROFILE:?PROFILE을 로봇 프로필 경로로 지정한다}"
  : "${FOLLOW_CAMERA_KEY_FILE:?FOLLOW_CAMERA_KEY_FILE을 지정한다}"
  mkdir -p "$RUN_DIR"
  if ss -ltn | grep -qE ":(${CAMERA_PORT}|${BRIDGE_PORT})\b"; then
    echo "포트 ${CAMERA_PORT} 또는 ${BRIDGE_PORT}를 이미 사용 중이다. 기존 소유자를 먼저 확인한다." >&2; exit 1
  fi
  set +u
  source /opt/ros/jazzy/setup.bash
  [ -f "${PINKY_WS:-$HOME/pinky_pro}/install/local_setup.bash" ] && source "${PINKY_WS:-$HOME/pinky_pro}/install/local_setup.bash"
  set -u
  cd "$FOLLOW_HOME"
  CAMERA_HOST=${CAMERA_HOST:-127.0.0.1} CAMERA_PORT=$CAMERA_PORT FOLLOW_ROBOT_PROFILE=$PROFILE \
    FOLLOW_CAMERA_KEY_FILE=$FOLLOW_CAMERA_KEY_FILE \
    nohup python3 -B -m person_following.camera.camera_stream_app > "$RUN_DIR/camera.log" 2>&1 < /dev/null &
  echo $! > "$RUN_DIR/camera.pid"
  nohup python3 -B -m person_following.sensor_fusion.bridge --config "$PROFILE" --port "$BRIDGE_PORT" \
    > "$RUN_DIR/bridge.log" 2>&1 < /dev/null &
  echo $! > "$RUN_DIR/bridge.pid"
  sleep 5
  "$0" status ;;
stop)
  for name in bridge:sensor_fusion.bridge camera:camera.camera_stream_app; do
    if pid=$(owned "${name%%:*}" "${name#*:}"); then kill -TERM "$pid" && echo "stopped ${name%%:*} $pid"; fi
  done ;;
status)
  for name in camera:camera.camera_stream_app bridge:sensor_fusion.bridge; do
    if pid=$(owned "${name%%:*}" "${name#*:}"); then echo "${name%%:*} running $pid"; else echo "${name%%:*} not running"; fi
  done
  ss -ltn | grep -E ":(${CAMERA_PORT}|${BRIDGE_PORT})\b" || true ;;
*) echo "usage: $0 start|stop|status" >&2; exit 2 ;;
esac
