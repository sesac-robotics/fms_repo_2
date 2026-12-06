#!/usr/bin/env bash
# Pinky에서 robot_node를 무주행(dry run)으로 실행한다. 속도 명령을 발행하지 않는다.
# usage: run_dry_run.sh SESSION TRACK_ID LOCK_GENERATION [robot_node 추가 인수, 예: --shadow]
# 환경 변수
#   PROFILE      로봇 프로필 경로 (필수)
#   AI_PORT      AI Server follow-input API에 연결되는 로봇 쪽 loopback 포트 (필수, 전용 터널로 연결)
#   FOLLOW_HOME  person_following/ 패키지가 있는 디렉토리 (기본 $HOME)
#   PINKY_WS     Pinky ROS 워크스페이스 (기본 $HOME/pinky_pro)
#   LOG          JSONL 로그 경로 (기본 $FOLLOW_HOME/person_following/logs/dry-run-<시각>.jsonl)
# 실제 모터 출력(--enable-motion)과 회전(--enable-rotation)은 이 스크립트에서 거부한다.
# 모터 구동은 별도 현장 승인과 Servers/AI/person_following/robot_control/README.md의 절차를 따른다.
set -euo pipefail
[ $# -ge 3 ] || { echo "usage: $0 SESSION TRACK_ID LOCK_GENERATION [args]" >&2; exit 2; }
SESSION=$1 TRACK=$2 GEN=$3; shift 3
for a in "$@"; do
  case "$a" in --enable-motion*|--enable-rotation*) echo "거부: $a (무주행 스크립트)" >&2; exit 2 ;; esac
done
: "${PROFILE:?PROFILE을 로봇 프로필 경로로 지정한다}"
: "${AI_PORT:?AI_PORT를 AI Server 터널의 로봇 쪽 loopback 포트로 지정한다}"
FOLLOW_HOME=${FOLLOW_HOME:-$HOME}
mkdir -p "$FOLLOW_HOME/person_following/logs"
LOG=${LOG:-$FOLLOW_HOME/person_following/logs/dry-run-$(date +%Y%m%d-%H%M%S).jsonl}
set +u
source /opt/ros/jazzy/setup.bash
[ -f "${PINKY_WS:-$HOME/pinky_pro}/install/local_setup.bash" ] && source "${PINKY_WS:-$HOME/pinky_pro}/install/local_setup.bash"
set -u
cd "$FOLLOW_HOME"
echo "log: $LOG"
exec python3 -B -m person_following.robot_control.robot_node --profile "$PROFILE" --port "$AI_PORT" \
  --session "$SESSION" --track-id "$TRACK" --lock-generation "$GEN" --log "$LOG" "$@"
