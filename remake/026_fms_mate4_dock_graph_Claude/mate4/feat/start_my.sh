#!/bin/bash
# 내 설정으로 mateN 켜기 (끄기: Ctrl+C 또는 ~/mateN/stop.sh).
#   팀원 파일(~/mateN/mate.env · start.sh · ~/pinky_pro)은 읽기만 한다. 끄고 팀원이 ~/mateN/start.sh 로 켜면 팀원 설정 그대로.
#   ~/mateN/feat/start_my.sh          주행 (내 Nav2 설정 · 내 지도)
#   START_POSE="x y yaw" ~/mateN/feat/start_my.sh   이번만 다른 자리에서
ME="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
N="$(basename "$(dirname "$ME")")"          # ~/mate2/feat → mate2
# 로봇 폴더 구조 두 가지: 예전 ~/mate4/mate.env · 12-14 이후 ~/mate4/farmmate/mate.env (설치본은 둘 다 ~/mate4/install)
WS="${TEAM_DIR:-$HOME/$N}"
TEAM="$WS"; [ -f "$TEAM/mate.env" ] || TEAM="$WS/farmmate"
[ -f "$TEAM/mate.env" ] || { echo "[내 설정] mate.env 없음: $WS 또는 $WS/farmmate" >&2; exit 1; }
[ -f "$WS/install/setup.bash" ] || { echo "[내 설정] 빌드된 프로그램 없음: $WS/install" >&2; exit 1; }
POSE_NOW="${START_POSE:-}"
set -a; . "$TEAM/mate.env"; . "$ME/my.env"; set +a
[ -n "$POSE_NOW" ] && export START_POSE="$POSE_NOW"
. /opt/ros/jazzy/setup.bash
PINKY="${PINKY_WS:-$HOME/pinky_pro}/install/setup.bash"; [ -f "$PINKY" ] && . "$PINKY"     # 새 구조는 ~/mate4/install 안에 같이 있음
. "$WS/install/setup.bash"
for f in "$NAV2_PARAMS" "$MAP"; do [ -f "$f" ] || { echo "[내 설정] 파일 없음: $f" >&2; exit 1; }; done
echo "[내 설정] $N · Nav2 설정 $NAV2_PARAMS · 지도 $MAP"
exec "$(ros2 pkg prefix farmmate_bringup)/lib/farmmate_bringup/start_mate"
