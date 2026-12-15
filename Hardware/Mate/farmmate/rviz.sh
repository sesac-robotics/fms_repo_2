#!/bin/bash
# RViz 로 로봇 보기 (로봇 · 모니터 달린 곳에서). 관제 PC 는 레포 Deploy/rviz.sh
#   ./rviz.sh            이 로봇만 (mate.env 의 MATE_NS)
#   ./rviz.sh 1 2        mate1 · mate2 같이
HERE="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"; WS="$(cd "$HERE/.." && pwd)"
[ -f "$HERE/mate.env" ] && { set -a; source "$HERE/mate.env"; set +a; }
source /opt/ros/jazzy/setup.bash
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"      # farmmate_msgs (로봇 위치 표시)
M="${MAP:-map_farm_1cm}"; [[ "$M" == */* ]] || M="$HERE/config/maps/${M%.yaml}.yaml"
IDS="$*"; [ -n "$IDS" ] || IDS="${MATE_NS#mate}"
FLEET_MAP="$M" exec python3 "$HERE/rviz/fleet_rviz.py" "${IDS// /,}"
