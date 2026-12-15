#!/bin/bash
# 026: 운전팀 도킹 노드 두 개를 켠다 (start_my.sh 를 켠 뒤 다른 창에서). 끄기: Ctrl+C
#   칸 도킹  /mateN/dock/…   dock.py --target bay  (선반 1-1 ~ 4-4, 칸 좌표 = dock/bays_024.yaml, 024 지도 기준)
#   충전 V   /mateN/cdock/…  dock.py --target park (충전 칸 V 를 라이다로 보고 후진)
#   코드 = 운전팀 driving_backup ba56def 의 dock/ 그대로. 값은 운전팀 mission.launch.py 기본값과 같다
#   관제(026)가 칸 앞·충전 자리까지 그래프로 데려온 뒤 enable 하트비트를 보낼 때만 움직인다
ME="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
N="$(basename "$(dirname "$ME")")"
WS="${TEAM_DIR:-$HOME/$N}"
set -a; [ -f "$ME/my.env" ] && . "$ME/my.env"; set +a
. /opt/ros/jazzy/setup.bash
[ -f "$WS/install/setup.bash" ] && . "$WS/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-14}"
export PYTHONUNBUFFERED=1                  # 도킹 노드 출력이 바로 보이게 (tee 로 넘기면 쌓였다가 나옴)
LOG="${MISSION_LOG:-$HOME/mission_log}"; mkdir -p "$LOG"; cd "$LOG" || exit 1
CORRIDOR="${CORRIDOR:-35}"                 # 칸 앞 통로 실측 (cm)
CHARGER_STOP="${CHARGER_STOP:-20.2}"       # 충전 단자가 닿는 라이다 → V 꼭짓점 거리 (cm). mate1 값, mate4 실측으로 바꿀 것
CHARGER_LAT="${CHARGER_LAT:-0.6}"          # 충전 자리에서 라이다가 읽는 옆 오차 (cm). mate1 값
CHARGER_YAW="${CHARGER_YAW:--1.4}"         # 충전 자리에서 라이다가 읽는 각도 (도). mate1 값
echo "[도킹] $N · 도메인 $ROS_DOMAIN_ID · 기록 $LOG · 통로 ${CORRIDOR}cm · 충전 정지 ${CHARGER_STOP}cm"

# 뒤에서 켠 프로그램은 Ctrl+C(SIGINT)를 무시하게 되므로, 각자 프로세스 그룹으로 켜고(set -m) 끌 때 직접 SIGINT 를 보낸다
set -m
pids=()
alive() { local p; for p in "${pids[@]}"; do kill -0 "$p" 2>/dev/null && return 0; done; return 1; }
stop() {
  trap - INT TERM
  echo "[도킹] 끄는 중"
  kill -INT "${pids[@]}" 2>/dev/null
  for _ in $(seq 50); do alive || break; sleep 0.1; done
  alive && kill -TERM "${pids[@]}" 2>/dev/null      # 5초 안에 안 꺼지면
  wait
  echo "[도킹] 꺼짐"
  exit 0
}
trap stop INT TERM HUP
python3 "$ME/dock/dock.py" --target bay --remote --ns "$N" --corridor "$CORRIDOR" --scan-timeout 0.8 \
  --bays "$ME/dock/bays_024.yaml" &
pids+=($!)
python3 "$ME/dock/dock.py" --target park --remote --ns "$N" --topic cdock --pick-lat 9 --idle-skip --start-wait 2 \
  --d-stop "$CHARGER_STOP" --lat-bias "$CHARGER_LAT" --yaw-bias "$CHARGER_YAW" --scan-timeout 0.8 &
pids+=($!)
wait
