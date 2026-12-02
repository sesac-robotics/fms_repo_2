#!/bin/bash
# 실제 Pinky 를 mate{N} 으로 켠다. 로봇 안에서 이것 하나만 실행 (끄기: Ctrl+C).
#
#   ① bringup   모터 · 라이다 · 배터리 (Pinky 원본에 /mate{N} 이름표만)
#   ② Nav2      주행 MN · 초기 위치 MA (지도 MAP 이 있을 때만)
#   ③ 보고 노드  로봇 → FM: 배터리 MB · 위치 MP · 이벤트 ME   (farmmate_robot report_node)
#   ④ 명령 노드  FM → 로봇: 도킹 MK · 추종 MF · LCD MD · 비상 정지 MX   ← 아직 없음 (자리만)
#
#   ~/farmmate/start_mate.sh          손으로 실행
#   sudo systemctl start farmmate     서비스로 실행 (farmmate.service)
#
# 로봇마다 다른 값은 /etc/farmmate.env 하나에만 둔다 (set_robot.sh 가 만듦):
#   MATE_NS=mate1  ROS_DOMAIN_ID=10  ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET  (선택) MAP=지도.yaml  NAV2_PARAMS=Nav2설정.yaml
# 원래 bringup · Nav2 가 켜져 있으면 먼저 끌 것 (두 개가 모터 · 라이다를 서로 잡는다)

DIR="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"

# 로봇별 값
[ -f /etc/farmmate.env ] && { set -a; . /etc/farmmate.env; set +a; }
MATE_NS="${MATE_NS:-$(hostname | grep -o 'mate[0-9]\+')}"      # 없으면 호스트 이름(mate2 등)에서
if [ -z "$MATE_NS" ]; then echo "MATE_NS 없음: sudo $DIR/set_robot.sh <번호>" >&2; exit 1; fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-10}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}"

# 원래 bringup 이 켜져 있으면 멈춤 (이름표 없는 /scan · /battery/percent 가 섞인다)
if pgrep -f "ros2 launch pinky_bringup bringup_robot.launch.xml" >/dev/null; then
  echo "[farmmate] 원래 bringup 이 켜져 있습니다. 그 터미널에서 Ctrl+C 로 끄고 다시 실행하세요" >&2; exit 1
fi

. /opt/ros/jazzy/setup.bash
. "${PINKY_WS:-$HOME/pinky_pro}/install/setup.bash"
FARMMATE_WS="${FARMMATE_WS:-$HOME/farmmate_ws}"                 # farmmate_msgs · farmmate_robot 을 빌드한 곳
HAVE_FM=0
[ -f "$FARMMATE_WS/install/setup.bash" ] && { . "$FARMMATE_WS/install/setup.bash"; HAVE_FM=1; }

echo "[farmmate] ns=$MATE_NS domain=$ROS_DOMAIN_ID map=${MAP:-없음}"
trap 'kill 0' INT TERM

# ① bringup → /$MATE_NS/...
echo "[farmmate] ① bringup"
ros2 launch "$DIR/mate_bringup.launch.xml" ns:="$MATE_NS" &

# ② Nav2 (지도 파일이 있을 때만). NAV2_PARAMS = 이 로봇이 원래 쓰던 Nav2 설정 (없으면 nav2_params_mate.yaml)
if [ -n "$MAP" ]; then
  NAV2_PARAMS="${NAV2_PARAMS:-$DIR/nav2_params_mate.yaml}"
  for f in "$MAP" "$NAV2_PARAMS"; do
    if [ ! -f "$f" ]; then echo "[farmmate] 파일 없음: $f → Nav2 는 켜지 않음" >&2; MAP=""; fi
  done
fi
if [ -n "$MAP" ]; then
  P="/tmp/nav2_$MATE_NS.yaml"
  if python3 "$DIR/make_mate_nav2_params.py" "$NAV2_PARAMS" "$P" "$MATE_NS"; then
    sleep 5
    echo "[farmmate] ② Nav2"
    ros2 launch "$DIR/mate_nav2.launch.xml" ns:="$MATE_NS" map:="$MAP" params_file:="$P" &
  else
    echo "[farmmate] Nav2 설정을 만들지 못함 → Nav2 는 켜지 않음" >&2
  fi
else
  echo "[farmmate] ② Nav2 는 켜지 않음 (MAP 없음) → 위치는 '모름', 주행 안 됨"
fi

# ③ 보고 노드
if [ "$HAVE_FM" = 1 ] && ros2 pkg prefix farmmate_robot >/dev/null 2>&1; then
  sleep 3
  echo "[farmmate] ③ 보고 노드"
  ros2 launch farmmate_robot report.launch.py ns:="$MATE_NS" &
else
  echo "[farmmate] ③ 보고 노드는 켜지 않음: farmmate_robot 이 빌드돼 있지 않음 → 관제에 배터리 · 위치가 안 감" >&2
fi

# ④ 명령 노드 — 만들면 여기에:  ros2 launch farmmate_robot command.launch.py ns:="$MATE_NS" &

wait
