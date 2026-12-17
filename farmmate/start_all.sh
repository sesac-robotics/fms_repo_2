#!/bin/bash
# mateN 한 번에 켜기 (12-17 jiu): start.sh(bringup · Nav2 · 보고) → 임무 노드(farmmate_mission) → 카메라 → 025 비전.
#   ~/fms_repo_2/farmmate/start_all.sh            다 켬. 끄기: 이 창에서 Ctrl+C (비전 → 카메라 → 임무 → stop.sh 순서로 끔)
#   VISION=0 ~/fms_repo_2/farmmate/start_all.sh   카메라 · 비전 없이 (비켜 가기 안 씀)
#   BUILD=1  ~/fms_repo_2/farmmate/start_all.sh   켜기 전에 farmmate_mission 다시 빌드 (git pull 로 코드가 바뀌었을 때)
# start.sh 는 그대로 쓴다 (이 파일은 그 위에 임무 · 비전을 얹는 것). 이미 켜진 start.sh 가 있으면 그대로 두고 그 위에 켬.
# 로봇마다 다른 값은 mate.env (start.sh 와 같은 파일). 아래 값을 mate.env 에 넣으면 바뀜 (없으면 자동):
#   MISSION_CONFIG  임무 설정 파일. 기본: NAV2_PARAMS 가 nav2_no_basket 이면 move_config_no_basket.yaml, 아니면 move_config.yaml
#   CHARGER_STOP    충전 칸 V 도킹 정지 거리 cm. 기본: 바구니 없음 11.5 (mate1 실측) · 바구니 20.2 (launch 기본)
#   VISION          1 = 카메라 + 025 비전 켬 (기본) · 0 = 안 켬
#   CAM             topic = camera_ros (~/camera_ws 있으면 기본) · url = 카메라 서버 (~/pi_camera_server_light.py, 포트 5003)
#   REAR            비전: 몸 뒤로 튀어나온 cm. 기본: 바구니 없음 5 · 바구니 16
#   FOLLOW          true = 사람 추종 (임무 노드가 FM 추종 때 카메라 전송 · 추종 프로그램을 켬). 기본 false. 같이 VISION=0
#   FM_HOST         추종 카메라 사진 받을 FM 서버 (기본 fmserver.local) · FOLLOW_DIR 추종 폴더 (기본 person_following_v3/photo)
# 기록: ~/mission_log/start_all/<시각>_{base,mission,camera,vision}.log — 이 창에는 임무 · 비전 로그를 보여 줌
set -u

DIR="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
WS="$(cd "$DIR/.." && pwd)"
[ -f "$DIR/mate.env" ] || { echo "mate.env 파일이 없습니다 ($DIR/mate.env)"; exit 1; }
set -a; . "$DIR/mate.env"; set +a
: "${MATE_NS:?mate.env 에 MATE_NS 가 없음}"
NS="$MATE_NS"

set +u    # ROS setup.bash 는 비어 있는 변수를 씀 (set -u 면 'AMENT_TRACE_SETUP_FILES: unbound variable' 로 멈춤, 12-17 mate1)
source /opt/ros/jazzy/setup.bash
if [ "${BUILD:-0}" = 1 ]; then
    echo "[start_all] farmmate_mission 빌드"
    (cd "$WS" && colcon build --packages-select farmmate_mission) || { echo "빌드 실패"; exit 1; }
fi
[ -f "$WS/install/setup.bash" ] || { echo "아직 빌드되지 않았습니다: cd $WS/farmmate && ./build.sh"; exit 1; }
source "$WS/install/setup.bash"
set -u

# ---- 로봇 종류에 따른 기본값 ----
if [[ "${NAV2_PARAMS:-}" == *no_basket* ]]; then BASKET=0; else BASKET=1; fi
if [ -z "${MISSION_CONFIG:-}" ]; then
    if [ $BASKET = 0 ]; then MISSION_CONFIG=move_config_no_basket.yaml; else MISSION_CONFIG=move_config.yaml; fi
fi
if [ -z "${CHARGER_STOP:-}" ]; then
    if [ $BASKET = 0 ]; then CHARGER_STOP=11.5; else CHARGER_STOP=20.2; fi
fi
if [ -z "${REAR:-}" ]; then
    if [ $BASKET = 0 ]; then REAR=5; else REAR=16; fi
fi
VISION=${VISION:-1}
if [ -z "${CAM:-}" ]; then
    if [ -f "$HOME/camera_ws/install/setup.bash" ]; then CAM=topic
    elif [ -f "$HOME/pi_camera_server_light.py" ]; then CAM=url
    else CAM=none; fi
fi
if [ "$VISION" = 1 ] && [ "$CAM" = none ]; then
    echo "!! 카메라를 켤 방법이 없음 (~/camera_ws 도 ~/pi_camera_server_light.py 도 없음) → 비전 없이 켬 (막히면 비켜 가지 못하고 FAILED)"
    VISION=0
fi

LOG="$HOME/mission_log/start_all"; mkdir -p "$LOG"
T="$(date +%m%d_%H%M%S)"
echo "[start_all] $NS · 도메인 ${ROS_DOMAIN_ID:-0} · $( [ $BASKET = 0 ] && echo '바구니 없음' || echo '바구니' ) · 설정 $MISSION_CONFIG · 충전 정지 ${CHARGER_STOP}cm · 비전 $( [ "$VISION" = 1 ] && echo "켬 ($CAM, 뒤 ${REAR}cm)" || echo 끔 )"
echo "[start_all] 기록: $LOG/${T}_*.log"

# ---- 같은 것이 이미 떠 있으면 두 번 켜지 않기 (12-17 mate1: 옛 임무 노드가 남아 두 개가 같은 명령으로 주행) ----
if pgrep -f "farmmate_mission/move_node --ns $NS" >/dev/null || pgrep -f "mission.launch.py ns:=$NS" >/dev/null; then
    echo "!! 임무 노드($NS)가 이미 떠 있음 — 먼저 끄세요:"; pgrep -af "farmmate_mission/move_node|mission.launch.py" | cut -c1-150; exit 1
fi
if [ "$VISION" = 1 ] && pgrep -f "path_follow_onboard.py" >/dev/null; then
    echo "!! 비전(path_follow_onboard.py)이 이미 떠 있음 — 먼저 끄세요:"; pgrep -af path_follow_onboard.py | cut -c1-150; exit 1
fi

PIDS_MISSION=""; PID_CAM=""; PID_VISION=""; PID_TAIL=""; BASE_OURS=0; PID_BASE=""
set -m   # 띄운 것마다 따로 프로세스 그룹 → 창의 Ctrl+C 는 이 스크립트만 받고, 끄는 순서는 아래 cleanup 이 정함
stop_pid() {   # 이름 pid 기다릴초 — SIGINT 로 끄고 안 꺼지면 SIGTERM
    local name=$1 pid=$2 wait=$3
    [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null || return 0
    echo "[start_all] 끄는 중: $name"
    kill -INT -- "-$pid" 2>/dev/null || kill -INT "$pid" 2>/dev/null
    for _ in $(seq 1 "$wait"); do kill -0 "$pid" 2>/dev/null || return 0; sleep 1; done
    kill -TERM -- "-$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null; sleep 2
}
cleanup() {
    trap - INT TERM EXIT
    [ -n "$PID_TAIL" ] && kill "$PID_TAIL" 2>/dev/null
    echo; echo "[start_all] 끄기: 비전 → 카메라 → 임무 → 주행 기본(start.sh)"
    stop_pid "비전" "$PID_VISION" 5
    stop_pid "카메라" "$PID_CAM" 5
    stop_pid "임무 노드" "$PIDS_MISSION" 15
    if [ $BASE_OURS = 1 ]; then "$DIR/stop.sh"; else echo "[start_all] start.sh 는 이 창에서 켠 게 아니라 그대로 둠"; fi
    echo "[start_all] 끝"
    exit 0
}
trap cleanup INT TERM EXIT

# ---- ① 주행 기본: start.sh (bringup · Nav2 · 보고) ----
if pgrep -f "farmmate_bringup/start_mate" >/dev/null; then
    echo "[start_all] ① start.sh 가 이미 켜져 있음 → 그대로 씀"
else
    echo "[start_all] ① start.sh (bringup · Nav2 · 보고)"
    "$DIR/start.sh" > "$LOG/${T}_base.log" 2>&1 < /dev/null &
    PID_BASE=$!   # start.sh 는 exec 로 같은 번호 그대로 start_mate 가 됨 → 이름 대신 이 번호로 살아 있는지 봄
    BASE_OURS=1
fi

# ---- Nav2 가 다 뜰 때까지 기다림 (mate1 은 5분 넘게 걸린 적 있음) ----
echo -n "[start_all] Nav2 준비 기다리는 중 (localization · navigation 둘 다 active, 최대 8분) "
ok=0
for i in $(seq 1 96); do
    # 12-17 mate2: 이름(start_mate)으로 보면 start.sh 가 아직 설정 읽는 몇 초 동안 "꺼짐"으로 잘못 판단 → 켠 번호로 봄
    # if [ $BASE_OURS = 1 ] && ! pgrep -f "farmmate_bringup/start_mate" >/dev/null; then
    if [ $BASE_OURS = 1 ] && ! kill -0 "$PID_BASE" 2>/dev/null; then
        echo; echo "!! start.sh 가 꺼짐 — $LOG/${T}_base.log 확인"; tail -20 "$LOG/${T}_base.log"; exit 1
    fi
    if [ $BASE_OURS = 1 ]; then
        # 직접 켠 start.sh 면 그 로그로 봄 (ros2 CLI 는 바쁜 로봇에서 한 번에 수십 초 걸림 — 12-17 mate1 에서 Nav2 가 떴는데도 못 넘어감)
        [ "$(grep -c 'Managed nodes are active' "$LOG/${T}_base.log" 2>/dev/null)" -ge 2 ] && { ok=1; break; }
    elif timeout 20 ros2 lifecycle get "/$NS/bt_navigator" 2>/dev/null | grep -q '^active' \
       && timeout 20 ros2 lifecycle get "/$NS/amcl" 2>/dev/null | grep -q '^active'; then ok=1; break; fi
    echo -n "."; sleep 5
done
echo
[ $ok = 1 ] || { echo "!! 8분 안에 Nav2 가 안 뜸 — $LOG/${T}_base.log 확인"; exit 1; }
echo "[start_all] Nav2 준비됨 (약 $((i * 5))초)"

# ---- ② 임무 노드 (move_node · 도킹 노드 2개) ----
echo "[start_all] ② 임무 노드: ns:=$NS config:=$MISSION_CONFIG charger_stop:=$CHARGER_STOP"
# 사람 추종 (12-17): mate.env 에 FOLLOW=true 일 때만. 임무 노드가 FM "앞에 서세요" 때 카메라 → FM 사진(cam_udp.py),
#   추종 START 때 추종 프로그램을 켜고 끝나면 끔. FM_HOST = 사진 받을 FM, FOLLOW_DIR = 추종 폴더 (기본 이 저장소)
#   추종 카메라와 비전 카메라는 같은 카메라라 FOLLOW=true 면 VISION=0 으로 켤 것
ros2 launch farmmate_mission mission.launch.py ns:="$NS" config:="$MISSION_CONFIG" charger_stop:="$CHARGER_STOP" \
    follow:="${FOLLOW:-false}" fm_host:="${FM_HOST:-fmserver.local}" follow_dir:="${FOLLOW_DIR:-$WS/person_following_v3/photo}" \
    > "$LOG/${T}_mission.log" 2>&1 < /dev/null &
PIDS_MISSION=$!

# ---- ③ 카메라 · ④ 025 비전 ----
if [ "$VISION" = 1 ]; then
    if [ "$CAM" = topic ]; then
        echo "[start_all] ③ 카메라: camera_ros → /$NS/camera/image_raw (640x360, 전체 화각)"
        bash -c "source '$HOME/camera_ws/install/setup.bash' && exec ros2 run camera_ros camera_node --ros-args -r __ns:=/$NS \
            -p format:=RGB888 -p width:=640 -p height:=360 -p sensor_mode:=1296:972 -p 'ScalerCrop:=[0,243,2592,1458]'" \
            > "$LOG/${T}_camera.log" 2>&1 < /dev/null &
        PID_CAM=$!
        vcam=()
    else
        echo "[start_all] ③ 카메라: 카메라 서버 → http://127.0.0.1:5003/video_feed (전체 화각, 640 폭, 180° 회전)"
        python3 "$HOME/pi_camera_server_light.py" --full-fov --send-width 640 --port 5003 \
            > "$LOG/${T}_camera.log" 2>&1 < /dev/null &
        PID_CAM=$!
        vcam=(CAM=url CAM_URL=http://127.0.0.1:5003/video_feed)
    fi
    sleep 4
    kill -0 "$PID_CAM" 2>/dev/null || { echo "!! 카메라가 바로 꺼짐 — $LOG/${T}_camera.log"; tail -15 "$LOG/${T}_camera.log"; }
    echo "[start_all] ④ 025 비전 (평소 IDLE, 장애물 앞에서 준비 → 비켜 가기), 뒤 ${REAR}cm"
    env "${vcam[@]}" REAR="$REAR" bash "$WS/pinky_autonomy/operator/run_025_orch.sh" "$NS" \
        > "$LOG/${T}_vision.log" 2>&1 < /dev/null &
    PID_VISION=$!
fi

sleep 3
echo "[start_all] 다 켬. 이 창: 임무 · 비전 로그 (Ctrl+C = 전부 끄기)"
echo "    확인: ros2 topic echo /$NS/robot_pose --once   (localized: true)"
echo "------------------------------------------------------------------"
files=("$LOG/${T}_mission.log"); [ "$VISION" = 1 ] && files+=("$LOG/${T}_vision.log")
tail -n +1 -F "${files[@]}" &
PID_TAIL=$!
while true; do
    kill -0 "$PIDS_MISSION" 2>/dev/null || { echo; echo "!! 임무 노드가 꺼짐 — $LOG/${T}_mission.log"; break; }
    if [ $BASE_OURS = 1 ] && ! kill -0 "$PID_BASE" 2>/dev/null; then echo; echo "!! start.sh 가 꺼짐"; break; fi   # 위와 같은 이유 (12-17)
    sleep 2
done
cleanup
