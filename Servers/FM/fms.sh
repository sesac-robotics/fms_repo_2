#!/bin/bash
# FarmMate 관제 PC 켜기: 실제 로봇 ──(ROS2)── FM 서버(8100) ── Web 서버(8000) ── 브라우저.   끄기: Ctrl+C
# 실제 로봇과 시험 (관제 켜기), 최대 4대. 지도 = Servers/FM/map (확정 맵 map_farm_1cm, 로봇 지도와 같은 파일 → 좌표 변환 없음).
# 도메인 = 터미널의 ROS_DOMAIN_ID 그대로 (없으면 10). 로봇들을 집 충전소에 붙여 놓고 먼저 켠 뒤, 레포 맨 위에서:
#   ROS_DOMAIN_ID=10 Servers/FM/fms.sh 1 2         mate1 · mate2 와
#   ROS_DOMAIN_ID=10 Servers/FM/fms.sh 4 5         mate4 · mate5 와
#   ROS_DOMAIN_ID=10 Servers/FM/fms.sh 4 5:C2      집 충전소를 바꿀 때 (번호:충전소)
#   Servers/FM/fms.sh 4 5 fake                     로봇 없이 시험용 로봇과 (개발 폴더에서만, 도메인 77)
# 집 충전소 기본: 아래 HOME_OF 표, 없으면 로봇 N = CN.  켤 때 집 50 cm 안에 있는 로봇에게 충전소 위치를 알려 줌 (FM_MA_START=0 으로 끔)
# 바꾸기:  FM_PLANNER=reserve (MAPF 끄기) · MAP_DIR=Shared/Config/다른지도 · AI_URL=http://…:8200 (기본 farmmate-ai.local) · AI_URL= (AI 없이)
# 재배지 IO는 기본으로 함께 시작한다. FARM_IO_ENABLED=0 으로 끌 수 있다.
declare -A HOME_OF=([5]=C1)                         # 12-11: mate5 는 C1
CLEAN=""; trap 'eval "$CLEAN"' EXIT                # 끌 때 정리할 것 (시험용 로봇 · 이름 주소)
cd "$(dirname "$(readlink -f "$0")")/../.." || exit 1
IDS=(); PAIRS=(); FAKE=0
for a in "$@"; do
  if [ "$a" = fake ]; then FAKE=1; continue; fi
  [[ "$a" =~ ^([1-9])(:(C[1-4]))?$ ]] || { echo "사용: $0 <로봇 번호> … [fake]   (예: $0 4 5,  $0 4 5:C1)"; exit 1; }
  n=${BASH_REMATCH[1]}; h=${BASH_REMATCH[3]:-${HOME_OF[$n]:-C$n}}
  [[ "$h" =~ ^C[1-4]$ ]] || { echo "mate$n 의 집 충전소를 정해 주세요: $0 … $n:C1"; exit 1; }
  IDS+=("$n"); PAIRS+=("$n:$h")
done
[ ${#IDS[@]} -ge 1 ] && [ ${#IDS[@]} -le 4 ] || { echo "사용: $0 <로봇 번호> … (1 ~ 4대, 예: $0 4 5)"; exit 1; }
[ "$(printf '%s\n' "${IDS[@]}" | sort -u | wc -l)" = ${#IDS[@]} ] || { echo "같은 로봇 번호가 두 번"; exit 1; }
[ "$(printf '%s\n' "${PAIRS[@]#*:}" | sort -u | wc -l)" = ${#IDS[@]} ] || { echo "집 충전소가 겹침: ${PAIRS[*]}"; exit 1; }
export MAP_DIR="${MAP_DIR:-Servers/FM/map}" ROBOTS="$(IFS=,; echo "${IDS[*]}")" HOMES="$(IFS=,; echo "${PAIRS[*]}")" \
       ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-10}" FM_PLANNER="${FM_PLANNER:-mapf}" FM_HOME_ANY="${FM_HOME_ANY:-1}" FM_MA_START="${FM_MA_START:-1}" \
       AI_URL="${AI_URL-http://farmmate-ai.local:8200}"
# AI 서버를 이름(.local)으로 주면 이 PC 에서 IP 로 바꿔 넘긴다 (도커 안에서는 .local 이름을 못 찾음, 12-16 farmmate-ai.local)
if [[ "$AI_URL" =~ ^(https?://)([^/:]+\.local)(.*)$ ]]; then
  _n="${BASH_REMATCH[2]}"; _a="${BASH_REMATCH[1]}"; _b="${BASH_REMATCH[3]}"
  _ip="$(getent hosts "$_n" | awk '{print $1; exit}')"
  [ -z "$_ip" ] && command -v avahi-resolve >/dev/null && _ip="$(avahi-resolve -4 -n "$_n" 2>/dev/null | cut -f2)"
  if [ -n "$_ip" ]; then AI_URL="$_a$_ip$_b"; echo "AI 서버 $_n = $_ip"; else echo "!! AI 서버 이름 $_n 을 못 찾음 (AI PC 가 꺼졌거나 다른 와이파이) → AI 없이 동작할 수 있음"; fi
fi
if [ $FAKE = 1 ]; then
  [ -x Servers/FM/check/fake_mate.sh ] || { echo "fake: 시험용 로봇 도구(Servers/FM/check/)가 이 폴더에 없습니다 (개발 폴더에만 있음)"; exit 1; }
  export ROS_DOMAIN_ID="${FAKE_DOMAIN:-77}"
  for hh in "${PAIRS[@]}"; do START="${hh#*:}" Servers/FM/check/fake_mate.sh "${hh%%:*}" "$MAP_DIR" & done
  CLEAN+="kill \$(jobs -p) 2>/dev/null; for n in ${IDS[*]}; do docker rm -f ${FMS_NAME:+$FMS_NAME-}fake_mate\$n >/dev/null 2>&1; done; "
fi
echo "로봇 mate{$ROBOTS} · 집 $HOMES · 도메인 $ROS_DOMAIN_ID · 지도 $MAP_DIR · 교통 $FM_PLANNER · AI ${AI_URL:-없음}"
# 그 밖에:  WEB_HOST=127.0.0.1 (이 PC 에서만) · FMS_NAME=farm2 (이름 주소 http://farm2.local:8000) · RUN_MODE=docker (Jazzy 가 있어도 Docker 로)
#          WEB_PORT · FM_PORT (기본 8000 · 8100) · 시험 스위치 FM_DOCK_SIDE=0 · FM_LOOKAHEAD=3
# 화면  작업자 http://<이 PC IP>:8000   관리자 http://<이 PC IP>:8000/index.html?server=1#admin   (이 PC 에서는 localhost 도 됨)
# 처음 켤 때 파이썬 환경(.venv)을 저장소 맨 위에 알아서 만든다 (약 30초).  Jazzy 가 없는 PC 는 먼저 한 번: docker build -t fms-jazzy Deploy/docker
WS="$(cd "$(dirname "$(readlink -f "$0")")/../.." && pwd)"     # 저장소 맨 위
RUN="$WS/Servers/FM/run"                                          # 관제 DB FM.db (계정 · 작업 · 기록) · 로그인 web.db · 기록 (git 에 안 올림)
VENV="${VENV:-$WS/.venv}"
# 처음 한 번: 파이썬 환경 (.venv) — FM · Web 서버가 쓰는 4개 (fastapi · uvicorn · httpx · scipy)
if [ ! -x "$VENV/bin/python" ]; then
  VENV="$WS/.venv"; echo "[처음 한 번] 파이썬 환경 만들기: $VENV"
  MAKE='[ -x .venv/bin/python ] || python3 -m venv --without-pip --system-site-packages .venv
    PKGS="fastapi>=0.110 uvicorn[standard]>=0.29 httpx>=0.27 scipy"
    pip3 --python .venv/bin/python install -q $PKGS 2>/dev/null || python3 -m pip --python .venv/bin/python install -q --break-system-packages $PKGS
    .venv/bin/python -c "import fastapi, uvicorn, httpx, scipy; print(\"OK .venv\")"'
  if [ "${RUN_MODE:-auto}" != docker ] && [ -f /opt/ros/jazzy/setup.bash ]; then
    (cd "$WS" && bash -c "$MAKE") || { echo "실패: sudo apt install python3-pip python3-venv 후 다시"; exit 1; }
  else
    docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp -v "$WS:$WS" -w "$WS" --entrypoint bash "${SF_IMAGE:-fms-jazzy}" -c "$MAKE" || exit 1
  fi
fi
for p in "${WEB_PORT:-8000}" "${FM_PORT:-8100}"; do ss -ltn 2>/dev/null | grep -q ":$p " && { echo "포트 $p 를 다른 프로그램이 쓰는 중입니다. 먼저 끄세요 (docker ps 로 확인)"; exit 1; }; done
mkdir -p "$RUN"

# 서버들이 읽는 값
export ROBOTS HOMES FM_MA_START FM_PORT="${FM_PORT:-8100}" WEB_PORT="${WEB_PORT:-8000}" WEB_HOST="${WEB_HOST:-0.0.0.0}" ADMIN_KEY="${ADMIN_KEY:-farm-2026}" \
       WEB_DB="$RUN/web.db" FM_DB="${FM_DB:-$RUN/FM.db}" FM_TASK_FILE="${FM_TASK_FILE:-$RUN/last_task_id}" TRACE="$RUN/trace_$(date +%m%d_%H%M%S).jsonl" VENV PYTHONDONTWRITEBYTECODE=1 \
       ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-10}" ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}" \
       FARM_IO_ENABLED="${FARM_IO_ENABLED:-1}" FARM_ID="${FARM_ID:-1}" AGENT_PORT="${AGENT_PORT:-8888}"
MAPS=()
MAP_DIR="${MAP_DIR:-$WS/Servers/FM/map}"                       # 기본 = 관제 지도 (확정 맵 map_farm_1cm · C1 ~ C4 · 선반 1-1 ~ 4-4)
if [ -n "${MAP_DIR:-}" ]; then
  MAP_DIR="$(readlink -f "$MAP_DIR")"
  [ -f "$MAP_DIR/course_graph.json" ] && [ -f "$MAP_DIR/farm_data.js" ] || { echo "MAP_DIR 에 course_graph.json · farm_data.js 가 없습니다: $MAP_DIR"; exit 1; }
  export MAP_DIR FM_GRAPH="$MAP_DIR/course_graph.json"; MAPS=(-v "$MAP_DIR:$MAP_DIR:ro" -e MAP_DIR -e FM_GRAPH); echo "지도: $MAP_DIR"
fi

# 이름 주소 (mDNS): 켜져 있는 동안 같은 와이파이에 "farmmate.local = 이 PC IP" 를 알린다 (avahi). 끄면 같이 꺼짐
export MDNS=""
if [ "$WEB_HOST" = 0.0.0.0 ] && command -v avahi-publish >/dev/null 2>&1; then
  NAME="${FMS_NAME:-farmmate}.local"; IP="$(hostname -I | cut -d" " -f1)"
  if [ -n "$IP" ] && avahi-resolve -4 -n "$NAME" 2>/dev/null | grep -q .; then
    echo "!! $NAME 를 이미 다른 PC 가 쓰는 중 ($(avahi-resolve -4 -n "$NAME" | cut -f2)) → 관제가 두 개 켜진 건 아닌지 확인. 이 PC 는 IP 로만 접속"
  elif [ -n "$IP" ]; then
    avahi-publish -a -R "$NAME" "$IP" >/dev/null 2>&1 & PUB=$!; MDNS="$NAME"
    CLEAN+="kill $PUB 2>/dev/null; "
  fi
fi

# Agent는 호스트에서 띄운다. Docker 모드에서도 --net=host로 FM·브리지와 통신한다.
# 이미 포트를 쓰는 프로세스는 건드리지 않는다. Agent인지 직접 확인해야 한다.
if [ "$FARM_IO_ENABLED" = 1 ]; then
  [[ "$AGENT_PORT" =~ ^[0-9]{1,5}$ ]] && ((10#$AGENT_PORT >= 1 && 10#$AGENT_PORT <= 65535)) || { echo "[farm-io] AGENT_PORT는 1~65535여야 합니다" >&2; exit 1; }
  [[ "$FARM_ID" =~ ^[1-9][0-9]{0,2}$ ]] && ((FARM_ID <= 255)) || { echo "[farm-io] FARM_ID는 1~255여야 합니다" >&2; exit 1; }
  if ss -uln 2>/dev/null | awk -v p=":$AGENT_PORT" 'NR>1 && $5 ~ (p "$") {found=1} END {exit !found}'; then
    echo "[farm-io] UDP $AGENT_PORT 사용 중: 기존 Agent를 재사용합니다 (다른 프로세스라면 확인 필요)"
  else
    IO_AGENT_WS="${MICRO_ROS_WS:-$HOME/micro_ros_ws}"
    if [ ! -f "$IO_AGENT_WS/install/local_setup.bash" ] && [ -z "${MICRO_ROS_WS:-}" ] && [ -f "$HOME/dev_ws/micro_ros_ws/install/local_setup.bash" ]; then
      IO_AGENT_WS="$HOME/dev_ws/micro_ros_ws"
    fi
    if [ -f /opt/ros/jazzy/setup.bash ] && [ -f "$IO_AGENT_WS/install/local_setup.bash" ]; then
      echo "[farm-io] micro-ROS Agent 시작: UDP $AGENT_PORT ($IO_AGENT_WS)"
      ( source /opt/ros/jazzy/setup.bash; source "$IO_AGENT_WS/install/local_setup.bash"; exec ros2 run micro_ros_agent micro_ros_agent udp4 --port "$AGENT_PORT" ) &
      IO_AGENT_PID=$!
      CLEAN+="kill $IO_AGENT_PID 2>/dev/null; "
    elif command -v docker >/dev/null 2>&1; then
      IO_AGENT_NAME="farmmate_io_agent_$(id -u)_$$"
      echo "[farm-io] micro-ROS Agent Docker 시작: UDP $AGENT_PORT"
      docker run --rm --net=host -e ROS_DOMAIN_ID -e ROS_AUTOMATIC_DISCOVERY_RANGE --name "$IO_AGENT_NAME" "${AGENT_IMAGE:-microros/micro-ros-agent:jazzy}" udp4 --port "$AGENT_PORT" &
      IO_AGENT_PID=$!
      CLEAN+="docker stop $IO_AGENT_NAME >/dev/null 2>&1; kill $IO_AGENT_PID 2>/dev/null; "
    else
      echo "[farm-io] Agent를 시작할 수 없습니다. MICRO_ROS_WS 또는 Docker를 준비해 주세요. IO 없이 실행: FARM_IO_ENABLED=0 $0 $*" >&2
      exit 1
    fi
    sleep 1
    if ! kill -0 "$IO_AGENT_PID" 2>/dev/null; then
      echo "[farm-io] Agent가 시작 직후 종료됐습니다. 위 오류를 확인하세요." >&2
      exit 1
    fi
  fi
fi

# 실제로 켜는 부분 (바로 켤 때도, Docker 안에서도 같은 것)
INNER='
  PY="$VENV/bin/python"; B="${BUILD_DIR:-/tmp/farmmate_msgs_ws_$(id -u)}"
  trap "trap - INT TERM; kill \$(jobs -p) 2>/dev/null; sleep 2; kill -9 \$(jobs -p) 2>/dev/null; exit 0" INT TERM
  rm -rf "$B"; mkdir -p "$B/src"; cp -r Hardware/Mate/farmmate/src/farmmate_msgs "$B/src"; source /opt/ros/jazzy/setup.bash
  echo "[1/3] farmmate_msgs 빌드 (약 15초)…"; (cd "$B" && colcon build >"$B/build.log" 2>&1) || { tail -5 "$B/build.log"; exit 1; }
  source "$B/install/setup.bash"
  if [ "$FARM_IO_ENABLED" = 1 ]; then
    echo "[farm-io] 브리지 시작: farm$FARM_ID, 도메인 $ROS_DOMAIN_ID"
    python3 -u Hardware/Farm/farmmate_io/host/farmmate_bridge.py --farm-id "$FARM_ID" --enable-fms &
  fi
  echo "[2/3] 실제 로봇 mate{$ROBOTS} 와 통신 (도메인 $ROS_DOMAIN_ID). 로봇이 보내면 \"MB 처음 받음\" 이 나옵니다"
  (cd Servers/FM && exec $PY -u main.py) & (cd Servers/Web && exec $PY -u server.py) &
  if [ "$WEB_HOST" = 0.0.0.0 ]; then H="$(hostname -I 2>/dev/null | cut -d" " -f1)"; H="${H:-localhost}"; else H=localhost; fi
  echo "[3/3] 작업자 http://$H:$WEB_PORT   관리자 http://$H:$WEB_PORT/index.html?server=1#admin   끄기 Ctrl+C"
  [ -n "$MDNS" ] && echo "      이름으로도: 작업자 http://$MDNS:$WEB_PORT   관리자 http://$MDNS:$WEB_PORT/index.html?server=1#admin"
  [ "$WEB_HOST" = 0.0.0.0 ] && echo "      같은 와이파이의 PC · 휴대폰에서 위 주소로 (이 PC 에서는 localhost 도 됨)" || echo "      이 PC 에서만 열림 (WEB_HOST=$WEB_HOST)"
  echo "      아래에 FM 이 로봇과 주고받는 내용이 나옵니다. 파일: $TRACE"
  wait'

if [ "${RUN_MODE:-auto}" != docker ] && [ -f /opt/ros/jazzy/setup.bash ]; then
  echo "(ROS 2 Jazzy 가 깔린 PC → Docker 없이 바로)"
  cd "$WS" && bash -c "$INNER"; exit
fi
echo "(ROS 2 Jazzy 가 없는 PC → Docker 이미지 ${SF_IMAGE:-fms-jazzy} 로)"
TTY=(); [ -t 0 ] && TTY=(-it)
docker run --rm --init "${TTY[@]}" --net=host --ipc=host --user "$(id -u):$(id -g)" -e HOME=/tmp -e PYTHONDONTWRITEBYTECODE \
  -e ROBOTS -e HOMES -e FM_MA_START -e FM_ROBOT_TF -e FM_LOOKAHEAD -e FM_SLOW_NEAR_DOCK -e FM_DOCK_SIDE -e FM_DOCK -e FM_ROLL -e FM_BATTERY_OK -e FM_HOME_ANY -e FM_FOLLOW_YIELD -e FM_RETRY_MAX -e FM_UTURN_BAN -e FM_PLANNER -e FM_NAV -e FM_LINK -e FM_STOP_AT -e FM_PORT -e CAM_PORT -e AI_URL -e AI_TIMEOUT -e WEB_PORT -e WEB_HOST -e MDNS -e ADMIN_KEY -e WEB_DB -e FM_DB -e FM_TASK_FILE -e TRACE -e VENV \
  -e ROS_DOMAIN_ID -e ROS_AUTOMATIC_DISCOVERY_RANGE -e FARM_IO_ENABLED -e FARM_ID -e AGENT_PORT -e ROS_LOG_DIR=/tmp/roslog \
  -v "$WS:$WS:ro" -v "$RUN:$RUN" -v "$VENV:$VENV:ro" "${MAPS[@]}" -w "$WS" --name "${NAME:-farmmate}" --entrypoint bash "${SF_IMAGE:-fms-jazzy}" -c "$INNER"
