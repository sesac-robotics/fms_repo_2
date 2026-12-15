#!/bin/bash
# FarmMate 관제 PC 켜기: 실제 로봇 ──(ROS2)── FM 서버(8100) ── Web 서버(8000) ── 브라우저.   끄기: Ctrl+C
#
#   ROS_DOMAIN_ID=10 ROBOTS=1,3 Deploy/start.sh       켠 로봇 번호 (여러 대는 쉼표)
#   WEB_HOST=127.0.0.1 ...                            이 PC 에서만 열기 (기본: 같은 와이파이의 다른 PC · 휴대폰에서도 http://<이 PC IP>:8000)
#   FMS_NAME=farm2 ...                                이름 주소를 바꿈 (기본: 켜져 있는 동안 http://farmmate.local:8000 로도 접속, mDNS)
#   MAP_DIR=<지도 폴더> ...                           다른 지도로 (그 폴더의 course_graph.json · farm_data.js · 지도 그림). 기본: Shared/Config/farm_map
#   RUN_MODE=docker ...                               ROS 2 Jazzy 가 깔린 PC 에서도 Docker 로 (기본: 깔려 있으면 바로, 없으면 Docker)
#
# 로봇에서 start.sh 가 먼저 켜져 있어야 한다. 도메인은 로봇 mate.env 의 ROS_DOMAIN_ID 와 같은 번호.
# 화면  작업자 http://<이 PC IP>:8000   관리자 http://<이 PC IP>:8000/index.html?server=1#admin   (이 PC 에서는 localhost 도 됨)
# 처음 켤 때 파이썬 환경(.venv)을 저장소 맨 위에 알아서 만든다 (약 30초).  Jazzy 가 없는 PC 는 먼저 한 번: docker build -t fms-jazzy Deploy/docker
WS="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"     # 저장소 맨 위
RUN="$WS/Deploy/run"                                          # 계정 DB · 기록 (git 에 안 올림)
VENV="${VENV:-$WS/.venv}"
[[ "${ROBOTS:-}" =~ ^[1-4](,[1-4])*$ ]] || { echo "켠 로봇 번호를 주세요: ROS_DOMAIN_ID=10 ROBOTS=1 $0   (여러 대: ROBOTS=1,3)"; exit 1; }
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
export ROBOTS FM_PORT="${FM_PORT:-8100}" WEB_PORT="${WEB_PORT:-8000}" WEB_HOST="${WEB_HOST:-0.0.0.0}" ADMIN_KEY="${ADMIN_KEY:-farm-2026}" \
       WEB_DB="$RUN/web.db" TRACE="$RUN/trace_$(date +%m%d_%H%M%S).jsonl" VENV PYTHONDONTWRITEBYTECODE=1 \
       ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-10}" ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}"
MAPS=()
MAP_DIR="${MAP_DIR:-$WS/Shared/Config/farm_map}"               # 기본 = farm_map 지도 (레포 안)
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
    trap 'kill $PUB 2>/dev/null' EXIT
  fi
fi

# 실제로 켜는 부분 (바로 켤 때도, Docker 안에서도 같은 것)
INNER='
  PY="$VENV/bin/python"; B="${BUILD_DIR:-/tmp/farmmate_msgs_ws_$(id -u)}"
  trap "trap - INT TERM; kill \$(jobs -p) 2>/dev/null; sleep 2; kill -9 \$(jobs -p) 2>/dev/null; exit 0" INT TERM
  rm -rf "$B"; mkdir -p "$B/src"; cp -r Hardware/Mate/farmmate/src/farmmate_msgs "$B/src"; source /opt/ros/jazzy/setup.bash
  echo "[1/3] farmmate_msgs 빌드 (약 15초)…"; (cd "$B" && colcon build >"$B/build.log" 2>&1) || { tail -5 "$B/build.log"; exit 1; }
  source "$B/install/setup.bash"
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
  -e ROBOTS -e FM_PLANNER -e FM_NAV -e FM_PORT -e WEB_PORT -e WEB_HOST -e MDNS -e ADMIN_KEY -e WEB_DB -e TRACE -e VENV \
  -e ROS_DOMAIN_ID -e ROS_AUTOMATIC_DISCOVERY_RANGE -e ROS_LOG_DIR=/tmp/roslog \
  -v "$WS:$WS:ro" -v "$RUN:$RUN" -v "$VENV:$VENV:ro" "${MAPS[@]}" -w "$WS" --name "${NAME:-farmmate}" --entrypoint bash "${SF_IMAGE:-fms-jazzy}" -c "$INNER"
