#!/usr/bin/env bash
# 정차 후 실행. start_mission.sh가 띄운 임무·카메라·비전만 종료.
# stop_all.sh도 아래 함수를 사용한다.
set -euo pipefail
dir=$(dirname "$(realpath "${BASH_SOURCE[0]}")")

# ./start_mission.sh, bash 경로/스크립트, 설치된 start_mate 심볼릭 링크 지원.
# 같은 사용자와 같은 작업공간의 실행 스크립트만 찾는다.
launcher_pids() {
    local pid expected actual
    local -a args
    expected=$(realpath -m "$1")
    while read -r pid; do
        [[ $pid != "$$" ]] || continue
        mapfile -d '' -t args 2>/dev/null <"/proc/$pid/cmdline" || continue
        [[ ${args[0]##*/} == bash && ${#args[@]} -ge 2 ]] || continue
        actual=${args[1]}
        [[ ${actual##*/} == "${expected##*/}" ]] || continue
        [[ $actual == /* ]] || actual="/proc/$pid/cwd/$actual"
        [[ $(realpath -e "$actual" 2>/dev/null) == "$expected" ]] && echo "$pid"
    done < <(pgrep -u "$EUID" -f 'bash' || true)
    return 0
}

stop_launcher() {
    local script=$1 seconds=$2 pid i
    local -a ids
    mapfile -t ids < <(launcher_pids "$script")
    (( ${#ids[@]} )) || return 0
    echo "[종료] ${script##*/} (PID ${ids[*]})"
    for pid in "${ids[@]}"; do
        # 상위 스크립트의 정리 루틴이 자식에게 SIGINT를 보낸다.
        kill -TERM "$pid" 2>/dev/null || true
    done
    for ((i=0; i<seconds; i++)); do
        [[ -n $(launcher_pids "$script") ]] || return 0
        sleep 1
    done
    if [[ -n $(launcher_pids "$script") ]]; then
        echo "종료 시간 초과: $script 실행 창을 확인하세요." >&2
        return 1
    fi
}

if [[ ${BASH_SOURCE[0]} == "$0" ]]; then
    stop_launcher "$dir/start_mission.sh" 15
    if [[ -n $(launcher_pids "$dir/start_all.sh") ]]; then
        echo "start_all.sh 통합 실행 중입니다. 전체 종료는 ./stop_all.sh를 사용하세요." >&2
        exit 1
    fi
    echo "독립 미션 실행 없음 · 기본 주행 유지"
fi
