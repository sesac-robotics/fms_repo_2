#!/usr/bin/env bash
# 정차 후 실행. 통합 실행과 터미널 두 개로 분리한 실행 모두 지원.
set -euo pipefail
source "$(dirname "$(realpath "$0")")/stop_mission.sh"

stop_launcher "$dir/start_mission.sh" 15
# start_all 자체 cleanup이 직접 시작한 기본 주행까지 정리한다.
stop_launcher "$dir/start_all.sh" 85
# start.sh는 초기화 후 exec로 start_mate가 된다.
stop_launcher "$dir/start.sh" 10
for base in "$dir/../install/farmmate_bringup" "$dir/../install"; do
    launcher="$base/lib/farmmate_bringup/start_mate"
    [[ -f $launcher ]] || continue
    stop_launcher "$launcher" 30
done
echo "이 작업공간의 미션·기본 주행 실행 스크립트 종료 확인"
