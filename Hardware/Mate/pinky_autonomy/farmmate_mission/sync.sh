#!/bin/bash
# 원본 (dock/ · operator/) → 이 패키지 core/ · config/ 로 복사. 원본을 고친 뒤 한 번 돌리고 다시 빌드.
#   저장소 안에서:  bash Hardware/Mate/pinky_autonomy/farmmate_mission/sync.sh   (원본 = 옆의 ../dock, ../operator)
#   다른 곳에서:    PINKY_PRO=~/pinky_pro bash sync.sh
# core/ 는 손으로 고치지 말 것 (12-15 이름 lib → core: 저장소 .gitignore 가 lib/ 를 무시)
# (다음 sync 때 덮어씀)
set -e
HERE="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
if [ -n "$PINKY_PRO" ]; then SRC="$PINKY_PRO"
elif [ -d "$HERE/../dock" ] && [ -d "$HERE/../operator" ]; then SRC="$(cd "$HERE/.." && pwd)"
else SRC="$HOME/pinky_pro"; fi
echo "원본: $SRC"
LIB="$HERE/farmmate_mission/core"
mkdir -p "$LIB" "$HERE/config"
touch "$LIB/__init__.py"
for f in bay_map dock dock_ctrl dock_draw dock_search dock_targets lane_plan park_core scan_geom sdock_core vdock_core; do
  cp "$SRC/dock/$f.py" "$LIB/"; done
for f in orch_core orchestrator move_core move_node pose_set fm_sim scan_monitor rpp_replay path_plan turn_check; do cp "$SRC/operator/$f.py" "$LIB/"; done   # scan_monitor · rpp_replay: 라이다 정지 감시 (12-16, won5 026) · path_plan · turn_check: 그래프 경로 FollowPath · 돈 뒤 방향 확인 (12-16, 041)
cp "$SRC/dock/bays.yaml" "$SRC/dock/bays_mate2.yaml" "$HERE/config/"
cp "$SRC"/operator/robot_graph_*.json "$HERE/config/"
cp "$SRC"/operator/mate2_clean.yaml "$SRC"/operator/mate2_clean.pgm "$HERE/config/"   # 옛 지도 (12-14)
cp "$SRC"/operator/map_farm_1cm.yaml "$SRC"/operator/map_farm_1cm.pgm "$HERE/config/"   # 충전 칸 앞 정렬 돌 자리 계산용 (12-15 FM 확정 지도)
# move_config*.yaml 은 bays 경로만 다름 (../dock/<파일> → <파일>, 패키지에선 같은 config/ 폴더)
for c in "$SRC"/operator/move_config*.yaml; do
  sed 's|^bays: \.\./dock/|bays: |' "$c" > "$HERE/config/$(basename "$c")"; done
<<<<<<< HEAD:Hardware/Mate/pinky_autonomy/farmmate_mission/sync.sh
cp "$SRC/operator/call_profile.json" "$LIB/"
# 바구니 없는 로봇 (mate1 · mate3, 12-17): move_config.yaml + operator/no_basket.yaml (뒤 값이 이김) → config/move_config_no_basket.yaml
{ sed 's|^bays: \.\./dock/|bays: |' "$SRC/operator/move_config.yaml"; echo; cat "$SRC/operator/no_basket.yaml"; } > "$HERE/config/move_config_no_basket.yaml"
=======
>>>>>>> 4047ccc (Deploy/mate followpath (#6)):pinky_autonomy/farmmate_mission/sync.sh
echo "복사 끝 → 다시 빌드: colcon build --symlink-install --packages-select farmmate_mission"
