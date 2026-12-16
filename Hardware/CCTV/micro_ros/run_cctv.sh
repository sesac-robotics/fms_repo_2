#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
set -u
export ROS_DOMAIN_ID=0
CCTV_MICRO_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export ROS_LOG_DIR="$CCTV_MICRO_DIR/logs"
cd "$HOME/ai_cctv"
exec "$HOME/ai_cctv/.venv/bin/python" - "$CCTV_MICRO_DIR" <<'PY'
import sys, runpy
# Append Ubuntu ROS dependencies after the existing YOLOE venv packages.
sys.path.append('/usr/lib/python3/dist-packages')
sys.path.insert(0, sys.argv[1])
runpy.run_path(sys.argv[1] + '/yoloe26_auto_cctv_micro_ros.py', run_name='__main__')
PY
