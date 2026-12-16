#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
CCTV_MICRO_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export ROS_DOMAIN_ID=0 ROS_LOG_DIR="$CCTV_MICRO_DIR/logs"
exec "$HOME/ai_cctv/.venv/bin/python" "$CCTV_MICRO_DIR/manual_test.py"
