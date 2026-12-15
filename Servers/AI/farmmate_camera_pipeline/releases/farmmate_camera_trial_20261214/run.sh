#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT"
PYTHON="$ROOT/experiments/T02_engine_optimization_20261213/venv/bin/python"
test -x "$PYTHON" || { printf '%s\n' '기존 TensorRT 가상환경을 찾을 수 없습니다.' >&2; exit 1; }
"$PYTHON" "$ROOT/releases/farmmate_camera_trial_20261214/preflight.py"
exec env -u http_proxy -u HTTP_PROXY -u https_proxy -u HTTPS_PROXY "$PYTHON" "$ROOT/releases/farmmate_camera_trial_20261214/run_video.py" "${1:-$ROOT/releases/farmmate_camera_trial_20261214/config.yaml}"
