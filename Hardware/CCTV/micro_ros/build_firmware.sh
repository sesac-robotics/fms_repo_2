#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
export PATH="$HOME/ai_cctv/.venv/bin:$PATH"
arduino-cli --config-file arduino-cli.yaml compile --fqbn esp32:esp32:esp32 --build-path "$PWD/build/esp32" "$PWD/pan_tilt_micro_ros"
