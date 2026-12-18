#!/usr/bin/env bash
set -euo pipefail
CCTV_MICRO_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
CCTV_FMS_ROOT="${CCTV_FMS_REPO:-$CCTV_MICRO_DIR/../../..}"
if [ ! -f "$CCTV_FMS_ROOT/Servers/FM/cctv_preview.py" ]; then
  CCTV_FMS_ROOT="$CCTV_MICRO_DIR/../cctv-publish-20261217"
fi
if [ ! -f "$CCTV_FMS_ROOT/Servers/FM/cctv_preview.py" ]; then
  echo 'Set CCTV_FMS_REPO to the repository containing Servers/FM/cctv_preview.py' >&2
  exit 1
fi
exec python3 "$CCTV_FMS_ROOT/Servers/FM/cctv_preview.py" \
  --settings "$CCTV_MICRO_DIR/events/laptop_settings.json" \
  --db "$CCTV_MICRO_DIR/events/laptop_test.db"
