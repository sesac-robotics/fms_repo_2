#!/usr/bin/env bash
set -eo pipefail
CCTV_MICRO_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# This optional local file contains machine addresses and the shared token; never commit it.
if [ -f "$CCTV_MICRO_DIR/fms.local.sh" ]; then
  source "$CCTV_MICRO_DIR/fms.local.sh"
fi
: "${FMS_HOST:?Set the FM PC address in fms.local.sh or the environment}"
: "${CCTV_INGEST_TOKEN:?Set the shared event receiver token}"
export FMS_HOST CCTV_INGEST_TOKEN
export CCTV_CAMERA_ID="${CCTV_CAMERA_ID:-1}"
exec bash "$CCTV_MICRO_DIR/run_sector_stable.sh"
