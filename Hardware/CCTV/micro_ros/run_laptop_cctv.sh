#!/usr/bin/env bash
set -euo pipefail
CCTV_MICRO_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec python3 - "$CCTV_MICRO_DIR" <<'PY'
import json, os, sys
from pathlib import Path
root = Path(sys.argv[1])
settings = root/'events/laptop_settings.json'
if not settings.exists():
    raise SystemExit('먼저 다른 터미널에서 bash run_laptop_fms.sh를 실행하세요.')
config = json.loads(settings.read_text())
if config.get('FMS_HOST') != '127.0.0.1':
    raise SystemExit('노트북 시험 설정의 주소를 확인하세요.')
allowed = {'FMS_HOST','FMS_VIDEO_PORT','CCTV_CAMERA_ID','CCTV_INGEST_URL','CCTV_INGEST_TOKEN','CCTV_OUTBOX'}
env = dict(os.environ, **{k:str(v) for k,v in config.items() if k in allowed})
stop_request = settings.with_name('laptop_stop.request')
stop_request.unlink(missing_ok=True)
env['CCTV_STOP_REQUEST'] = str(stop_request)
os.execvpe('bash', ['bash', str(root/'run_sector_stable.sh')], env)
PY
