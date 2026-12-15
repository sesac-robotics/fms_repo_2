#!/usr/bin/env bash
set -euo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ -n "${FMS_SIM_PYTHON:-}" ]]; then
    python="$FMS_SIM_PYTHON"
elif [[ -x "$here/.venv/bin/python" ]]; then
    python="$here/.venv/bin/python"
elif [[ -x "$here/../017_fms_graph_followpath_Codex/.venv/bin/python" ]]; then
    python="$here/../017_fms_graph_followpath_Codex/.venv/bin/python"
else
    python=python3
fi
if ! "$python" -c 'import fastapi, httpx, uvicorn' 2>/dev/null; then
    printf '시뮬레이터에는 fastapi, httpx, uvicorn이 필요합니다. README.md의 Python 환경 설정을 확인하세요.\n' >&2
    exit 1
fi
exec "$python" -B "$here/graph_sim.py" "$@"
