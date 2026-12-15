#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
: "${STRAWBERRY_PYTHON:?Set STRAWBERRY_PYTHON to the inference virtualenv python}"
: "${SERVER_PYTHON:?Set SERVER_PYTHON to a Python with FastAPI, uvicorn and httpx}"
export STRAWBERRY_PYTHON
export STRAWBERRY_RUNS_DIR="${STRAWBERRY_RUNS_DIR:-$ROOT/runs}"
export PYTHONDONTWRITEBYTECODE=1
cd "$ROOT"
exec "$SERVER_PYTHON" -m uvicorn app.main:app --host "${AI_HOST:-127.0.0.1}" --port "${AI_PORT:-8200}" --workers 1
