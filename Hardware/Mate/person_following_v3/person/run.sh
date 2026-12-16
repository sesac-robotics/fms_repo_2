#!/bin/bash
# ./run.sh [--drive] [--view 8080] [--fms N] [options]   (person mode; alone: dry run unless --drive; --fms N: drives unless --dry-run)
# The old form "./run.sh person ..." still works (the word person is skipped).
cd "$(dirname "$0")"
[ "$1" = person ] && shift
exec ./venv/bin/python main.py "$@"
