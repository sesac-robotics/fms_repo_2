#!/bin/bash
# ./run.sh [--drive] [--view 8080] [--fms N] [options]   (photo mode; alone: dry run unless --drive; --fms N: drives unless --dry-run)
# The old form "./run.sh photo ..." still works (the word photo is skipped).
cd "$(dirname "$0")"
[ "$1" = photo ] && shift
exec ./venv/bin/python main.py "$@"
