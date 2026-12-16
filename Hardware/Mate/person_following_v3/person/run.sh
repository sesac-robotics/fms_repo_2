#!/bin/bash
# ./run.sh person|photo [--drive] [--view 8080] [options]   (alone: dry run unless --drive; --fms N: drives unless --dry-run)
cd "$(dirname "$0")"
mode=$1; shift
case "$mode" in
  person|photo) exec ./venv/bin/python main.py --mode "$mode" "$@" ;;
  *) echo "usage: ./run.sh person|photo [--drive] [--view 8080] ..."; exit 1 ;;
esac
