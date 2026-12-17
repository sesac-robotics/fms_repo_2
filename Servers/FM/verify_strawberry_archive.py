"""Read-only verification before retiring a completed AI inspection directory."""
from __future__ import annotations

import argparse
import json
import sqlite3
import sys
from contextlib import closing
from pathlib import Path

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from Servers.AI.app.archive_manifest import ai_manifest, compare, fm_manifest, read_only, session_directory


def verify(ai_runs, fm_db, sid):
    run = session_directory(ai_runs, sid)
    with closing(read_only(fm_db)) as fm:
        fm.execute("BEGIN")
        archived = fm_manifest(fm, sid)
        compare(ai_manifest(run, sid), archived)
    return {**archived, "fm_storage_verified": True}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ai-runs", type=Path, required=True)
    parser.add_argument("--fm-db", type=Path, required=True)
    parser.add_argument("--session-id", required=True)
    args = parser.parse_args()
    try:
        print(json.dumps(verify(args.ai_runs, args.fm_db, args.session_id), ensure_ascii=False))
    except (ValueError, KeyError, TypeError, OSError, sqlite3.Error) as exc:
        parser.exit(1, f"Archive verification failed: {exc}\n")


if __name__ == "__main__":
    main()
