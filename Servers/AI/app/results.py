"""Read durable strawberry sessions without mutating their recovery queues."""
from __future__ import annotations

import json
import sqlite3
from pathlib import Path

from .archive_manifest import RECEIPT


def _session(root: Path, session: str) -> Path:
    if not session.startswith('run_') or '/' in session or '\\' in session:
        raise ValueError('invalid session')
    root = Path(root).resolve()
    path = (root / session).resolve()
    if path.parent != root or not path.is_dir() or (path / RECEIPT).is_file():
        raise FileNotFoundError(session)
    return path


def sessions(root: Path, *, task_id: str | None = None) -> list[dict]:
    root = Path(root)
    if not root.is_dir():
        return []
    result = []
    for path in sorted(root.glob('run_*'), reverse=True):
        if not path.is_dir() or path.is_symlink() or (path / RECEIPT).is_file():
            continue
        try:
            status = json.loads((path / 'session_status.json').read_text())
        except (OSError, ValueError):
            status = {'status': 'UNKNOWN'}
        if task_id is None or str(status.get('task_id', '')) == task_id:
            result.append({'session': path.name, **status})
    if task_id is not None:
        def modified(row):
            try:
                return (root / row['session']).stat().st_mtime_ns
            except FileNotFoundError:
                return 0
        result.sort(key=lambda row: (row.get('status') == 'RUNNING', modified(row)), reverse=True)
    return result


def results(root: Path, session: str, limit: int = 100, offset: int = 0) -> list[dict]:
    if not 1 <= limit <= 1000 or offset < 0:
        raise ValueError('invalid pagination')
    db = _session(root, session) / 'durable_spool' / 'spool.sqlite'
    if not db.is_file():
        return []
    with sqlite3.connect(db.resolve().as_uri() + '?mode=ro', uri=True) as conn:
        rows = conn.execute('SELECT object_uuid, result, finalized FROM final_results ORDER BY finalized, object_uuid LIMIT ? OFFSET ?', (limit, offset)).fetchall()
    return [{'object_uuid': uid, 'result': json.loads(value), 'finalized': ts} for uid, value, ts in rows]
