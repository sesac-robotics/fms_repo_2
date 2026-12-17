"""Reclaim an AI session only after FM proves its own durable archive."""
from __future__ import annotations

import json
import logging
import os
import shutil
import threading
import time

from .archive_manifest import RECEIPT, ai_manifest, compare, session_directory

LOG = logging.getLogger(__name__)
LOCK = threading.Lock()
DIRECTORIES = ("selected", "durable_spool")
FILES = ("session_status.json", "preview.jpg", "preview.json", "frames_ai.jsonl",
         "transport_metrics.json", "objects.jsonl", "observations.jsonl", "inspections.jsonl", "batches.jsonl")


def _write_receipt(run, receipt):
    temp = run / (RECEIPT + ".tmp")
    flags = os.O_WRONLY | os.O_CREAT | os.O_TRUNC | os.O_NOFOLLOW
    with os.fdopen(os.open(temp, flags, 0o600), "w", encoding="utf-8") as file:
        json.dump(receipt, file, ensure_ascii=False)
        file.flush()
        os.fsync(file.fileno())
    temp.replace(run / RECEIPT)
    fd = os.open(run, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def _payload(run):
    return [run / name for name in (*DIRECTORIES, *FILES, *(name + ".tmp" for name in FILES))]


def _bytes(paths):
    return sum(file.stat().st_size for path in paths
               for file in (path.rglob("*") if path.is_dir() else (path,))
               if not file.is_symlink() and file.is_file())


def _receipt(run, sid):
    path = run / RECEIPT
    if path.is_symlink():
        raise ValueError("Unexpected archive receipt link")
    receipt = json.loads(path.read_bytes())
    if receipt["manifest"]["session_id"] != sid or receipt["state"] not in ("PURGING", "PURGED"):
        raise ValueError("Invalid archive cleanup receipt")
    return receipt


def _purge(run, receipt):
    if receipt["state"] == "PURGED":
        return receipt
    paths = _payload(run)
    if any(path.is_symlink() for path in paths):
        raise ValueError("AI session contains a linked payload")
    for path in paths:
        if path.is_dir() and path.name in DIRECTORIES:
            shutil.rmtree(path)
        else:
            path.unlink(missing_ok=True)
    receipt = {**receipt, "state": "PURGED", "purged_at": time.time()}
    _write_receipt(run, receipt)
    return receipt


def confirm(root, sid, archived):
    with LOCK:
        run = session_directory(root, sid)
        try:
            receipt = _receipt(run, sid)
        except FileNotFoundError:
            if any(path.is_symlink() for path in _payload(run)):
                raise ValueError("AI session contains a linked payload")
            source = ai_manifest(run, sid, managed=True)
            compare(source, archived)
            receipt = {"state": "PURGING", "manifest": source,
                       "payload_bytes": _bytes(_payload(run)), "verified_at": time.time()}
            _write_receipt(run, receipt)
        else:
            compare(receipt["manifest"], archived)
        return _purge(run, receipt)


def resume(root):
    with LOCK:
        for path in root.glob("run_*/" + RECEIPT):
            sid = path.parent.name.removeprefix("run_")
            try:
                run = session_directory(root, sid)
                _purge(run, _receipt(run, sid))
            except (OSError, ValueError, KeyError, TypeError):
                LOG.exception("Strawberry archive cleanup could not resume for %s", sid)
