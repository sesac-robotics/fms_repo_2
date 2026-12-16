"""Read the existing strawberry preview, selected observations and SQLite spool."""
from __future__ import annotations

import asyncio
import json
import os
import re
import sqlite3
import time
from collections import Counter
from contextlib import closing, contextmanager
from pathlib import Path

from .results import _session

SESSION_ID = re.compile(r"run_(?:active|[a-fA-F0-9-]{1,64})")
OBSERVATION_ID = re.compile(r"[a-fA-F0-9]{32}")
KINDS = {
    "ripeness": ("$.result.attributes.ripeness.label", ("ripe", "semiripe", "unripe")),
    "disease": ("$.result.attributes.class_name", ("정상", "잿빛곰팡이병", "흰가루병")),
}
RECENT_LIMIT = 8
PREVIEW_TIMEOUT = 4
PREVIEW_OVERLAYS = ("tracking", "boxes")


def session_path(root, session):
    if not SESSION_ID.fullmatch(session):
        raise ValueError("Invalid session")
    return _session(root, session)


def read_json(path):
    try:
        return json.loads(path.read_text())
    except (FileNotFoundError, ValueError):
        return {}


@contextmanager
def snapshot(run):
    path = run / "durable_spool" / "spool.sqlite"
    if not path.is_file():
        yield None, set()
        return
    with closing(sqlite3.connect(path.as_uri() + "?mode=ro", uri=True, timeout=1)) as db:
        db.execute("PRAGMA query_only=ON")
        db.execute("BEGIN")
        tables = {row[0] for row in db.execute("SELECT name FROM sqlite_master WHERE type='table'")}
        yield db, tables


def aggregate(db):
    result = {"finalized_count": 0, "attributes": {}}
    for kind, (label_path, classes) in KINDS.items():
        counts = dict.fromkeys((*classes, "uncertain", "failed", "not_inspected"), 0)
        if db is not None:
            rows = db.execute("""
                SELECT json_extract(value, '$.state'),
                       json_extract(value, '$.inspection_executed'),
                       json_extract(value, ?), count(*)
                FROM (SELECT json_extract(result, ?) AS value FROM final_results)
                GROUP BY 1, 2, 3
            """, (label_path, f"$.attributes.{kind}"))
            for state, executed, label, count in rows:
                if executed == 0 or state is None:
                    counts["not_inspected"] += count
                elif state == "FAILED":
                    counts["failed"] += count
                elif state == "COMPLETED" and label in classes:
                    counts[label] += count
                else:
                    counts["uncertain"] += count
        result["attributes"][kind] = counts
        result["finalized_count"] = sum(counts.values())
    return result


def crop_path(run, uid, observation):
    if not OBSERVATION_ID.fullmatch(uid) or not OBSERVATION_ID.fullmatch(observation):
        raise ValueError("Invalid object or observation ID")
    selected = run / "selected" / uid / f"{observation}.png"
    path = selected.resolve()
    if path != selected or not path.is_file() or not path.stat().st_size:
        raise FileNotFoundError(observation)
    return path


def recent_objects(run):
    # This journal is appended before the associated inspection pair is submitted.
    try:
        with (run / "objects.jsonl").open("rb") as journal:
            end = journal.seek(0, 2)
            start = max(0, end - 256 * 1024)
            journal.seek(start)
            if start:
                journal.readline()
            lines = journal.read(end - journal.tell()).splitlines() if journal.tell() < end else []
    except FileNotFoundError:
        return []
    selected = []
    seen = set()
    for line in reversed(lines):
        try:
            row = json.loads(line)
        except ValueError:
            continue
        uid = row["object_id"]
        if uid in seen or not row["selected_observations"]:
            continue
        seen.add(uid)
        observations = sorted(row["selected_observations"],
                              key=lambda item: (item["quality"]["score"], item["frame_id"]), reverse=True)
        representative = observations[0]["observation_id"]
        try:
            crop_path(run, uid, representative)
        except FileNotFoundError:
            continue
        selected.append({"object_uuid": uid, "track_id": row.get("track_id"),
                         "observation_id": representative})
        if len(selected) == RECENT_LIMIT:
            break
    return selected


def object_states(db, tables, objects):
    if not objects:
        return
    marks = ",".join("?" for _ in objects)
    ids = [row["object_uuid"] for row in objects]
    final = {}
    if "final_results" in tables:
        final = {uid: json.loads(result) for uid, result in db.execute(
            f"SELECT object_uuid, result FROM final_results WHERE object_uuid IN ({marks})", ids)}
    jobs = {}
    if "jobs" in tables:
        for uid, state in db.execute(f"""
            SELECT json_extract(info, '$.object_uuid'), state FROM jobs
            WHERE json_extract(info, '$.object_uuid') IN ({marks})
        """, ids):
            jobs.setdefault(uid, Counter())[state] += 1
    for row in objects:
        uid = row["object_uuid"]
        states = jobs.get(uid, Counter())
        result = final.get(uid)
        outcome = []
        if result is not None:
            progress = "completed"
            for kind, item in result.get("attributes", {}).items():
                if item.get("inspection_executed") is False:
                    outcome.append({"kind": kind, "state": "not_inspected"})
                elif item.get("state") in ("FAILED", "UNKNOWN"):
                    outcome.append({"kind": kind, "state": {"FAILED": "failed", "UNKNOWN": "uncertain"}[item["state"]]})
        elif states["RUNNING"] or (states["QUEUED"] and sum(states.values()) > states["QUEUED"]):
            progress = "running"
        elif states["QUEUED"]:
            progress = "queued"
        else:
            progress = "checking"
        row.update(progress=progress, outcomes=outcome)


def file_version(path):
    try:
        stat = path.stat()
        return stat.st_mtime_ns if stat.st_size else None
    except FileNotFoundError:
        return None


def video_status(run, status):
    preview = read_json(run / "preview.json")
    overlay = preview.get("preview_overlay")
    version = file_version(run / "preview.jpg") if overlay in PREVIEW_OVERLAYS else None
    live = status.get("status") == "RUNNING" and version is not None and time.time_ns() - version < PREVIEW_TIMEOUT * 10**9
    return {"available": version is not None, "live": live, "overlay": overlay}, preview


def monitor(run, view=None):
    status = read_json(run / "session_status.json")
    session = {"session": run.name, "status": "UNKNOWN", **status}
    if view == "video":
        video, _ = video_status(run, status)
        return {"session": session, "video": video}

    objects = recent_objects(run) if view != "summary" else []
    with snapshot(run) as (db, tables):
        summary = aggregate(db if "final_results" in tables else None)
        object_states(db, tables, objects)
    if view == "summary":
        return {"session": session, "summary": summary}
    video, preview = video_status(run, status)
    return {"session": session, "video": video, "recent": objects, "summary": summary,
            "tracking_count": sum(obj.get("tracking") == "active" for obj in preview.get("objects", []))
            if video["live"] else None}


def object_observations(run, uid):
    if not OBSERVATION_ID.fullmatch(uid):
        raise ValueError("Invalid object ID")
    with snapshot(run) as (db, tables):
        original = (db.execute("""
            SELECT info FROM jobs WHERE json_extract(info, '$.object_uuid') = ?
              AND json_extract(info, '$.attempt') = 0 ORDER BY rowid LIMIT 1
        """, (uid,)).fetchone() if "jobs" in tables else None)
        final = (db.execute("SELECT result FROM final_results WHERE object_uuid = ?", (uid,)).fetchone()
                 if "final_results" in tables else None)
    job = json.loads(original[0]) if original else {}
    primary = job.get("observation_id")
    backups = {item["observation_id"] for item in job.get("backups", [])}
    result = json.loads(final[0]) if final else None
    selected = run / "selected" / uid
    observations = []
    if selected.is_dir():
        for path in sorted(selected.glob("*.png")):
            oid = path.stem
            if not OBSERVATION_ID.fullmatch(oid):
                continue
            try:
                crop_path(run, uid, oid)
            except FileNotFoundError:
                continue
            role = "representative" if oid == primary else "alternate" if oid in backups else "selected"
            observations.append({"observation_id": oid, "role": role})
    if not observations and result is None:
        raise FileNotFoundError(uid)
    observations.sort(key=lambda item: item["role"] != "representative")
    return {"object_uuid": uid, "observations": observations, "result": result}


def read_frame(path, last):
    try:
        with path.open("rb") as frame:
            version = os.fstat(frame.fileno()).st_mtime_ns
            return (version, frame.read()) if version != last else (last, None)
    except FileNotFoundError:
        return last, None


async def preview_stream(run):
    path = run / "preview.jpg"
    last = None
    deadline = time.monotonic() + PREVIEW_TIMEOUT
    while time.monotonic() < deadline:
        last, jpeg = await asyncio.to_thread(read_frame, path, last)
        if jpeg:
            yield (b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                   + str(len(jpeg)).encode() + b"\r\n\r\n" + jpeg + b"\r\n")
            if read_json(run / "session_status.json").get("status") != "RUNNING":
                break
            deadline = time.monotonic() + PREVIEW_TIMEOUT
        await asyncio.sleep(0.05)
    yield b"--frame--\r\n"
