"""Canonical proof of a complete strawberry archive, usable by AI and FM independently."""
from __future__ import annotations

import hashlib
import json
import re
import sqlite3
from contextlib import closing
from pathlib import Path

SESSION_ID = re.compile(r"[a-fA-F0-9-]{1,64}")
IDENTITY = re.compile(r"[a-fA-F0-9]{32}")
RECEIPT = "archive_receipt.json"
TOKEN_HEADER = "X-Strawberry-Archive-Token"


def read_only(path):
    return sqlite3.connect(path.resolve().as_uri() + "?mode=ro", uri=True)


def session_directory(root, sid):
    if not SESSION_ID.fullmatch(sid):
        raise ValueError("Invalid inspection session ID")
    run = root.resolve() / ("run_" + sid)
    if run.is_symlink() or not run.is_dir():
        raise FileNotFoundError(sid)
    return run


def manifest(sid, task, robot, area, objects, images):
    object_digest = hashlib.sha256()
    for uid, result in objects:
        if not IDENTITY.fullmatch(uid):
            raise ValueError("Invalid final object identity")
        object_digest.update(uid.encode() + hashlib.sha256(result.encode()).digest())
    image_digest = hashlib.sha256()
    count = 0
    for uid, oid, png in images:
        if not IDENTITY.fullmatch(uid) or not IDENTITY.fullmatch(oid):
            raise ValueError("Invalid observation identity")
        image_digest.update(uid.encode() + oid.encode() + hashlib.sha256(png).digest())
        count += 1
    return {"session_id": sid, "task_id": str(task), "robot_id": robot, "location_id": area,
            "objects": len(objects), "images": count,
            "object_manifest_sha256": object_digest.hexdigest(),
            "image_manifest_sha256": image_digest.hexdigest()}


def ai_manifest(run, sid, *, managed=False):
    status = json.loads((run / "session_status.json").read_bytes())
    if (status.get("session_id") != sid or status.get("status") != "COMPLETED"
            or status.get("completion") != "completed" or status.get("archive_ready") is not True
            or status.get("pending") != 0 or status.get("error") or status.get("problems")):
        raise ValueError("AI session is unfinished, partial, or failed")
    if managed and status.get("archive_managed") is not True:
        raise ValueError("AI session was not opened for automatic archive cleanup")
    items = run / "durable_spool/items"
    if not items.is_dir() or any(items.iterdir()):
        raise ValueError("AI recovery spool is missing or still contains work")

    with closing(read_only(run / "durable_spool/spool.sqlite")) as ai:
        ai.execute("BEGIN")
        if ai.execute("SELECT 1 FROM jobs WHERE state NOT IN ('COMPLETED','UNKNOWN') LIMIT 1").fetchone():
            raise ValueError("AI still has pending or failed inspection jobs")
        objects = ai.execute("SELECT object_uuid,result FROM final_results ORDER BY object_uuid").fetchall()

    # The journal exposes missing observations that an image-directory listing cannot detect.
    expected = {uid for uid, _ in objects}
    observations, journal_objects = set(), set()
    with (run / "objects.jsonl").open(encoding="utf-8") as journal:
        for line in journal:
            row = json.loads(line)
            uid = row["object_id"]
            if row["session_id"] != sid or uid not in expected:
                raise ValueError("Object journal does not match final results")
            journal_objects.add(uid)
            observations.update((uid, obs["observation_id"]) for obs in row["selected_observations"])
    if journal_objects != expected:
        raise ValueError("Object journal is incomplete")
    if any(not IDENTITY.fullmatch(value) for pair in observations for value in pair):
        raise ValueError("Invalid identity in the AI observation journal")
    images = ((uid, oid, (run / "selected" / uid / (oid + ".png")).read_bytes())
              for uid, oid in sorted(observations))
    return manifest(sid, status["task_id"], status["robot_id"], status["location_id"], objects, images)


def fm_manifest(conn, sid):
    stored = conn.execute("""SELECT task_id,robot_id,location_id,phase,ai_status,completion,offset,summary,
                                    camera_pending,transfer_error,error
                             FROM StrawberrySession WHERE session_id=?""", (sid,)).fetchone()
    if not stored or stored[3:6] != ("STORED", "COMPLETED", "completed") or stored[8:] != (0, None, None):
        raise ValueError("FM has not fully stored a successful session")
    task, robot, area = stored[:3]
    objects = conn.execute("""SELECT object_uuid,result FROM StrawberryObject
                              WHERE session_id=? ORDER BY object_uuid""", (sid,)).fetchall()
    if stored[6] != len(objects) or json.loads(stored[7])["finalized_count"] != len(objects):
        raise ValueError("FM object count differs from the finalized summary")
    images = conn.execute("""SELECT object_uuid,observation_id,png FROM StrawberryImage
                             WHERE session_id=? ORDER BY object_uuid,observation_id""", (sid,))
    return manifest(sid, task, f"mate{robot}", area, objects, images)


def compare(ai, fm):
    if any(ai[k] != fm[k] for k in ("session_id", "task_id", "robot_id", "location_id")):
        raise ValueError("AI and FM disagree about the session, mission, robot or area")
    if any(ai[k] != fm[k] for k in ("objects", "object_manifest_sha256")):
        raise ValueError("AI and FM final object data differ")
    if ai["images"] > fm["images"]:
        raise ValueError("FM has missing observation PNGs")
    if any(ai[k] != fm[k] for k in ("images", "image_manifest_sha256")):
        raise ValueError("AI and FM observation PNGs differ")
