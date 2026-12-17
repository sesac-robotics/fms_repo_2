"""Read-only verification before retiring a completed AI inspection directory."""
from __future__ import annotations

import argparse
import hashlib
import json
import re
import sqlite3
from contextlib import closing
from pathlib import Path


def read_only(path):
    return sqlite3.connect(path.resolve().as_uri() + "?mode=ro", uri=True)


def verify(ai_runs, fm_db, sid):
    if not re.fullmatch(r"[a-fA-F0-9-]{1,64}", sid):
        raise ValueError("Invalid inspection session ID")
    run = ai_runs.resolve() / ("run_" + sid)
    status = json.loads((run / "session_status.json").read_bytes())
    if (status.get("session_id") != sid or status.get("status") != "COMPLETED"
            or status.get("completion") != "completed" or status.get("archive_ready") is not True
            or status.get("pending") != 0):
        raise ValueError("AI session is unfinished, partial, or failed")
    items = run / "durable_spool/items"
    if not items.is_dir() or any(items.iterdir()):
        raise ValueError("AI recovery spool is missing or still contains work")

    with closing(read_only(run / "durable_spool/spool.sqlite")) as ai, closing(read_only(fm_db)) as fm:
        ai.execute("BEGIN")
        fm.execute("BEGIN")
        if ai.execute("SELECT 1 FROM jobs WHERE state NOT IN ('COMPLETED','UNKNOWN') LIMIT 1").fetchone():
            raise ValueError("AI still has pending or failed inspection jobs")
        stored = fm.execute("""SELECT task_id,robot_id,location_id,phase,ai_status,completion,offset,summary,
                                       camera_pending,transfer_error
                                FROM StrawberrySession WHERE session_id=?""", (sid,)).fetchone()
        if not stored or stored[3:6] != ("STORED", "COMPLETED", "completed") or stored[8:] != (0, None):
            raise ValueError("FM has not fully stored a successful session")
        task, robot, area = stored[:3]
        if (str(task), f"mate{robot}", area) != (str(status["task_id"]), status["robot_id"], status["location_id"]):
            raise ValueError("AI and FM disagree about the mission, robot or area")
        expected = dict(ai.execute("SELECT object_uuid,result FROM final_results"))
        archived = dict(fm.execute("SELECT object_uuid,result FROM StrawberryObject WHERE session_id=?", (sid,)))
        total = len(expected)
        if stored[6] != total or json.loads(stored[7])["finalized_count"] != total or archived != expected:
            raise ValueError("AI and FM final object data differ")

        # The journal provides the intended observation set, even if a file was lost before transfer.
        expected_images = set()
        journal_objects = set()
        with (run / "objects.jsonl").open(encoding="utf-8") as journal:
            for line in journal:
                row = json.loads(line)
                uid = row["object_id"]
                if row["session_id"] != sid or uid not in expected:
                    raise ValueError("Object journal does not match final results")
                journal_objects.add(uid)
                expected_images.update((uid, obs["observation_id"]) for obs in row["selected_observations"])
        if journal_objects != expected.keys():
            raise ValueError("Object journal is incomplete")
        if any(not re.fullmatch(r"[a-fA-F0-9]{32}", value) for pair in expected_images for value in pair):
            raise ValueError("Invalid identity in the AI observation journal")
        digest = hashlib.sha256()
        found = set()
        images = fm.execute("""SELECT object_uuid,observation_id,png FROM StrawberryImage
                                WHERE session_id=? ORDER BY object_uuid,observation_id""", (sid,))
        for uid, oid, png in images:
            if (uid, oid) not in expected_images:
                raise ValueError("Unexpected FM observation")
            if (run / "selected" / uid / (oid + ".png")).read_bytes() != png:
                raise ValueError(f"Observation PNG differs: {uid}/{oid}")
            found.add((uid, oid))
            digest.update(uid.encode() + oid.encode() + hashlib.sha256(png).digest())
        if found != expected_images:
            raise ValueError("FM has missing observation PNGs")
    return {"session_id": sid, "task_id": task, "objects": total, "images": len(found),
            "image_manifest_sha256": digest.hexdigest(), "fm_storage_verified": True}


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
