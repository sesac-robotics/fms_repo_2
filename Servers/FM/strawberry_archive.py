"""FM-owned inspection history and transactional transfer checkpoints."""
from __future__ import annotations

import json
import sqlite3
import time
from contextlib import closing
from pathlib import Path

from strawberry_transport.inspection_map import InspectionMap
from Servers.AI.app.archive_manifest import fm_manifest, read_only
import strawberry_report

CONTROL = ("STARTING", "RUNNING", "STOPPING", "STOP_TIMEOUT")
TERMINAL = ("COMPLETED", "FAILED", "CANCELLED")
COLUMNS = ("session_id", "task_id", "robot_id", "location_id", "phase", "ai_status",
           "completion", "error", "transfer_error", "offset", "summary", "camera_pending", "inspection_map", "coverage",
           "cleanup_state", "cleanup_detail")
UPDATABLE = frozenset(COLUMNS[4:]) - {"offset", "inspection_map"}
READY_FOR_CLEANUP = """phase='STORED' AND ai_status='COMPLETED' AND completion='completed'
    AND camera_pending=0 AND error IS NULL AND transfer_error IS NULL
    AND cleanup_state IN ('MANAGED','VERIFYING','RETRY')"""


class StrawberryArchive:
    def __init__(self, db):
        self.db = db

    def rows(self, condition="", params=()):
        fields = ",".join(COLUMNS)
        rows, _ = self.db.q(f"SELECT {fields} FROM StrawberrySession {condition} ORDER BY rowid DESC", *params)
        return [dict(zip(COLUMNS, row)) for row in rows]

    def get(self, session):
        if not session.startswith("run_"):
            return None
        return next(iter(self.rows("WHERE session_id=?", (session[4:],))), None)

    def create(self, sid, task_id, robot_id, location, *, layout=None, managed=False):
        self.db.q("""INSERT INTO StrawberrySession
            (session_id, task_id, robot_id, location_id, phase, updated, inspection_map, cleanup_state)
            VALUES (?, ?, ?, ?, 'STARTING', ?, ?, ?)""", sid, task_id, robot_id, location, time.time(),
                  json.dumps(layout, ensure_ascii=False) if layout else None, "MANAGED" if managed else None)

    def update(self, sid, **changes):
        if not changes.keys() <= UPDATABLE:
            raise ValueError("Invalid inspection archive field")
        assignments = ", ".join(f"{name}=?" for name in changes)
        self.db.q(f"UPDATE StrawberrySession SET {assignments}, updated=? WHERE session_id=?",
                  *changes.values(), time.time(), sid)

    @staticmethod
    def metadata(row):
        return {
            "session": "run_" + row["session_id"], "session_id": row["session_id"],
            "task_id": str(row["task_id"]), "robot_id": f'mate{row["robot_id"]}',
            "location_id": row["location_id"], "phase": row["phase"],
            "status": (row["ai_status"] if row["phase"] == "STORED"
                       else "FAILED" if row["phase"] == "FAILED" else row["phase"]),
            "ai_status": row["ai_status"], "completion": row["completion"],
            "error": row["error"], "transfer_error": row["transfer_error"],
            "cleanup_state": row["cleanup_state"], "cleanup_detail": row["cleanup_detail"],
        }

    def cleanup_candidates(self):
        rows, _ = self.db.q(f"SELECT session_id FROM StrawberrySession WHERE {READY_FOR_CLEANUP} ORDER BY rowid")
        return [sid for (sid,) in rows]

    def confirmable_manifest(self, sid):
        # Hash images outside the driving DB lock. A stored session's rows are immutable.
        with closing(read_only(Path(self.db.path))) as snapshot:
            snapshot.execute("BEGIN")
            manifest = fm_manifest(snapshot, sid)
        with self.db.lock:
            # FULL syncs the WAL, including the committed objects and PNGs, before AI can reclaim them.
            conn = self.db.c
            previous = conn.execute("PRAGMA synchronous").fetchone()[0]
            conn.execute("PRAGMA synchronous=FULL")
            try:
                with conn:
                    changed = conn.execute(f"""UPDATE StrawberrySession SET cleanup_state='VERIFYING'
                        WHERE session_id=? AND {READY_FOR_CLEANUP}""", (sid,)).rowcount
                    if changed != 1:
                        raise ValueError("FM session is no longer eligible for cleanup")
            finally:
                conn.execute(f"PRAGMA synchronous={previous}")
        return manifest

    def save_page(self, sid, offset, objects, total):
        next_offset = offset + len(objects)
        if next_offset > total or (not objects and offset != total):
            raise ValueError("AI result count differs from the finalized summary")
        with self.db.lock, self.db.c as conn:
            row = conn.execute("SELECT offset FROM StrawberrySession WHERE session_id=?", (sid,)).fetchone()
            if row != (offset,):
                raise ValueError("Result checkpoint changed")
            for index, (item, images, location) in enumerate(objects, offset):
                uid = item["object_uuid"]
                rack, face = location or (None, None)
                conn.execute("""INSERT INTO StrawberryObject
                    (session_id,object_uuid,position,finalized,result,rack_id,face_id) VALUES (?,?,?,?,?,?,?)""",
                             (sid, uid, index, item["finalized"], json.dumps(item["result"], ensure_ascii=False), rack, face))
                conn.executemany("INSERT INTO StrawberryImage VALUES (?,?,?,?,?)",
                                 [(sid, uid, oid, role, sqlite3.Binary(png)) for oid, role, png in images])
            conn.execute("""UPDATE StrawberrySession SET offset=?, phase=?, transfer_error=NULL, updated=?
                            WHERE session_id=?""",
                         (next_offset, "STORED" if next_offset == total else "TRANSFERRING", time.time(), sid))

    def results(self, sid, limit, offset):
        if not 1 <= limit <= 1000 or offset < 0:
            raise ValueError("Invalid pagination")
        rows, _ = self.db.q("""SELECT object_uuid,result,finalized FROM StrawberryObject
            WHERE session_id=? ORDER BY position LIMIT ? OFFSET ?""", sid, limit, offset)
        return [{"object_uuid": uid, "result": json.loads(result), "finalized": ts} for uid, result, ts in rows]

    def object(self, sid, uid):
        rows, _ = self.db.q("""SELECT o.result,o.rack_id,o.face_id,s.inspection_map FROM StrawberryObject o
            JOIN StrawberrySession s USING(session_id) WHERE o.session_id=? AND o.object_uuid=?""", sid, uid)
        if not rows:
            return None
        images, _ = self.db.q("""SELECT observation_id,role FROM StrawberryImage
            WHERE session_id=? AND object_uuid=? ORDER BY role <> 'representative', rowid""", sid, uid)
        result, rack, face, layout = rows[0]
        location = InspectionMap(json.loads(layout) if layout else None).describe(rack, face)
        return {"object_uuid": uid, "result": json.loads(result), "location": location,
                "observations": [{"observation_id": oid, "role": role} for oid, role in images]}

    def image(self, sid, uid, oid):
        rows, _ = self.db.q("""SELECT png FROM StrawberryImage
            WHERE session_id=? AND object_uuid=? AND observation_id=?""", sid, uid, oid)
        return rows[0][0] if rows else None

    def report(self, task_id):
        with self.db.lock:
            cursor = self.db.c.execute(f"SELECT {','.join(COLUMNS)} FROM StrawberrySession WHERE task_id=? ORDER BY rowid",
                                       (task_id,))
            sessions = [dict(zip(COLUMNS, row)) for row in cursor]
            rows = self.db.c.execute(strawberry_report.OBSERVATIONS, (task_id,)).fetchall()
        result = strawberry_report.summarize(rows, sessions)
        return {**result, "sessions": [self.metadata(row) for row in sessions]}

    def report_objects(self, task_id, limit, offset, rack, face, unclassified, disease):
        return strawberry_report.objects(self.db, task_id, limit, offset, rack, face, unclassified, disease)
