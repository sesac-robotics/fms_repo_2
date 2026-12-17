"""FM-owned inspection history and transactional transfer checkpoints."""
from __future__ import annotations

import json
import sqlite3
import time

CONTROL = ("STARTING", "RUNNING", "STOPPING", "STOP_TIMEOUT")
TERMINAL = ("COMPLETED", "FAILED", "CANCELLED")
COLUMNS = ("session_id", "task_id", "robot_id", "location_id", "phase", "ai_status",
           "completion", "error", "transfer_error", "offset", "summary", "camera_pending")
UPDATABLE = frozenset(COLUMNS[4:]) - {"offset"}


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

    def create(self, sid, task_id, robot_id, location):
        self.db.q("""INSERT INTO StrawberrySession
            (session_id, task_id, robot_id, location_id, phase, updated)
            VALUES (?, ?, ?, ?, 'STARTING', ?)""", sid, task_id, robot_id, location, time.time())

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
        }

    def save_page(self, sid, offset, objects, total):
        next_offset = offset + len(objects)
        if next_offset > total or (not objects and offset != total):
            raise ValueError("AI result count differs from the finalized summary")
        with self.db.lock, self.db.c as conn:
            row = conn.execute("SELECT offset FROM StrawberrySession WHERE session_id=?", (sid,)).fetchone()
            if row != (offset,):
                raise ValueError("Result checkpoint changed")
            for index, (item, images) in enumerate(objects, offset):
                uid = item["object_uuid"]
                conn.execute("INSERT INTO StrawberryObject VALUES (?,?,?,?,?)",
                             (sid, uid, index, item["finalized"], json.dumps(item["result"], ensure_ascii=False)))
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
        rows, _ = self.db.q("SELECT result FROM StrawberryObject WHERE session_id=? AND object_uuid=?", sid, uid)
        if not rows:
            return None
        images, _ = self.db.q("""SELECT observation_id,role FROM StrawberryImage
            WHERE session_id=? AND object_uuid=? ORDER BY role <> 'representative', rowid""", sid, uid)
        return {"object_uuid": uid, "result": json.loads(rows[0][0]),
                "observations": [{"observation_id": oid, "role": role} for oid, role in images]}

    def image(self, sid, uid, oid):
        rows, _ = self.db.q("""SELECT png FROM StrawberryImage
            WHERE session_id=? AND object_uuid=? AND observation_id=?""", sid, uid, oid)
        return rows[0][0] if rows else None
