"""관제 DB (SQLite 파일 하나, 12-16). 표 9개 = FM.sql (11-30 설계: UserInfo · RobotInfo · TaskInfo · RequestStop · RobotLog
+ 딸기 StrawberrySession · StrawberryObject · StrawberryImage + CCTV CctvEvent).
FM 만 이 파일을 읽고 쓴다. 웹은 계정도 FM 에 묻는다 (api.py /users). 시각은 한국 시간 글자 (2026-12-16T15:30:12.345)."""
from __future__ import annotations

import json
import os
import sqlite3
import threading
import time

SCHEMA = os.path.join(os.path.dirname(os.path.abspath(__file__)), "FM.sql")   # 표 9개 만드는 명령
ROLE = {"load": "상차", "unload": "하차"}
SEED = [("관리자", None, "admin"), ("김현장", "880412", "worker"), ("이수확", "950727", "worker")]   # 처음 한 번 (예전 web.db 와 같음)


def kst(ts):
    """time.time() → 한국 시간 글자. None 이면 None"""
    if ts is None:
        return None
    return time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(ts + 9 * 3600)) + f".{int(ts * 1000) % 1000:03d}"


class Db:
    def __init__(self, path, robots: dict[int, str] | None = None, old_web_db=None, now=time.time):
        self.path, self.now = path, now
        self.lock = threading.Lock()
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        self.c = sqlite3.connect(path, check_same_thread=False)
        self.c.execute("PRAGMA journal_mode=WAL")
        self.c.execute("PRAGMA synchronous=NORMAL")
        self.c.execute("PRAGMA foreign_keys=ON")
        with open(SCHEMA, encoding="utf-8") as f:
            self.c.executescript(f.read())
        if "end_reason" not in [r[1] for r in self.c.execute("PRAGMA table_info(TaskInfo)")]:   # 12-16 전에 만든 FM.db: 칸 추가
            self.c.execute("ALTER TABLE TaskInfo ADD COLUMN end_reason TEXT CHECK (end_reason IN ('완료', '작업자 취소', '관리자 복귀', '관제 중단'))")
        for table, columns in (("StrawberrySession", ("inspection_map", "coverage", "cleanup_state", "cleanup_detail")),
                               ("StrawberryObject", ("rack_id", "face_id"))):   # feature/strawberry_edit 12-17 그대로
            present = {r[1] for r in self.c.execute(f"PRAGMA table_info({table})")}
            for column in columns:
                if column not in present:
                    self.c.execute(f"ALTER TABLE {table} ADD COLUMN {column} TEXT")
        if not self.c.execute("SELECT 1 FROM UserInfo").fetchone():
            self._first_users(old_web_db)
        for rid in robots or {}:
            self.c.execute("INSERT OR IGNORE INTO RobotInfo(robot_id, robot_name, robot_state, updated_at) VALUES(?,?,?,?)",
                           (rid, f"mate{rid}", "INIT", kst(now())))
        # 관제가 꺼지면서 끝나지 않은 작업 = 이어서 할 수 없음 (작업은 관제 메모리에서 돌아감) → 취소로
        self.left = self.c.execute("UPDATE TaskInfo SET task_state = 'CANCELED', end_reason = '관제 중단', finished_at = ? "
                                   "WHERE task_state IN ('WAITING', 'ASSIGNED', 'IN_PROGRESS')",
                                   (kst(now()),)).rowcount
        self.c.commit()

    def _first_users(self, old):
        """처음 한 번: 예전 웹 계정 파일(web.db 의 user 표)이 있으면 번호 그대로 옮기고, 없으면 관리자 + 시험용 작업자 둘"""
        rows = []
        if old and os.path.exists(old):
            try:
                o = sqlite3.connect(old)
                rows = o.execute("SELECT user_id, nick_name, birth, role FROM user ORDER BY user_id").fetchall()
                o.close()
            except sqlite3.Error:
                rows = []
        if rows:
            self.c.executemany("INSERT INTO UserInfo(user_id, nick_name, birth, role) VALUES(?,?,?,?)", rows)
            print(f"DB: 예전 웹 계정 {len(rows)}개를 옮김 ({old})", flush=True)
        else:
            self.c.executemany("INSERT INTO UserInfo(nick_name, birth, role) VALUES(?,?,?)", SEED)
        if not self.c.execute("SELECT 1 FROM UserInfo WHERE user_id = 1 AND role = 'admin'").fetchone():
            self.c.execute("INSERT OR IGNORE INTO UserInfo(user_id, nick_name, birth, role) VALUES(1, '관리자', NULL, 'admin')")

    def q(self, sql, *a):
        with self.lock:
            cur = self.c.execute(sql, a)
            rows = cur.fetchall()
            self.c.commit()
            return rows, cur

    # ---------- 작업 ----------
    def last_task_id(self):
        return self.q("SELECT COALESCE(MAX(task_id), 0) FROM TaskInfo")[0][0][0]

    def add_task(self, t):
        stops = ([(i + 1, s["location_id"], ROLE[s["kind"]]) for i, s in enumerate(t.stops)] if t.type == "load" else
                 [(i + 1, p, "순찰") for i, p in enumerate(t.points)] if t.type == "patrol" else [(1, t.location_id, "호출")])
        user = t.user if self.q("SELECT 1 FROM UserInfo WHERE user_id = ?", t.user)[0] else 1   # 모르는 사람(시험 도구) = 관리자 이름으로
        with self.lock:
            self.c.execute("INSERT OR REPLACE INTO TaskInfo(task_id, user_id, user_name, task_type, requested_at, task_state) VALUES(?,?,?,?,?,?)",
                           (t.id, user, t.user_name, t.type, kst(t.requested_at), t.status))
            self.c.executemany("INSERT OR REPLACE INTO RequestStop VALUES(?,?,?,?)", [(t.id, *s) for s in stops])
            self.c.commit()

    def save_task(self, t):
        extra = {"route_id": t.route_id, "anomalies": len(t.found), "counts": t.counts} if t.type == "patrol" else \
                {"person_id": t.person_id} if t.type == "follow" else None
        self.q("UPDATE TaskInfo SET robot_id = ?, assigned_at = ?, started_at = ?, finished_at = ?, task_state = ?, end_reason = ?, detail = ? WHERE task_id = ?",
               t.robot_id, kst(t.assigned_at), kst(t.started_at), kst(t.finished_at), t.status, t.end_reason,
               json.dumps(extra, ensure_ascii=False) if extra else None, t.id)

    def tasks(self, limit=100, before=None):
        rows, _ = self.q("SELECT task_id, user_id, user_name, task_type, robot_id, requested_at, assigned_at, started_at, finished_at, task_state, end_reason, detail "
                         "FROM TaskInfo WHERE (? IS NULL OR task_id < ?) ORDER BY task_id DESC LIMIT ?", before, before, limit)
        keys = ("task_id", "user_id", "user_name", "task_type", "robot_id", "requested_at", "assigned_at", "started_at", "finished_at", "task_state", "end_reason", "detail")
        out = [dict(zip(keys, r)) for r in rows]
        for d in out:
            d["detail"] = json.loads(d["detail"]) if d["detail"] else None
            d["stops"] = [dict(zip(("stop_order", "point_code", "stop_role"), s)) for s in
                          self.q("SELECT stop_order, point_code, stop_role FROM RequestStop WHERE task_id = ? ORDER BY stop_order", d["task_id"])[0]]
        return out

    def save_robot(self, rid, state):
        """상태가 바뀔 때만 (배터리 · 위치는 저장 안 함: 관제 화면이 로봇에서 바로 받음)"""
        self.q("INSERT INTO RobotInfo(robot_id, robot_name, robot_state, updated_at) VALUES(?,?,?,?) "
               "ON CONFLICT(robot_id) DO UPDATE SET robot_state = excluded.robot_state, updated_at = excluded.updated_at",
               rid, f"mate{rid}", state, kst(self.now()))

    # ---------- 기록 ----------
    def add_log(self, robot_id, task_id, stop_order, point, event_type, at, detail):
        _, cur = self.q("INSERT INTO RobotLog(robot_id, task_id, stop_order, point_code, event_type, logged_at, detail) VALUES(?,?,?,?,?,?,?)",
                        robot_id, task_id, stop_order, point, event_type, at,
                        json.dumps(detail, ensure_ascii=False) if detail is not None else None)
        return cur.lastrowid

    def logs(self, robot_id=None, task_id=None, event_type=None, since=None, until=None, before=None, limit=100):
        w, a = [], []
        for cond, val in (("robot_id = ?", robot_id), ("task_id = ?", task_id), ("event_type = ?", event_type),
                          ("logged_at >= ?", since), ("log_id < ?", before)):
            if val is not None:
                w.append(cond); a.append(val)
        if until is not None:
            w.append("substr(logged_at, 1, ?) <= ?"); a += [len(until), until]
        rows, _ = self.q("SELECT log_id, logged_at, robot_id, task_id, stop_order, point_code, event_type, detail FROM RobotLog"
                         + (" WHERE " + " AND ".join(w) if w else "") + " ORDER BY log_id DESC LIMIT ?", *a, limit + 1)
        keys = ("log_id", "logged_at", "robot_id", "task_id", "stop_order", "point_code", "event_type", "detail")
        out = [dict(zip(keys, r)) for r in rows]
        for d in out:
            d["logged_at"] = d["logged_at"][:19]          # 화면 · 예전 모양과 같게 (초까지)
            d["detail"] = json.loads(d["detail"]) if d["detail"] else None
        return out

    # ---------- 계정 (웹이 api.py 를 통해 부름) ----------
    U = "SELECT user_id, nick_name, birth, role FROM UserInfo WHERE deleted_at IS NULL"

    @staticmethod
    def _u(r):
        return dict(zip(("user_id", "nick_name", "birth", "role"), r))

    def login(self, name, birth):
        rows, _ = self.q(self.U + " AND role = 'worker' AND nick_name = ? AND birth = ?", name, birth)
        return self._u(rows[0]) if rows else None

    def users(self):
        return [self._u(r) for r in self.q(self.U + " AND role = 'worker' ORDER BY user_id")[0]]

    def user(self, uid):
        rows, _ = self.q(self.U + " AND role = 'worker' AND user_id = ?", uid)
        return self._u(rows[0]) if rows else None

    def add_user(self, name, birth):
        _, cur = self.q("INSERT INTO UserInfo(nick_name, birth, role) VALUES(?,?,'worker')", name, birth)   # 겹치면 sqlite3.IntegrityError
        return self.user(cur.lastrowid)

    def change_user(self, uid, name, birth):
        self.q("UPDATE UserInfo SET nick_name = ?, birth = ? WHERE user_id = ? AND deleted_at IS NULL", name, birth, uid)
        return self.user(uid)

    def remove_user(self, uid):
        """줄은 남기고(그 사람이 요청한 작업 기록의 '누가' 가 남도록) 생년월일은 비움 + 지운 시각. 다시 오면 새로 등록"""
        self.q("UPDATE UserInfo SET birth = NULL, deleted_at = ? WHERE user_id = ? AND role = 'worker' AND deleted_at IS NULL", kst(self.now()), uid)
