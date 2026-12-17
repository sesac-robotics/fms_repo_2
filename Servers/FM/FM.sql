-- FarmMate 관제 DB (SQLite, 12-16) — 11-30 설계(MySQL)의 표 5개를 SQLite 로
-- 관제(Servers/FM/db.py)가 켤 때 이 파일을 실행해 Servers/FM/run/FM.db 를 만든다 (이미 있으면 그대로, IF NOT EXISTS)
-- 손으로 만들기: python3 -c "import sqlite3; sqlite3.connect('test.db').executescript(open('Servers/FM/FM.sql').read())"
-- 시각은 한국 시간 글자 (2026-12-16T15:30:12.345)

CREATE TABLE IF NOT EXISTS UserInfo (
  user_id    INTEGER PRIMARY KEY AUTOINCREMENT,
  nick_name  TEXT NOT NULL,
  birth      TEXT,
  role       TEXT NOT NULL CHECK (role IN ('worker', 'admin')),
  deleted_at TEXT,                                    -- 지운 시각 (그만둔 사람: 줄은 남기고 생년월일은 비움, 작업 기록의 '누가' 는 남음)
  CHECK (role = 'admin' OR birth IS NOT NULL OR deleted_at IS NOT NULL)
);
CREATE UNIQUE INDEX IF NOT EXISTS uq_user_name_birth ON UserInfo(nick_name, birth) WHERE deleted_at IS NULL;
-- 로봇 명부 + 마지막 상태 (로봇마다 한 줄, 덮어씀). 상태가 바뀔 때만 고침. 배터리 · 위치는 저장 안 함 (화면은 관제가 로봇에서 바로 받음)
CREATE TABLE IF NOT EXISTS RobotInfo (
  robot_id    INTEGER PRIMARY KEY,
  robot_name  TEXT NOT NULL,
  robot_state TEXT NOT NULL,
  updated_at  TEXT NOT NULL
);
CREATE TABLE IF NOT EXISTS TaskInfo (
  task_id      INTEGER PRIMARY KEY,
  user_id      INTEGER NOT NULL REFERENCES UserInfo(user_id),
  user_name    TEXT,
  task_type    TEXT NOT NULL CHECK (task_type IN ('load', 'patrol', 'follow')),
  robot_id     INTEGER REFERENCES RobotInfo(robot_id),
  requested_at TEXT NOT NULL,
  assigned_at  TEXT,
  started_at   TEXT,
  finished_at  TEXT,
  task_state   TEXT NOT NULL DEFAULT 'WAITING'
               CHECK (task_state IN ('WAITING', 'ASSIGNED', 'IN_PROGRESS', 'COMPLETED', 'FAILED', 'CANCELED')),
  end_reason   TEXT CHECK (end_reason IN ('완료', '작업자 취소', '관리자 복귀', '관제 중단')),   -- 끝난 이유 (끝나기 전 NULL)
  detail       TEXT
);
CREATE INDEX IF NOT EXISTS ix_task_state ON TaskInfo(task_state, requested_at);
CREATE TABLE IF NOT EXISTS RequestStop (
  task_id    INTEGER NOT NULL REFERENCES TaskInfo(task_id),
  stop_order INTEGER NOT NULL CHECK (stop_order >= 1),
  point_code TEXT NOT NULL,
  stop_role  TEXT NOT NULL CHECK (stop_role IN ('상차', '하차', '순찰', '호출')),
  PRIMARY KEY (task_id, stop_order)
);
CREATE TABLE IF NOT EXISTS RobotLog (
  log_id     INTEGER PRIMARY KEY AUTOINCREMENT,
  robot_id   INTEGER NOT NULL REFERENCES RobotInfo(robot_id),
  task_id    INTEGER REFERENCES TaskInfo(task_id),
  stop_order INTEGER,
  point_code TEXT,
  event_type TEXT NOT NULL,
  logged_at  TEXT NOT NULL,
  detail     TEXT
);
CREATE INDEX IF NOT EXISTS ix_log_robot_time ON RobotLog(robot_id, logged_at);
CREATE INDEX IF NOT EXISTS ix_log_type_time ON RobotLog(event_type, logged_at);
CREATE INDEX IF NOT EXISTS ix_log_time ON RobotLog(logged_at);
