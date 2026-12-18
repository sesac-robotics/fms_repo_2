"""CCTV event ingress. Runs beside FM; writes its own table in the FM SQLite DB."""
from __future__ import annotations

import argparse
from contextlib import contextmanager
from datetime import datetime, timezone
from functools import partial
import hmac
import io
import zipfile
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
from pathlib import Path
import sqlite3
from urllib.parse import parse_qs, urlsplit

MAX_BODY = 16384
MAX_SNAPSHOT = 2 * 1024 * 1024
LABELS = {"wild pig": "WILD_BOAR_DETECTED", "person": "PERSON_DETECTED"}


def validate_event(body):
    if not isinstance(body, dict):
        raise ValueError("event must be an object")
    required = {"event_id", "camera_id", "event", "object", "confidence", "timestamp", "pan", "tilt", "bbox", "frame_size", "zone_id"}
    if set(body) != required:
        raise ValueError("unexpected or missing event fields")
    eid = body['event_id']
    if not isinstance(eid, str) or not 1 <= len(eid) <= 128 or any(ord(c) < 32 for c in eid):
        raise ValueError('invalid event_id')
    if type(body['camera_id']) is not int or not 1 <= body['camera_id'] <= 255:
        raise ValueError('camera_id must be 1..255')
    if not isinstance(body['object'], str) or body['object'] not in LABELS or body['event'] != LABELS[body['object']]:
        raise ValueError('invalid object/event')
    for name, lo, hi in [('confidence', 0, 1), ('pan', 0, 180), ('tilt', 0, 180)]:
        v = body[name]
        if type(v) not in (int, float) or not math.isfinite(v) or not lo <= v <= hi:
            raise ValueError('invalid ' + name)
    stamp = body['timestamp']
    if not isinstance(stamp, str) or len(stamp) > 64:
        raise ValueError('invalid timestamp')
    try:
        t = datetime.fromisoformat(stamp)
        if t.utcoffset() is None:
            raise ValueError()
    except (ValueError, TypeError):
        raise ValueError('timestamp needs ISO8601 with timezone') from None
    size, box = body['frame_size'], body['bbox']
    if not isinstance(size, list) or len(size) != 2 or any(type(v) is not int or not 1 <= v <= 16384 for v in size):
        raise ValueError('invalid frame_size [width,height]')
    if not isinstance(box, list) or len(box) != 4 or any(type(v) is not int for v in box):
        raise ValueError('invalid bbox')
    if not (0 <= box[0] < box[2] <= size[0] and 0 <= box[1] < box[3] <= size[1]):
        raise ValueError('bbox outside frame')
    zone = body['zone_id']
    if zone is not None and (not isinstance(zone, str) or not 1 <= len(zone) <= 80):
        raise ValueError('invalid zone_id')
    return body


class EventStore:
    def __init__(self, path):
        self.path = str(path)
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        with self.connect() as db:
            db.execute('''CREATE TABLE IF NOT EXISTS CctvEvent (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                camera_id INTEGER NOT NULL, event_id TEXT NOT NULL,
                detected_at TEXT NOT NULL, received_at TEXT NOT NULL,
                object_class TEXT NOT NULL, confidence REAL NOT NULL,
                zone_id TEXT, payload TEXT NOT NULL,
                UNIQUE(camera_id, event_id))''')
            db.execute('''CREATE TABLE IF NOT EXISTS CctvSnapshot (
                camera_id INTEGER NOT NULL, event_id TEXT NOT NULL,
                jpeg BLOB NOT NULL, saved_at TEXT NOT NULL,
                PRIMARY KEY(camera_id,event_id),
                FOREIGN KEY(camera_id,event_id) REFERENCES CctvEvent(camera_id,event_id))''')

    @contextmanager
    def connect(self):
        db = sqlite3.connect(self.path, timeout=5)
        try:
            db.execute("PRAGMA foreign_keys=ON")
            with db:
                yield db
        finally:
            db.close()

    def put(self, event):
        payload = json.dumps(event, sort_keys=True, separators=(',', ':'), allow_nan=False)
        with self.connect() as db:
            cur = db.execute('''INSERT INTO CctvEvent
                (camera_id,event_id,detected_at,received_at,object_class,confidence,zone_id,payload)
                VALUES (?,?,?,?,?,?,?,?) ON CONFLICT(camera_id,event_id) DO NOTHING''',
                (event['camera_id'], event['event_id'], event['timestamp'], datetime.now(timezone.utc).isoformat(),
                 event['object'], event['confidence'], event['zone_id'], payload))
            inserted = cur.rowcount == 1
            row = db.execute('SELECT id,payload FROM CctvEvent WHERE camera_id=? AND event_id=?',
                             (event['camera_id'], event['event_id'])).fetchone()
            if row[1] != payload:
                raise ValueError('event_id already exists with different data')
        return row[0], inserted

    def list(self, after=0, limit=100, camera_id=None):
        with self.connect() as db:
            rows = db.execute('''SELECT id,payload,received_at FROM CctvEvent
                WHERE id>? AND (? IS NULL OR camera_id=?) ORDER BY id LIMIT ?''',
                (after, camera_id, camera_id, limit)).fetchall()
        return [dict(json.loads(p), id=i, received_at=t) for i, p, t in rows]


    def put_snapshot(self, camera_id, event_id, jpeg):
        if not 4 <= len(jpeg) <= MAX_SNAPSHOT or not jpeg.startswith(b'\xff\xd8') or not jpeg.endswith(b'\xff\xd9'):
            raise ValueError('JPEG required')
        with self.connect() as db:
            if db.execute('SELECT id FROM CctvEvent WHERE camera_id=? AND event_id=?', (camera_id,event_id)).fetchone() is None:
                raise LookupError('event not stored yet')
            row = db.execute('SELECT jpeg FROM CctvSnapshot WHERE camera_id=? AND event_id=?', (camera_id,event_id)).fetchone()
            if row:
                if row[0] != jpeg:
                    raise ValueError('snapshot already exists with different data')
                return False
            db.execute('INSERT INTO CctvSnapshot VALUES (?,?,?,?)',
                       (camera_id,event_id,jpeg,datetime.now(timezone.utc).isoformat()))
        return True

    def snapshot(self, camera_id, event_id):
        with self.connect() as db:
            return db.execute('''SELECT e.id,s.jpeg FROM CctvSnapshot s JOIN CctvEvent e
                ON e.camera_id=s.camera_id AND e.event_id=s.event_id WHERE s.camera_id=? AND s.event_id=?''',
                (camera_id,event_id)).fetchone()


class Handler(BaseHTTPRequestHandler):
    def __init__(self, *args, store, token, **kwargs):
        self.store, self.token = store, token
        super().__init__(*args, **kwargs)

    def setup(self):
        super().setup()
        self.connection.settimeout(10)

    def log_message(self, fmt, *args):
        # Never log request headers, tokens, bodies or arbitrary client URLs.
        pass

    def reply(self, code, data):
        raw = json.dumps(data, allow_nan=False).encode()
        self.send_response(code)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(raw)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(raw)

    def authorized(self):
        if not hmac.compare_digest(self.headers.get('Authorization', '').encode('utf-8'), ('Bearer ' + self.token).encode('ascii')):
            self.reply(401, {'detail': 'invalid bearer token'})
            return False
        return True

    def do_GET(self):
        parts = urlsplit(self.path)
        if parts.path == '/health':
            try:
                self.store.list(limit=1)
                self.reply(200, {'ok': True, 'service': 'cctv-events'})
            except sqlite3.Error:
                self.reply(503, {'detail': 'database unavailable'})
            return
        if parts.path == '/cctv/snapshot':
            return self.snapshot_get(parts.query)
        if parts.path == '/cctv/evidence':
            return self.evidence_get(parts.query)
        if parts.path != '/cctv/events':
            self.reply(404, {'detail': 'not found'})
            return
        if not self.authorized():
            return
        try:
            q = parse_qs(parts.query)
            after, limit = int(q.get('after', ['0'])[0]), int(q.get('limit', ['100'])[0])
            cid = int(q['camera_id'][0]) if 'camera_id' in q else None
            if after < 0 or not 1 <= limit <= 500 or (cid is not None and not 1 <= cid <= 255):
                raise ValueError()
            events = self.store.list(after, limit, cid)
            self.reply(200, {'events': events, 'next_after': events[-1]['id'] if events else after})
        except ValueError:
            self.reply(400, {'detail': 'invalid query'})
        except sqlite3.Error:
            self.reply(503, {'detail': 'database unavailable'})

    def do_POST(self):
        parts = urlsplit(self.path)
        if parts.path == '/cctv/snapshot':
            return self.snapshot_post(parts.query)
        if parts.path != '/cctv/events':
            self.reply(404, {'detail': 'not found'})
            return
        if not self.authorized():
            return
        try:
            n = int(self.headers.get('Content-Length', '0'))
            if not 0 < n <= MAX_BODY or self.headers.get('Transfer-Encoding'):
                self.reply(413, {'detail': 'invalid body size'})
                return
            if self.headers.get_content_type() != 'application/json':
                self.reply(415, {'detail': 'application/json required'})
                return
            raw = self.rfile.read(n)
            event = validate_event(json.loads(raw))
        except (ValueError, TypeError, RecursionError):
            self.reply(400, {'detail': 'invalid event payload'})
            return
        try:
            row_id, inserted = self.store.put(event)
            self.reply(201 if inserted else 200, {'saved': True, 'duplicate': not inserted,
                'id': row_id, 'event_id': event['event_id'], 'camera_id': event['camera_id']})
        except ValueError as e:
            self.reply(409, {'detail': str(e)})
        except sqlite3.Error:
            self.reply(503, {'detail': 'database unavailable'})


    def snapshot_key(self, query):
        q = parse_qs(query)
        cid = int(q.get('camera_id', ['0'])[0])
        eid = q.get('event_id', [''])[0]
        if not 1 <= cid <= 255 or not 1 <= len(eid) <= 128:
            raise ValueError('invalid snapshot key')
        return cid, eid, q.get('download', ['0'])[0] == '1'

    def snapshot_get(self, query):
        if not self.authorized(): return
        try:
            cid, eid, download = self.snapshot_key(query)
            row = self.store.snapshot(cid,eid)
            if row is None:
                self.reply(404, {'detail':'snapshot not found'}); return
            self.send_response(200)
            self.send_header('Content-Type','image/jpeg')
            self.send_header('Content-Length',str(len(row[1])))
            self.send_header('Cache-Control','no-store')
            self.send_header('X-Content-Type-Options','nosniff')
            if download:
                self.send_header('Content-Disposition',f'attachment; filename="cctv-{cid}-{row[0]}.jpg"')
            self.end_headers()
            self.wfile.write(row[1])
        except ValueError:
            self.reply(400, {'detail':'invalid snapshot key'})
        except sqlite3.Error:
            self.reply(503, {'detail':'database unavailable'})

    def evidence_get(self, query):
        if not self.authorized(): return
        try:
            cid, eid, _ = self.snapshot_key(query)
            with self.store.connect() as db:
                row = db.execute('''SELECT e.id,e.payload,e.received_at,s.jpeg FROM CctvEvent e
                    JOIN CctvSnapshot s ON e.camera_id=s.camera_id AND e.event_id=s.event_id
                    WHERE e.camera_id=? AND e.event_id=?''', (cid,eid)).fetchone()
            if row is None:
                self.reply(404, {'detail':'capture/log bundle not found'}); return
            output = io.BytesIO()
            log = dict(json.loads(row[1]), received_at=row[2], snapshot='capture.jpg')
            with zipfile.ZipFile(output,'w',compression=zipfile.ZIP_DEFLATED) as archive:
                archive.writestr('event.json',json.dumps(log,ensure_ascii=False,indent=2))
                archive.writestr('capture.jpg',row[3])
            raw = output.getvalue()
            self.send_response(200)
            self.send_header('Content-Type','application/zip')
            self.send_header('Content-Length',str(len(raw)))
            self.send_header('Content-Disposition',f'attachment; filename="cctv-{cid}-event-{row[0]}.zip"')
            self.send_header('Cache-Control','no-store')
            self.end_headers()
            self.wfile.write(raw)
        except ValueError:
            self.reply(400,{'detail':'invalid evidence key'})
        except sqlite3.Error:
            self.reply(503,{'detail':'database unavailable'})

    def snapshot_post(self, query):
        if not self.authorized(): return
        try:
            cid, eid, _ = self.snapshot_key(query)
            size = int(self.headers.get('Content-Length','0'))
            if not 4 <= size <= MAX_SNAPSHOT or self.headers.get('Transfer-Encoding'):
                self.reply(413, {'detail':'invalid snapshot size'}); return
            if self.headers.get_content_type() != 'image/jpeg':
                self.reply(415, {'detail':'image/jpeg required'}); return
            jpeg = self.rfile.read(size)
            if len(jpeg) != size:
                raise ValueError('incomplete snapshot')
            added = self.store.put_snapshot(cid,eid,jpeg)
            self.reply(201 if added else 200, {'snapshot_saved':True,'camera_id':cid,'event_id':eid,'duplicate':not added})
        except LookupError:
            self.reply(404, {'detail':'event not stored yet'})
        except ValueError:
            self.reply(409, {'detail':'invalid or conflicting snapshot'})
        except sqlite3.Error:
            self.reply(503, {'detail':'database unavailable'})


def make_server(host, port, db_path, token):
    if not token or len(token) < 24 or not token.isascii():
        raise ValueError('CCTV_INGEST_TOKEN needs at least 24 ASCII characters')
    return ThreadingHTTPServer((host, port), partial(Handler, store=EventStore(db_path), token=token))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--host', default='127.0.0.1')
    p.add_argument('--port', type=int, default=8201)
    p.add_argument('--db', default=os.environ.get('FM_DB') or str(Path(__file__).parent/'run/FM.db'))
    args = p.parse_args()
    try:
        server = make_server(args.host, args.port, args.db, os.environ.get('CCTV_INGEST_TOKEN', ''))
    except ValueError as e:
        p.error(str(e))
    print(f'CCTV event receiver: {args.host}:{server.server_port}; DB={args.db}', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == '__main__':
    main()
