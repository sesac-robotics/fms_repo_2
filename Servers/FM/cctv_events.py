"""CCTV event ingress. Runs beside FM; writes the CctvEvent table of the FM SQLite DB (FM.sql, 12-18)."""
from __future__ import annotations

import argparse
from contextlib import contextmanager
from datetime import datetime, timezone
from functools import partial
import hmac
import io
import time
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
    """CctvEvent 표 하나 (FM.sql, 12-18). 탐지 1건 = 1줄, 사진은 같은 줄의 image (JPEG)."""
    SCHEMA = Path(__file__).with_name('FM.sql')
    MAX_WIDTH = 960                                     # 사진 가로를 이만큼으로 줄여 저장 (DB 가 무거워지지 않게)

    def __init__(self, path):
        self.path = str(path)
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        with self.connect() as db:                      # 표는 관제 DB 설계(FM.sql) 그대로 — 관제보다 먼저 켜져도 같은 모양
            db.executescript(self.SCHEMA.read_text(encoding='utf-8'))

    @contextmanager
    def connect(self):
        db = sqlite3.connect(self.path, timeout=5)
        try:
            with db:
                yield db
        finally:
            db.close()

    @staticmethod
    def _now():
        t = time.time()
        return time.strftime('%Y-%m-%dT%H:%M:%S', time.gmtime(t + 9 * 3600)) + f'.{int(t * 1000) % 1000:03d}'

    @staticmethod
    def _event(cid, eid, obj, conf, zone, at, detail):
        d = json.loads(detail or '{}')
        return {'event_id': eid, 'camera_id': cid, 'event': d.get('event'), 'object': obj, 'confidence': conf,
                'timestamp': at, 'pan': d.get('pan'), 'tilt': d.get('tilt'), 'bbox': d.get('bbox'),
                'frame_size': d.get('frame_size'), 'zone_id': zone}

    def put(self, event):
        detail = json.dumps({k: event[k] for k in ('event', 'bbox', 'frame_size', 'pan', 'tilt')},
                            sort_keys=True, separators=(',', ':'), allow_nan=False)
        with self.connect() as db:
            cur = db.execute('''INSERT INTO CctvEvent
                (camera_id,event_id,object_class,confidence,zone_id,detected_at,received_at,detail)
                VALUES (?,?,?,?,?,?,?,?) ON CONFLICT(camera_id,event_id) DO NOTHING''',
                (event['camera_id'], event['event_id'], event['object'], event['confidence'], event['zone_id'],
                 event['timestamp'], self._now(), detail))
            inserted = cur.rowcount == 1
            row = db.execute('SELECT event_no,camera_id,event_id,object_class,confidence,zone_id,detected_at,detail '
                             'FROM CctvEvent WHERE camera_id=? AND event_id=?', (event['camera_id'], event['event_id'])).fetchone()
            if self._event(*row[1:]) != event:
                raise ValueError('event_id already exists with different data')
        return row[0], inserted

    def list(self, after=0, limit=100, camera_id=None):
        with self.connect() as db:
            rows = db.execute('''SELECT event_no,camera_id,event_id,object_class,confidence,zone_id,detected_at,detail,received_at
                FROM CctvEvent WHERE event_no>? AND (? IS NULL OR camera_id=?) ORDER BY event_no LIMIT ?''',
                (after, camera_id, camera_id, limit)).fetchall()
        return [dict(self._event(*r[1:8]), id=r[0], received_at=r[8]) for r in rows]

    @classmethod
    def shrink(cls, jpeg):
        """가로 MAX_WIDTH 넘으면 줄임 (PIL 이 없거나 못 읽으면 그대로)"""
        try:
            from PIL import Image
            im = Image.open(io.BytesIO(jpeg))
            if im.width <= cls.MAX_WIDTH:
                return jpeg
            im = im.convert('RGB').resize((cls.MAX_WIDTH, round(im.height * cls.MAX_WIDTH / im.width)))
            out = io.BytesIO(); im.save(out, 'JPEG', quality=85)
            return out.getvalue()
        except Exception:
            return jpeg

    def put_snapshot(self, camera_id, event_id, jpeg):
        """CCTV 가 보낸 사진. 관제가 넣어 둔 영상 장면(fm)이 있으면 바꿈. 이미 CCTV 사진이 있으면 False (다시 보낸 것)"""
        if not 4 <= len(jpeg) <= MAX_SNAPSHOT or not jpeg.startswith(b'\xff\xd8') or not jpeg.endswith(b'\xff\xd9'):
            raise ValueError('JPEG required')
        with self.connect() as db:
            row = db.execute('SELECT image_source FROM CctvEvent WHERE camera_id=? AND event_id=?', (camera_id, event_id)).fetchone()
            if row is None:
                raise LookupError('event not stored yet')
            if row[0] == 'cctv':
                return False
            db.execute("UPDATE CctvEvent SET image=?, image_source='cctv' WHERE camera_id=? AND event_id=?",
                       (sqlite3.Binary(self.shrink(jpeg)), camera_id, event_id))
        return True

    def snapshot(self, camera_id, event_id):
        """(event_no, jpeg) 또는 None"""
        with self.connect() as db:
            row = db.execute('SELECT event_no,image FROM CctvEvent WHERE camera_id=? AND event_id=? AND image IS NOT NULL',
                             (camera_id, event_id)).fetchone()
        return (row[0], bytes(row[1])) if row else None

    def evidence(self, camera_id, event_id):
        """(event_no, 기록 dict, jpeg) 또는 None — 내려받기용"""
        with self.connect() as db:
            row = db.execute('SELECT event_no,camera_id,event_id,object_class,confidence,zone_id,detected_at,detail,received_at,image '
                             'FROM CctvEvent WHERE camera_id=? AND event_id=? AND image IS NOT NULL', (camera_id, event_id)).fetchone()
        if row is None:
            return None
        return row[0], dict(self._event(*row[1:8]), received_at=row[8]), bytes(row[9])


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
            row = self.store.evidence(cid, eid)
            if row is None:
                self.reply(404, {'detail':'capture/log bundle not found'}); return
            output = io.BytesIO()
            log = dict(row[1], snapshot='capture.jpg')
            with zipfile.ZipFile(output,'w',compression=zipfile.ZIP_DEFLATED) as archive:
                archive.writestr('event.json',json.dumps(log,ensure_ascii=False,indent=2))
                archive.writestr('capture.jpg',row[2])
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
