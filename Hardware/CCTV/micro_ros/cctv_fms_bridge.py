"""Nonblocking CCTV video sender and durable detection outbox (no ROS dependency)."""
from __future__ import annotations

from contextlib import contextmanager
import json
import logging
import math
import os
from pathlib import Path
import queue
import socket
import sqlite3
import struct
import threading
import time
from urllib.error import HTTPError
from urllib.parse import urlsplit, urlencode
from urllib.request import Request, build_opener, ProxyHandler, HTTPRedirectHandler

LOG = logging.getLogger('cctv.fms')
HEADER = struct.Struct('!BBIHH')
CHUNK = 1400
MAX_CHUNKS = 400


class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None  # Never forward an authorization token to another address.


class FmsBridge:
    def __init__(self, host, camera_id, event_url, token, outbox, video_port=5000, fps=2, quality=70):
        if not host or type(camera_id) is not int or not 1 <= camera_id <= 255:
            raise ValueError('FMS_HOST and numeric CCTV_CAMERA_ID (1..255) required')
        url = urlsplit(event_url)
        if url.scheme not in ('http', 'https') or not url.hostname or url.username or url.password or url.query or url.fragment:
            raise ValueError('invalid CCTV_INGEST_URL')
        if not token or len(token) < 24 or not token.isascii():
            raise ValueError('CCTV_INGEST_TOKEN needs at least 24 ASCII characters')
        if not 1 <= video_port <= 65535 or not math.isfinite(fps) or not 0 < fps <= 30 or not 1 <= quality <= 95:
            raise ValueError('invalid CCTV video settings')
        self.host, self.camera_id, self.port = host, camera_id, video_port
        self.url, self.token = event_url.rstrip('/') + '/cctv/events', token
        self.path, self.interval, self.quality = str(outbox), 1/fps, quality
        Path(outbox).parent.mkdir(parents=True, exist_ok=True)
        with self.db() as db:
            db.execute('''CREATE TABLE IF NOT EXISTS pending (
                event_id TEXT PRIMARY KEY, payload TEXT NOT NULL, attempts INTEGER NOT NULL DEFAULT 0,
                next_at REAL NOT NULL DEFAULT 0, last_error TEXT)''')
            if 'snapshot' not in {r[1] for r in db.execute('PRAGMA table_info(pending)')}:
                db.execute('ALTER TABLE pending ADD COLUMN snapshot BLOB')
        self.frames = queue.Queue(maxsize=1)
        self.stop = threading.Event()
        self.wake = threading.Event()
        self.last_frame = 0.0
        self.stats = {'video_sent': 0, 'video_errors': 0, 'events_saved': 0, 'event_errors': 0}
        self.threads = [threading.Thread(target=self._events, daemon=True, name='cctv-events'),
                        threading.Thread(target=self._video, daemon=True, name='cctv-video')]
        for thread in self.threads:
            thread.start()

    @classmethod
    def from_env(cls):
        host = os.environ.get('FMS_HOST', '').strip()
        if not host:
            return None  # Existing standalone camera behavior remains the default.
        return cls(host, int(os.environ.get('CCTV_CAMERA_ID', '1')),
                   os.environ.get('CCTV_INGEST_URL', f'http://{host}:8201'),
                   os.environ.get('CCTV_INGEST_TOKEN', ''),
                   os.environ.get('CCTV_OUTBOX', str(Path.home()/'ai_cctv/events/fms_outbox.sqlite3')),
                   int(os.environ.get('FMS_VIDEO_PORT', '5000')),
                   float(os.environ.get('CCTV_VIDEO_FPS', '2')), int(os.environ.get('CCTV_JPEG_QUALITY', '70')))

    @contextmanager
    def db(self):
        db = sqlite3.connect(self.path, timeout=1)
        try:
            with db:
                yield db
        finally:
            db.close()

    def record_detection(self, event, target, frame_size, snapshot_path=None):
        width, height = frame_size
        x1, y1, x2, y2 = target['box']
        box = [max(0, min(width, int(x1))), max(0, min(height, int(y1))),
               max(0, min(width, int(x2))), max(0, min(height, int(y2)))]
        if box[0] >= box[2] or box[1] >= box[3]:
            raise ValueError('empty detection box')
        payload = {k: event[k] for k in ('event_id', 'event', 'object', 'confidence', 'timestamp', 'pan', 'tilt')}
        payload.update(camera_id=self.camera_id, bbox=box, frame_size=[width, height], zone_id=None)
        snapshot = Path(snapshot_path).read_bytes() if snapshot_path is not None else None
        with self.db() as db:
            db.execute('INSERT INTO pending(event_id,payload,snapshot) VALUES (?,?,?)',
                       (payload['event_id'], json.dumps(payload, allow_nan=False), snapshot))
        self.wake.set()
        return payload['event_id']

    def submit_frame(self, frame):
        now = time.monotonic()
        if self.stop.is_set() or now - self.last_frame < self.interval:
            return
        self.last_frame = now
        try:
            self.frames.get_nowait()  # Drop an old unsent frame, keep latency bounded.
        except queue.Empty:
            pass
        self.frames.put_nowait(frame.copy())

    def _video(self):
        import cv2
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.settimeout(0.2)
        fid = int(time.time() * 1000) & 0xffffffff
        last_error = 0.0
        try:
            while not self.stop.is_set():
                try:
                    frame = self.frames.get(timeout=0.2)
                except queue.Empty:
                    continue
                try:
                    ok, jpeg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
                    if not ok:
                        raise ValueError('JPEG encoding failed')
                    data = jpeg.tobytes()
                    n = (len(data) + CHUNK - 1)//CHUNK
                    if not 1 <= n <= MAX_CHUNKS:
                        raise ValueError('JPEG exceeds FM chunk limit')
                    fid = (fid + 1) & 0xffffffff
                    for idx in range(n):
                        sock.sendto(HEADER.pack(1, self.camera_id, fid, idx, n) + data[idx*CHUNK:(idx+1)*CHUNK],
                                    (self.host, self.port))
                    self.stats['video_sent'] += 1
                except (OSError, ValueError, cv2.error) as e:
                    self.stats['video_errors'] += 1
                    if time.monotonic() - last_error > 10:
                        LOG.warning('CCTV video send failed (%s)', type(e).__name__)
                        last_error = time.monotonic()
        finally:
            sock.close()

    def _events(self):
        opener = build_opener(ProxyHandler({}), NoRedirect())
        while not self.stop.is_set():
            self.wake.clear()
            try:
                with self.db() as db:
                    row = db.execute('SELECT event_id,payload,attempts,snapshot FROM pending WHERE next_at<=? ORDER BY rowid LIMIT 1',
                                     (time.time(),)).fetchone()
                if row is None:
                    self.wake.wait(0.25)
                    continue
                eid, payload, attempts, snapshot = row
                try:
                    req = Request(self.url, data=payload.encode(), method='POST', headers={
                        'Content-Type': 'application/json', 'Authorization': 'Bearer '+self.token})
                    with opener.open(req, timeout=2) as response:
                        reply = json.loads(response.read(8192))
                        if response.status not in (200, 201) or reply.get('saved') is not True or reply.get('event_id') != eid or reply.get('camera_id') != self.camera_id:
                            raise ValueError('invalid database acknowledgement')
                    if snapshot is not None:
                        query = urlencode({'camera_id':self.camera_id,'event_id':eid})
                        url = self.url.rsplit('/events',1)[0] + '/snapshot?' + query
                        req = Request(url, data=snapshot, method='POST', headers={
                            'Content-Type':'image/jpeg','Authorization':'Bearer '+self.token})
                        with opener.open(req,timeout=2) as response:
                            saved = json.loads(response.read(8192))
                            if response.status not in (200,201) or saved.get('snapshot_saved') is not True or saved.get('event_id') != eid or saved.get('camera_id') != self.camera_id:
                                raise ValueError('invalid snapshot acknowledgement')
                    with self.db() as db:
                        db.execute('DELETE FROM pending WHERE event_id=?', (eid,))
                    self.stats['events_saved'] += 1
                    LOG.info('CCTV event stored in FM DB: %s', eid)
                except Exception as e:
                    # Keep failed events across restarts. Backoff lets later events proceed.
                    error = f'HTTP {e.code}' if isinstance(e, HTTPError) else type(e).__name__
                    if isinstance(e, HTTPError):
                        e.close()
                    with self.db() as db:
                        db.execute('UPDATE pending SET attempts=attempts+1,next_at=?,last_error=? WHERE event_id=?',
                                   (time.time()+min(30, 0.5 * 2**min(attempts, 6)), error, eid))
                    self.stats['event_errors'] += 1
                    LOG.warning('CCTV event pending retry: %s (%s)', eid, error)
            except sqlite3.Error:
                LOG.error('CCTV outbox unavailable; pending events remain on disk')
                self.stop.wait(1)

    def pending_count(self):
        with self.db() as db:
            return db.execute('SELECT count(*) FROM pending').fetchone()[0]

    def close(self):
        self.stop.set()
        self.wake.set()
        for thread in self.threads:
            thread.join(timeout=3)
