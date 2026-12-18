"""Loopback-only laptop check: video receiver + event DB + browser view, without ROS."""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
from functools import partial
import hmac
from http.cookies import SimpleCookie
from http.server import ThreadingHTTPServer
import json
from pathlib import Path
import secrets
import socket
import threading
from urllib.parse import urlsplit

from camera import Cameras
from cctv_laptop_events import EventStore, Handler

PAGE = '''<!doctype html><html lang="ko"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>CCTV 노트북 수신 확인</title>
<style>body{font:16px system-ui;background:#f3f5f7;color:#182532;max-width:1040px;margin:32px auto;padding:0 20px}h1{font-size:26px}section{background:white;padding:22px;border-radius:12px;margin:18px 0}img{max-width:100%;max-height:480px;background:#e5e9ed}table{border-collapse:collapse;width:100%}td,th{text-align:left;padding:10px;border-bottom:1px solid #dde3e8}small{color:#516171}#status{font-weight:600}button,input{padding:8px}#error{color:#a32222}#alertBox{position:sticky;top:12px;z-index:2;background:#fff0ee;border:2px solid #bd3226;padding:18px;border-radius:12px;margin:18px 0}#alertBox[hidden]{display:none}#alertTitle{color:#9c241b;font-size:22px}#alertMessage{font-size:19px;font-weight:600}.alertControls{display:flex;align-items:center;gap:12px;flex-wrap:wrap;margin:16px 0}</style>
<h1>CCTV 노트북 수신 확인</h1><small>로컬 시험 · 실제 관제와 분리된 DB · 지도 위치 미설정</small>
<div class="alertControls"><button id="audioToggle" aria-pressed="false">소리 알림 켜기</button><button id="alertTest">경고 멘트 시험</button><small id="audioStatus">화면 알림만 사용 중 · 소리를 사용하려면 버튼을 누르세요</small></div>
<div id="alertBox" role="alert" aria-live="assertive" hidden><strong id="alertTitle"></strong><p id="alertMessage"></p><small id="alertTime"></small> <button id="alertDismiss">알림 닫기</button></div>
<section><button id="stopCctv" disabled>CCTV 끄기</button> <span id="stopStatus" role="status"></span><p><label>CCTV 번호 <input id="cid" type="number" min="1" max="255" value="1" style="width:60px"></label></p>
<p id="status">영상 수신 대기 중</p><img id="video" alt="CCTV 영상 수신 대기" hidden><p id="error"></p></section>
<section><h2>최근 DB 저장 기록</h2><p id="db">확인 중</p><table><thead><tr><th>탐지 시각</th><th>객체</th><th>신뢰도</th><th>PAN / TILT</th><th>탐지 캡처</th></tr></thead><tbody id="rows"></tbody></table><small>3프레임 확인 후 새 추적을 시작할 때 1건 저장합니다. 영상만 보이고 기록이 없으면 새 탐지 대상을 보여주세요.</small></section>
<script>
const $=id=>document.getElementById(id);let busy=false,seq=0;const cursors=new Map();
let stopPending=false;
$('stopCctv').onclick=async()=>{
if(!confirm('CCTV 영상, 탐지, 자동 순찰을 종료할까요?'))return;
stopPending=true;$('stopCctv').disabled=true;
try{const r=await fetch('/preview/stop',{method:'POST',headers:{'X-CCTV-Action':'stop'}});if(!r.ok)throw Error('종료 요청 실패');$('stopStatus').textContent='종료 요청을 보냈습니다';}
catch(e){stopPending=false;$('stopStatus').textContent=e.message;}};
async function tick(){if(busy)return;busy=true;try{
const cid=Number($('cid').value);if(!Number.isInteger(cid)||cid<1||cid>255)return;
const after=cursors.has(cid)?'&after='+cursors.get(cid):'';
const r=await fetch('/preview/state?camera_id='+cid+after,{cache:'no-store'});if(!r.ok)throw Error('수신기 응답 '+r.status);
const d=await r.json();const c=d.camera;
const live=d.can_stop && c && c.age_s<2;
if(stopPending && !live){stopPending=false;$('stopStatus').textContent='영상 수신이 중단됐습니다';}
$('stopCctv').disabled=!live||stopPending;
cursors.set(cid,d.cursor);if(window.cctvAlerts)window.cctvAlerts.accept(d.alert_events);
$('status').textContent=c&&c.age_s<2?'영상 수신 중 · '+c.frames+' 프레임 · '+c.age_s+'초 전':'영상 수신 대기/중단 · CCTV 송신 실행을 확인하세요';
if(c&&c.age_s<2){const v=await fetch('/preview/frame?camera_id='+cid+'&n='+(++seq),{cache:'no-store'});if(v.ok){const blob=await v.blob();const old=$('video').src;$('video').src=URL.createObjectURL(blob);$('video').hidden=false;if(old.startsWith('blob:'))URL.revokeObjectURL(old);}}else{$('video').hidden=true;}
$('db').textContent='CCTV '+cid+' 저장 합계 '+d.total+'건 · 최근 '+d.events.length+'건';$('rows').replaceChildren();
for(const e of d.events){const tr=document.createElement('tr');for(const value of [e.timestamp,e.object==='wild pig'?'멧돼지':'사람',Math.round(e.confidence*100)+'%',e.pan+'° / '+e.tilt+'°']){const td=document.createElement('td');td.textContent=value;tr.appendChild(td);}const cell=document.createElement('td');if(e.snapshot_available){const query=new URLSearchParams({camera_id:e.camera_id,event_id:e.event_id});const open=document.createElement('a');open.href='/cctv/snapshot?'+query;open.target='_blank';open.rel='noopener';open.textContent='캡처 보기';const save=document.createElement('a');save.href='/cctv/evidence?'+query;save.textContent='로그+캡처 저장';cell.append(open,document.createTextNode(' · '),save);}else{cell.textContent='캡처 대기/없음';}tr.appendChild(cell);$('rows').appendChild(tr);} $('error').textContent='';
}catch(e){$('error').textContent='연결 확인 필요: '+e.message;$('video').hidden=true;}finally{busy=false;}}
</script><script src="/preview/alerts.js"></script><script>setInterval(tick,500);tick();</script></html>'''


class PreviewHandler(Handler):
    def __init__(self, *args, cams, session, stop_request=None, **kwargs):
        self.cams, self.session = cams, session
        self.stop_request = stop_request
        super().__init__(*args, **kwargs)

    def local_host(self):
        allowed = {f'127.0.0.1:{self.server.server_port}', f'localhost:{self.server.server_port}'}
        if self.headers.get('Host') not in allowed:
            self.reply(403, {'detail': 'loopback Host required'})
            return False
        return True

    def authorized(self):
        if self.command == 'GET':
            cookie = SimpleCookie()
            try:
                cookie.load(self.headers.get('Cookie', ''))
                value = cookie['preview'].value if 'preview' in cookie else ''
                if hmac.compare_digest(value.encode(), self.session.encode()):
                    return True
            except Exception:
                pass
        return super().authorized()

    def binary(self, status, raw, media):
        self.send_response(status)
        self.send_header('Content-Type', media)
        self.send_header('Content-Length', str(len(raw)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('X-Frame-Options', 'DENY')
        self.end_headers()
        self.wfile.write(raw)

    def do_GET(self):
        if not self.local_host():
            return
        from urllib.parse import parse_qs
        path = urlsplit(self.path)
        if path.path == '/':
            raw = PAGE.encode()
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(raw)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Frame-Options', 'DENY')
            self.send_header('Set-Cookie', f'preview={self.session}; HttpOnly; SameSite=Strict; Path=/')
            self.end_headers()
            self.wfile.write(raw)
            return
        if path.path == '/preview/alerts.js':
            if self.authorized():
                self.binary(200, Path(__file__).with_name('cctv_alerts.js').read_bytes(), 'text/javascript; charset=utf-8')
            return
        if path.path not in ('/preview/state', '/preview/frame'):
            return super().do_GET()
        if not self.authorized():
            return
        try:
            query = parse_qs(path.query)
            cid = int(query.get('camera_id', ['1'])[0])
            after = int(query['after'][0]) if 'after' in query else None
            if after is not None and after < 0:
                raise ValueError()
            if not 1 <= cid <= 255:
                raise ValueError()
        except ValueError:
            self.reply(400, {'detail': 'invalid camera_id'})
            return
        if path.path == '/preview/frame':
            got = self.cams.get('cctv', cid)
            if got is None or got[2] >= 2:
                self.reply(404, {'detail': 'no fresh frame'})
                return
            self.binary(200, got[0], 'image/jpeg')
            return
        with self.store.connect() as db:
            total = db.execute('SELECT count(*) FROM CctvEvent WHERE camera_id=?', (cid,)).fetchone()[0]
            rows = db.execute('''SELECT e.payload,EXISTS(SELECT 1 FROM CctvSnapshot s WHERE s.camera_id=e.camera_id AND s.event_id=e.event_id) FROM CctvEvent e WHERE e.camera_id=? ORDER BY e.id DESC LIMIT 20''', (cid,)).fetchall()
            latest = db.execute('SELECT COALESCE(MAX(id),0) FROM CctvEvent WHERE camera_id=?', (cid,)).fetchone()[0]
            alerts = [] if after is None else db.execute('SELECT id,payload,received_at FROM CctvEvent WHERE camera_id=? AND id>? ORDER BY id LIMIT 100', (cid,after)).fetchall()
        now = datetime.now(timezone.utc)
        alert_events = []
        for eid, payload, received in alerts:
            e = json.loads(payload)
            # Old outbox deliveries are records, not a new live intrusion warning.
            e['alert_age_s'] = max((now-datetime.fromisoformat(received)).total_seconds(),
                                     (now-datetime.fromisoformat(e['timestamp'])).total_seconds(), 0)
            alert_events.append(e)
        cursor = alerts[-1][0] if alerts else max(latest, after or 0)
        cam = next((c for c in self.cams.status() if c['kind']=='cctv' and c['id']==cid), None)
        self.reply(200, {'camera': cam, 'can_stop': self.stop_request is not None and self.stop_request.with_suffix('.ready').is_file() and cid == 1, 'total': total, 'events': [dict(json.loads(r[0]),snapshot_available=bool(r[1])) for r in rows], 'cursor': cursor, 'alert_events': alert_events})

    def do_POST(self):
        if not self.local_host():
            return
        if urlsplit(self.path).path != '/preview/stop':
            return super().do_POST()
        origin = 'http://' + self.headers.get('Host', '')
        cookie = SimpleCookie()
        cookie.load(self.headers.get('Cookie', ''))
        session = cookie['preview'].value if 'preview' in cookie else ''
        if (self.headers.get('Origin') != origin or self.headers.get('X-CCTV-Action') != 'stop'
                or not hmac.compare_digest(session.encode(), self.session.encode())):
            return self.reply(403, {'detail': 'local browser session required'})
        if self.stop_request is None or not self.stop_request.with_suffix('.ready').is_file():
            return self.reply(409, {'detail': 'stop unavailable'})
        try:
            self.stop_request.touch()
        except OSError:
            return self.reply(503, {'detail': 'could not request stop'})
        self.reply(202, {'requested': True})


class LaptopPreview:
    def __init__(self, db, token, http_port=18201, video_port=15000, stop_request=None):
        self.cams = Cameras(video_port)
        self.stop = threading.Event()
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)
        try:
            self.udp.bind(('127.0.0.1', video_port))
            self.udp.settimeout(.2)
            self.cams.port = self.udp.getsockname()[1]
            self.http = ThreadingHTTPServer(('127.0.0.1', http_port), partial(PreviewHandler,
                store=EventStore(db), token=token, cams=self.cams, session=secrets.token_urlsafe(32), stop_request=stop_request))
        except Exception:
            self.udp.close()
            raise
        self.thread = threading.Thread(target=self.receive, daemon=True)

    def receive(self):
        while not self.stop.is_set():
            try:
                packet, _ = self.udp.recvfrom(65535)
                self.cams.feed(packet)
            except socket.timeout:
                continue
            except OSError:
                break

    def close(self):
        self.stop.set()
        self.udp.close()
        if self.thread.is_alive():
            self.thread.join(timeout=1)
        self.http.server_close()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--settings', type=Path, required=True)
    p.add_argument('--db', type=Path, required=True)
    p.add_argument('--port', type=int, default=18201)
    p.add_argument('--video-port', type=int, default=15000)
    args = p.parse_args()
    if args.settings.exists():
        token = json.loads(args.settings.read_text())['CCTV_INGEST_TOKEN']
    else:
        token = secrets.token_urlsafe(32)
    stop_request = args.settings.resolve().with_name('laptop_stop.request')
    server = LaptopPreview(args.db, token, args.port, args.video_port, stop_request)
    try:
        settings = dict(FMS_HOST='127.0.0.1', FMS_VIDEO_PORT=str(server.cams.port), CCTV_CAMERA_ID='1',
                        CCTV_INGEST_URL=f'http://127.0.0.1:{server.http.server_port}', CCTV_INGEST_TOKEN=token,
                        CCTV_OUTBOX=str(args.settings.resolve().parent/'laptop_outbox.sqlite3'))
        args.settings.parent.mkdir(parents=True, exist_ok=True)
        # No token in console, HTML, URL, process arguments or Git.
        import os
        fd = os.open(args.settings, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
        with os.fdopen(fd, 'w') as f:
            json.dump(settings, f)
        args.settings.chmod(0o600)
        server.thread.start()
        print(f'노트북 확인 화면: http://127.0.0.1:{server.http.server_port}', flush=True)
        print(f'시험 DB: {args.db} / 영상 UDP: {server.cams.port}', flush=True)
        server.http.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.close()


if __name__ == '__main__':
    main()
