"""Real loopback HTTP/UDP tests; no camera, model, ROS, motors or live FM DB."""
import importlib.util
import ast
from datetime import datetime
import logging
import uuid
import json
from pathlib import Path
import socket
import struct
import sys
import tempfile
import threading
import time
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

ROOT = Path(__file__).resolve().parents[1]
def load(name, path):
    spec = importlib.util.spec_from_file_location(name, ROOT/path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module

ingress = load('cctv_events', Path('Servers/FM/cctv_laptop_events.py'))
bridge_module = load('cctv_fms_bridge', Path('Hardware/CCTV/micro_ros/cctv_fms_bridge.py'))
camera = load('fm_camera', Path('Servers/FM/camera.py'))
sys.modules['camera'] = camera
sys.modules['cctv_laptop_events'] = ingress
preview_module = load('cctv_preview', Path('Servers/FM/cctv_preview.py'))
TOKEN = 'test-only-token-not-a-real-credential'

def event(eid='event-one'):
    return dict(event_id=eid, camera_id=1, event='PERSON_DETECTED', object='person', confidence=0.85,
                timestamp='2026-12-17T18:00:00+09:00', pan=90, tilt=90,
                bbox=[10,20,100,120], frame_size=[640,480], zone_id=None)

def wait_until(check, timeout=6):
    end = time.monotonic()+timeout
    while time.monotonic() < end:
        if check():
            return
        time.sleep(.03)
    raise AssertionError('condition did not become true')


class IntegrationTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.db = Path(self.tmp.name)/'FM.db'
        self.outbox = Path(self.tmp.name)/'outbox.sqlite3'
        self.servers, self.bridges, self.sockets = [], [], []

    def tearDown(self):
        for b in self.bridges:
            b.close()
        for s in self.servers:
            s.shutdown()
            s.server_close()
        for s in self.sockets:
            s.close()
        self.tmp.cleanup()

    def server(self, port=0):
        s = ingress.make_server('127.0.0.1', port, self.db, TOKEN)
        threading.Thread(target=s.serve_forever, daemon=True).start()
        self.servers.append(s)
        return 'http://127.0.0.1:'+str(s.server_port)

    def request(self, base, payload=None, token=TOKEN, path='/cctv/events'):
        req = Request(base+path, data=json.dumps(payload).encode() if payload is not None else None,
                      headers={'Content-Type':'application/json', 'Authorization':'Bearer '+token})
        try:
            response = urlopen(req, timeout=3)
        except HTTPError as error:
            response = error
        with response:
            return response.code, json.loads(response.read())

    def bridge(self, url, port=5000, token=TOKEN):
        b = bridge_module.FmsBridge('127.0.0.1', 1, url, token, self.outbox, video_port=port)
        self.bridges.append(b)
        return b

    def queue(self, b, eid='event-one'):
        return b.record_detection(event(eid), {'box':(10,20,100,120)}, (640,480))

    def test_api_validation_idempotence_and_db_reopen(self):
        url = self.server()
        self.assertEqual(self.request(url, event(), token='wrong')[0],401)
        for changes in [{'camera_id':True}, {'confidence':float('nan')}, {'object':'unknown'},
                        {'bbox':[0,0,700,500]}, {'timestamp':'2026-12-17'}, {'zone_id':[]}, {'object':[]}]:
            self.assertEqual(self.request(url, dict(event(), **changes))[0],400)
        code, saved = self.request(url, event())
        self.assertEqual(code,201)
        self.assertTrue(saved['saved'])
        code, duplicate = self.request(url, event())
        self.assertEqual(code,200)
        self.assertTrue(duplicate['duplicate'])
        self.assertEqual(saved['id'],duplicate['id'])
        self.assertEqual(self.request(url,dict(event(), confidence=.9))[0],409)
        rows = ingress.EventStore(self.db).list()
        self.assertEqual(len(rows),1)
        self.assertEqual(rows[0]['object'],'person')
        self.assertEqual(self.request(url,path='/cctv/events?camera_id=2')[1]['events'],[])
        self.assertEqual(self.request(url,path='/cctv/events?limit=501')[0],400)

    def test_actual_detection_save_hook_reaches_database(self):
        import cv2
        import numpy as np
        b = self.bridge(self.server())
        # Load only the real save callback: importing the application would open
        # YOLO, a physical camera and motors, which this test intentionally avoids.
        tree = ast.parse((ROOT/'Hardware/CCTV/micro_ros/yoloe26_sector_stable.py').read_text())
        fn = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'save_event')
        namespace = dict(cv2=cv2, datetime=datetime, uuid=uuid, bridge=b, logging=logging,
                         SAVE_DIR=Path(self.tmp.name), json=json)
        exec(compile(ast.Module(body=[fn], type_ignores=[]), '<detection-callback>', 'exec'), namespace)
        frame = np.zeros((480,640,3), dtype=np.uint8)
        namespace['save_event']({'box':(10,20,100,120), 'label':'wild pig', 'conf':.87}, frame, 91, 89)
        wait_until(lambda:b.stats['events_saved']==1)
        rows = ingress.EventStore(self.db).list()
        self.assertEqual(rows[0]['event'], 'WILD_BOAR_DETECTED')
        self.assertEqual(rows[0]['bbox'], [10,20,100,120])
        self.assertEqual(rows[0]['pan'],91)
        self.assertIsNone(rows[0]['zone_id'])
        self.assertTrue((Path(self.tmp.name)/'events.jsonl').exists())
        snapshot = ingress.EventStore(self.db).snapshot(1, rows[0]['event_id'])
        self.assertIsNotNone(snapshot)
        self.assertTrue(snapshot[1].startswith(bytes.fromhex('ffd8')))
        decoded = cv2.imdecode(np.frombuffer(snapshot[1],dtype=np.uint8), cv2.IMREAD_COLOR)
        self.assertEqual(decoded.shape,frame.shape)

    def test_video_matches_existing_fm_receiver(self):
        import numpy as np
        import cv2
        sock = socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        sock.bind(('127.0.0.1',0)); sock.settimeout(3)
        self.sockets.append(sock)
        b = self.bridge(self.server(),sock.getsockname()[1])
        frame = np.random.default_rng(1).integers(0,256,(240,320,3),dtype=np.uint8)
        b.submit_frame(frame)
        packets=[]
        data=sock.recv(65535); packets.append(data)
        count=struct.unpack('!BBIHH',data[:10])[4]
        self.assertGreater(count,1)
        for _ in range(count-1): packets.append(sock.recv(65535))
        cams=camera.Cameras()
        for packet in reversed(packets): cams.feed(packet)
        jpeg, _, _ = cams.get('cctv',1)
        decoded=cv2.imdecode(np.frombuffer(jpeg,dtype=np.uint8),cv2.IMREAD_COLOR)
        self.assertEqual(decoded.shape,frame.shape)
        self.assertTrue(all(len(p)<=1410 for p in packets))

    def test_offline_restart_retry_and_ack_duplicate(self):
        probe=socket.socket(); probe.bind(('127.0.0.1',0)); port=probe.getsockname()[1]; probe.close()
        url='http://127.0.0.1:'+str(port)
        b=self.bridge(url)
        self.queue(b)
        wait_until(lambda:b.stats['event_errors']>0)
        self.assertEqual(b.pending_count(),1)
        b.close()
        self.server(port)
        resumed=self.bridge(url)
        wait_until(lambda:resumed.pending_count()==0)
        self.assertEqual(len(ingress.EventStore(self.db).list()),1)
        # Same event after a lost acknowledgement: server must return saved/duplicate,
        # allowing the sender to clear its outbox without an extra database record.
        self.queue(resumed)
        wait_until(lambda:resumed.stats['events_saved']==2)
        self.assertEqual(resumed.pending_count(),0)
        self.assertEqual(len(ingress.EventStore(self.db).list()),1)

    def test_laptop_preview_video_event_db_and_browser_session(self):
        import http.cookiejar
        import numpy as np
        from urllib.request import build_opener, HTTPCookieProcessor
        preview = preview_module.LaptopPreview(self.db, TOKEN, http_port=0, video_port=0)
        self.addCleanup(preview.close)
        preview.thread.start()
        threading.Thread(target=preview.http.serve_forever, daemon=True).start()
        self.servers.append(preview.http)
        base = 'http://127.0.0.1:'+str(preview.http.server_port)
        browser = build_opener(HTTPCookieProcessor(http.cookiejar.CookieJar()))
        with browser.open(base) as response:
            page = response.read().decode()
            self.assertIn('CCTV 노트북 수신 확인', page)
            self.assertNotIn(TOKEN, page)
        self.assertEqual(self.request(base, token='wrong', path='/preview/state')[0], 401)
        b = self.bridge(base, preview.cams.port)
        self.queue(b)
        b.submit_frame(np.zeros((240,320,3),dtype=np.uint8))
        wait_until(lambda:preview.cams.get('cctv',1) is not None and b.stats['events_saved']==1)
        with browser.open(base+'/preview/state') as response:
            state = json.load(response)
        self.assertEqual(state['total'],1)
        self.assertEqual(state['events'][0]['event_id'],'event-one')
        self.assertGreater(state['camera']['frames'],0)
        self.assertEqual(state['alert_events'], [])  # Baseline does not replay old records.
        cursor = state['cursor']
        fresh = dict(event('fresh-alert'),timestamp=datetime.now().astimezone().isoformat())
        self.assertEqual(self.request(base,fresh)[0],201)
        with browser.open(base+'/preview/state?after='+str(cursor)) as response:
            alerts = json.load(response)
        self.assertEqual([a['event_id'] for a in alerts['alert_events']],['fresh-alert'])
        self.assertLess(alerts['alert_events'][0]['alert_age_s'],15)
        with browser.open(base+'/preview/state?after='+str(alerts['cursor'])) as response:
            self.assertEqual(json.load(response)['alert_events'],[])
        with browser.open(base+'/preview/alerts.js') as response:
            self.assertIn('멧돼지가 감지되었습니다',response.read().decode())
        with browser.open(base+'/preview/frame') as response:
            self.assertEqual(response.headers['Content-Type'],'image/jpeg')
            self.assertTrue(response.read().startswith(bytes.fromhex('ffd8')))
        request = Request(base+'/preview/state', headers={'Host':'untrusted.example'})
        with self.assertRaises(HTTPError) as error:
            browser.open(request)
        self.assertEqual(error.exception.code,403)
        error.exception.close()

    def test_snapshot_retry_keeps_outbox_and_does_not_duplicate_log(self):
        import cv2
        import numpy as np
        from unittest.mock import patch
        url = self.server()
        b = self.bridge(url)
        image = Path(self.tmp.name)/'capture.jpg'
        cv2.imwrite(str(image),np.zeros((480,640,3),dtype=np.uint8))
        with patch.object(ingress.Handler,'snapshot_post',lambda self,query:self.reply(503,{'detail':'test unavailable'})):
            b.record_detection(event(), {'box':(10,20,100,120)}, (640,480),snapshot_path=image)
            wait_until(lambda:b.stats['event_errors']>0)
            self.assertEqual(b.pending_count(),1)
            self.assertEqual(len(ingress.EventStore(self.db).list()),1)
            self.assertIsNone(ingress.EventStore(self.db).snapshot(1,'event-one'))
        wait_until(lambda:b.pending_count()==0)
        self.assertEqual(len(ingress.EventStore(self.db).list()),1)
        with urlopen(Request(url+'/cctv/snapshot?camera_id=1&event_id=event-one&download=1',
                headers={'Authorization':'Bearer '+TOKEN})) as response:
            self.assertEqual(response.read(),image.read_bytes())
            self.assertIn('attachment;',response.headers['Content-Disposition'])
        import io,zipfile
        with urlopen(Request(url+'/cctv/evidence?camera_id=1&event_id=event-one',
                headers={'Authorization':'Bearer '+TOKEN})) as response:
            self.assertEqual(response.headers['Content-Type'],'application/zip')
            with zipfile.ZipFile(io.BytesIO(response.read())) as archive:
                self.assertEqual(archive.read('capture.jpg'),image.read_bytes())
                self.assertEqual(json.loads(archive.read('event.json'))['event_id'],'event-one')
        # A duplicate snapshot must return success without replacing data.

        req=Request(url+'/cctv/snapshot?camera_id=1&event_id=event-one',data=image.read_bytes(),
                    headers={'Authorization':'Bearer '+TOKEN,'Content-Type':'image/jpeg'})
        with urlopen(req) as response:self.assertEqual(response.code,200)

    def test_auth_failure_keeps_event_on_disk(self):
        b=self.bridge(self.server(),token='wrong-but-at-least-24-characters')
        self.queue(b)
        wait_until(lambda:b.stats['event_errors']>0)
        self.assertEqual(b.pending_count(),1)
        self.assertEqual(ingress.EventStore(self.db).list(),[])


if __name__ == '__main__':
    unittest.main()
