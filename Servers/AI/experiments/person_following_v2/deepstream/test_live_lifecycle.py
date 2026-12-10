"""Actual supervisor and Receiver with fake SDK/camera; no hardware/GPU."""
import asyncio
import json
import os
from pathlib import Path
import socket
import tempfile
import threading
import time
from types import SimpleNamespace
from unittest.mock import patch
import live_supervisor as live
from push import Receiver

async def case(mode):
    with tempfile.TemporaryDirectory() as temp:
        connections=[]; received=[]; invalidated=asyncio.Event()
        async def consume(reader,writer):
            connections.append(time.monotonic())
            r=Receiver('deepstream-live','test-receiver',expected_epoch=1)
            original=r.accept
            def accept(item):
                received.append(time.monotonic());return original(item)
            r.accept=accept
            if mode=='late_disconnect':
                async def disconnect():
                    await asyncio.sleep(.2)
                    writer.close()
                asyncio.create_task(disconnect())
            await r.consume(reader)
            assert r.latest is None
            writer.close();await writer.wait_closed();invalidated.set()
        server=await asyncio.start_server(consume,'127.0.0.1',0)
        class Fake:
            returncode=None
            def __init__(self,argv,**kwargs):
                self.stop=threading.Event()
                self.feed=socket.socket(fileno=os.dup(int(kwargs['env']['PFV2_FRAME_FD'])))
                self.send=socket.socket(fileno=os.dup(int(kwargs['env']['PFV2_PUSH_FD'])))
                Path(argv[2]+'.ready').write_text('ready')
                def work():
                    self.feed.settimeout(.05)
                    start=time.monotonic();sent=False
                    while not self.stop.is_set():
                        try:self.feed.recv(65536)
                        except socket.timeout:pass
                        if mode!='none' and not sent and time.monotonic()-start>.7:
                            self.send.send(json.dumps(dict(source_epoch=1,input_sequence=0,reported_capture_ns=0,width=640,height=480,records=[])).encode());sent=True
                    self.feed.close();self.send.close()
                self.thread=threading.Thread(target=work);self.thread.start()
            def poll(self):return self.returncode
            def terminate(self):self.stop.set();self.returncode=-15
            kill=terminate
            def wait(self,timeout):self.thread.join(timeout);return self.returncode
        class Response:
            def __enter__(self):return self
            def __exit__(self,*args):pass
        class Opener:
            def open(self,*args,**kwargs):return Response()
        def parts(response):
            while True:
                time.sleep(.03)
                yield {},b'\xff\xd8\xff\xd9'
        args=SimpleNamespace(seconds=1.7,camera_url='http://fake/video_feed',camera_origin='fake',output=temp+'/out',target_id=1,track_id=0,lock_generation=1,runner='fake',infer_config='fake',tracker_config='fake',return_host='127.0.0.1',return_port=server.sockets[0].getsockname()[1])
        started=time.monotonic()
        with patch.object(live.subprocess,'Popen',Fake),patch.object(live,'build_opener',return_value=Opener()),patch.object(live,'parts',parts):
            await live.run(args)
        elapsed=time.monotonic()-started
        if mode=='none':assert not connections and elapsed<3
        else:
            assert connections[0]-started>.7 and len(received)==1
            assert invalidated.is_set() and received[0]-connections[0]<.5
        summary=json.loads(Path(temp+'/out/summary.json').read_text())
        assert summary['camera_thread_stopped']
        server.close();await server.wait_closed()
        print(mode,'PASS',summary['counts'],flush=True)

async def main():
    await case('delayed_then_expire')
    await case('none')
    await case('late_disconnect')
asyncio.run(main())
