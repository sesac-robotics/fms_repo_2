"""PNG transport preserves pixels. HTTP worker is loopback-only by default."""
import base64
from dataclasses import asdict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import time
import urllib.request
import cv2
import numpy as np
from .contracts import InspectionRequest, InspectionResult, result_for, json_default

class RemoteInspector:
    def __init__(self, endpoint, timeout=3, codec='.png', jpeg_quality=95):
        self.endpoint,self.timeout,self.codec,self.quality=endpoint,timeout,codec,jpeg_quality
        self.bytes_sent=0;self.bytes_received=0

    def inspect(self, request):
        started=time.perf_counter()
        try:
            ok, image=cv2.imencode(self.codec,request.image,[cv2.IMWRITE_JPEG_QUALITY,self.quality])
            if not ok:raise ValueError('image encoding failed')
            payload={k:v for k,v in request.__dict__.items() if k!='image'}
            payload['image']=base64.b64encode(image).decode()
            data=json.dumps(payload).encode();self.bytes_sent+=len(data)
            req=urllib.request.Request(self.endpoint+'/inspect',data,{'Content-Type':'application/json'})
            with urllib.request.urlopen(req,timeout=self.timeout) as response:
                body=response.read(32*1024*1024);self.bytes_received+=len(body)
            result=InspectionResult(**json.loads(body))
            if result.request_id!=request.request_id or result.frame_key!=request.frame_key or result.track_id!=request.track_id or result.kind!=request.kind:
                raise ValueError('remote response identity mismatch')
            return result
        except Exception as exc:
            return result_for(request,'remote',status='failed',error=str(exc),duration_ms=(time.perf_counter()-started)*1000)

def make_server(inspector, host='127.0.0.1', port=0, delay=0):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*args):pass
        def do_POST(self):
            if self.path!='/inspect':self.send_error(404);return
            try:
                size=int(self.headers.get('Content-Length',0))
                if not 0<size<=32*1024*1024:raise ValueError('invalid payload size')
                data=json.loads(self.rfile.read(size));raw=base64.b64decode(data.pop('image'),validate=True)
                image=cv2.imdecode(np.frombuffer(raw,np.uint8),cv2.IMREAD_COLOR)
                if image is None or image.size>30_000_000:raise ValueError('invalid/oversize image')
                data['transform']=tuple(data.get('transform',(1.,1.,0.,0.)))
                request=InspectionRequest(**data,image=image)
                if delay:time.sleep(delay)
                # Serialize shared model use across HTTP requests.
                with self.server.model_lock:result=inspector.inspect(request)
                body=json.dumps(asdict(result),ensure_ascii=False,default=json_default).encode()
                self.send_response(200);self.send_header('Content-Type','application/json')
                self.send_header('Content-Length',str(len(body)));self.end_headers();self.wfile.write(body)
            except (BrokenPipeError,ConnectionResetError):pass
            except Exception as exc:self.send_error(400,str(exc))
    import threading
    server=ThreadingHTTPServer((host,port),Handler);server.daemon_threads=True;server.model_lock=threading.Lock()
    return server
