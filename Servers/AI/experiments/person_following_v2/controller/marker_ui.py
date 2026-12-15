"""Frozen memory-only marker UI; durable numeric ACK before HTTP success."""
import json,math,os,threading,time,uuid
from pathlib import Path
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer

HTML='''<!doctype html><meta name="viewport" content="width=device-width"><title>Marker confirmation</title><p>Frozen marker frame. Phase is locked to session. No image is saved.</p><strong id="state">Loading session</strong><p id="clock"></p><canvas id="canvas" style="max-width:100%;touch-action:none;border:1px solid"></canvas><p><button id="save">Confirm and save ROI</button></p><pre id="result"></pre><script>
const canvas=document.getElementById('canvas'),ctx=canvas.getContext('2d'),state=document.getElementById('state'),result=document.getElementById('result');let session,a,b,img=new Image();
function point(e){let r=canvas.getBoundingClientRect();return [(e.clientX-r.left)*canvas.width/r.width,(e.clientY-r.top)*canvas.height/r.height]}
canvas.onpointerdown=e=>{canvas.setPointerCapture(e.pointerId);a=point(e);b=null};canvas.onpointerup=e=>{b=point(e);ctx.drawImage(img,0,0);ctx.strokeStyle='red';ctx.strokeRect(a[0],a[1],b[0]-a[0],b[1]-a[1])};
async function status(){let r=await fetch('/status',{cache:'no-store'}),s=await r.json();document.getElementById('clock').textContent='Remaining '+Math.ceil(s.remaining_s)+' seconds';if(s.ack){result.textContent='SAVED: '+JSON.stringify(s.ack);state.textContent='Saved successfully'}return s}
(async()=>{session=await status();state.textContent='Phase '+session.phase+' / frame '+session.frame_sequence+' / session '+session.session_id;img.onload=()=>{canvas.width=img.width;canvas.height=img.height;ctx.drawImage(img,0,0)};img.src='/frame.jpg?session='+session.session_id;setInterval(()=>status().catch(e=>{result.textContent='Connection ended: '+e}),1000)})().catch(e=>result.textContent='Load failed: '+e);
document.getElementById('save').onclick=async()=>{try{if(!a||!b)throw Error('Drag a marker rectangle first');let roi=[Math.min(a[0],b[0]),Math.min(a[1],b[1]),Math.max(a[0],b[0]),Math.max(a[1],b[1])];let r=await fetch('/confirm',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({session_id:session.session_id,frame_sequence:session.frame_sequence,phase:session.phase,roi})});let s=await r.json();if(!r.ok)throw Error(s.error);result.textContent='SAVED: '+JSON.stringify(s);state.textContent='Saved successfully'}catch(e){result.textContent='NOT SAVED: '+e.message}};
</script>'''

class MarkerUI:
    def __init__(self,port=19653):
        self.lock=threading.RLock();self.jpeg=None;self.confirmation=None;self.session=None;self.events=[]
        owner=self
        class Handler(BaseHTTPRequestHandler):
            def log_message(self,fmt,*args):owner.events.append(dict(time_ns=time.time_ns(),http=fmt%args))
            def reply(self,status,data,kind='application/json'):
                raw=data if isinstance(data,bytes) else json.dumps(data).encode()
                self.send_response(status);self.send_header('Content-Type',kind);self.send_header('Cache-Control','no-store');self.end_headers();self.wfile.write(raw)
            def do_GET(self):
                if self.path=='/status':self.reply(200,owner.status());return
                if self.path.startswith('/frame.jpg'):
                    with owner.lock:
                        if owner.jpeg is None:self.reply(404,dict(error='No frame'));return
                        self.reply(200,owner.jpeg,'image/jpeg');return
                self.reply(200,HTML.encode(),'text/html; charset=utf-8')
            def do_POST(self):
                try:
                    size=int(self.headers.get('Content-Length',0))
                    if self.path!='/confirm' or not 0<size<=4096:raise ValueError('Invalid request')
                    item=json.loads(self.rfile.read(size));ack=owner.save(item);self.reply(200,ack)
                except (ValueError,KeyError,TypeError) as e:self.reply(409,dict(error=str(e)))
        self.server=ThreadingHTTPServer(('127.0.0.1',port),Handler)
        self.thread=threading.Thread(target=self.server.serve_forever,daemon=True);self.thread.start()

    def begin(self,frame,frame_sequence,phase,output,wait_s=180):
        import cv2
        if phase not in ('center','left') or not 0<wait_s<=180:raise ValueError('Explicit phase/bound required')
        ok,buf=cv2.imencode('.jpg',frame)
        if not ok:raise ValueError('Frame encoding failed')
        with self.lock:
            self.jpeg=buf.tobytes();self.confirmation=None
            self.session=dict(session_id=uuid.uuid4().hex,frame_sequence=frame_sequence,phase=phase,image_size=[frame.shape[1],frame.shape[0]],output=str(output),deadline=time.monotonic()+wait_s)

    def status(self):
        with self.lock:
            if self.session is None:return dict(error='No active session',remaining_s=0,ack=None)
            return dict(session_id=self.session['session_id'],frame_sequence=self.session['frame_sequence'],phase=self.session['phase'],image_size=self.session['image_size'],remaining_s=max(0,self.session['deadline']-time.monotonic()),ack=self.confirmation)

    def save(self,item):
        with self.lock:
            s=self.session
            if s is None or any(item.get(k)!=s[k] for k in ('session_id','frame_sequence','phase')):raise ValueError('Stale session/frame/phase; reload current session')
            if time.monotonic()>=s['deadline']:raise ValueError('Session expired; nothing saved')
            roi=item['roi'];w,h=s['image_size']
            if len(roi)!=4 or any(type(x) not in (int,float) or not math.isfinite(x) for x in roi) or not (0<=roi[0]<roi[2]<=w and 0<=roi[1]<roi[3]<=h):raise ValueError('Invalid pixel rectangle')
            if self.confirmation is not None:return self.confirmation
            ack=dict(session_id=s['session_id'],frame_sequence=s['frame_sequence'],phase=s['phase'],roi=roi,image_size=s['image_size'],operator_confirmed_roi=True,saved=True,saved_time_ns=time.time_ns(),coordinate_uncertainty_m=None,physical_calibration_verified=False,marker_is_person_detection=False)
            p=Path(s['output'])
            with p.open('x') as f:json.dump(ack,f,indent=2);f.flush();os.fsync(f.fileno())
            self.confirmation=ack;return ack

    def close(self):
        self.server.shutdown();self.server.server_close();self.thread.join(2);self.jpeg=None
