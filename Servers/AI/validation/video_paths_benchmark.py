"""Replay one 30 FPS recorded video through TCP and two UDP paths locally."""
import argparse,json,os,signal,socket,sqlite3,subprocess,sys,threading,time,urllib.request,uuid
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from pathlib import Path
import cv2
ROOT=Path(__file__).resolve().parents[3];sys.path.insert(0,str(ROOT))
from strawberry_transport.protocol import packetize

def request(port,path,data=None):
    req=urllib.request.Request(f'http://127.0.0.1:{port}'+path,data=None if data is None else json.dumps(data).encode(),headers={'Content-Type':'application/json'})
    with urllib.request.urlopen(req,timeout=5) as r:return json.loads(r.read())

def main(a):
    out=Path(a.output).resolve();out.mkdir(parents=True,exist_ok=False);ai=ROOT/'Servers/AI';env={**os.environ,'STRAWBERRY_PYTHON':a.inference_python,'SERVER_PYTHON':sys.executable,'STRAWBERRY_DYNAMIC_SESSIONS':'1','STRAWBERRY_RUNS_DIR':str(out),'AI_PORT':str(a.http_port),'STRAWBERRY_INPUT_TIMEOUT':'5','YOLO_CONFIG_DIR':str(out/'yolo'),'MPLCONFIGDIR':str(out/'mpl')};logs=(out/'server.log').open('w');server=subprocess.Popen([str(ai/'start.sh')],cwd=ai,env=env,stdout=logs,stderr=subprocess.STDOUT)
    relaylog=(out/'relay.log').open('w');relay=subprocess.Popen([sys.executable,'-m','strawberry_transport.relay','--bind','127.0.0.1','--port',str(a.relay_port),'--target','127.0.0.1','--target-port',str(a.udp_port)],cwd=ROOT,stdout=relaylog,stderr=subprocess.STDOUT)
    sampling=threading.Event();samples=[]
    def monitor():
        while not sampling.wait(1):
            try:
                line=subprocess.check_output(['nvidia-smi','--query-gpu=utilization.gpu,memory.used','--format=csv,noheader,nounits'],text=True,timeout=2).strip()
                ps=subprocess.check_output(['ps','-C','python','-o','pid=,rss=,pcpu='],text=True);samples.append({'time':time.time(),'gpu':line,'processes':ps})
            except Exception:pass
    threading.Thread(target=monitor,daemon=True).start(); outcomes=[]
    try:
        deadline=time.monotonic()+180
        while time.monotonic()<deadline:
            try:
                if request(a.http_port,'/health')['strawberry_ready']:break
            except Exception:pass
            if server.poll() is not None:raise RuntimeError('server exited')
            time.sleep(.2)
        else:raise TimeoutError('startup')
        for path in ('tcp','udp_direct','udp_relay'):
            sent=[];done=threading.Event();ready=threading.Event();sender_error=[];stream=str(uuid.uuid4())
            def send_frame(send):
                cap=cv2.VideoCapture(a.video);start=time.monotonic();i=0
                try:
                    while True:
                        ok,img=cap.read()
                        if not ok:break
                        ok,jpeg=cv2.imencode('.jpg',img,[cv2.IMWRITE_JPEG_QUALITY,85]);timestamp=time.time()
                        send_started=time.monotonic();send(i,jpeg.tobytes(),timestamp);sent.append({'id':i,'wall':timestamp,'monotonic':send_started,'jpeg_bytes':len(jpeg)});i+=1
                        time.sleep(max(0,start+i/30-time.monotonic()))
                except (BrokenPipeError,ConnectionResetError,OSError) as e:sender_error.append(repr(e))
                finally:cap.release();done.set()
            if path=='tcp':
                class Handler(BaseHTTPRequestHandler):
                    def do_GET(self):
                        self.send_response(200);self.send_header('Content-Type','multipart/x-mixed-replace; boundary=frame');self.end_headers();ready.set()
                        def send(i,jpg,ts):self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '+str(len(jpg)).encode()+b'\r\n\r\n'+jpg+b'\r\n')
                        send_frame(send)
                    def log_message(self,*args):pass
                http=ThreadingHTTPServer(('127.0.0.1',a.tcp_port),Handler);threading.Thread(target=http.serve_forever,daemon=True).start();url=f'http://127.0.0.1:{a.tcp_port}/stream'
            else:url=f'udp://127.0.0.1:{a.udp_port}'
            sid=request(a.http_port,'/strawberry/session/start',{'robot_id':'mate3','task_id':path,'input':url})['session_id'];print(path,'start',sid,flush=True)
            if path!='tcp':
                time.sleep(1);sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);dest=('127.0.0.1',a.udp_port if path=='udp_direct' else a.relay_port)
                def send(i,jpg,ts):
                    meta={'stream_id':stream,'frame_id':i,'robot_id':3,'camera_id':'side','camera_side':'right','capture_timestamp':ts,'pose_timestamp':ts-.1,'pose_valid':True,'coordinate_frame':'map','x':i/100.,'y':2.,'yaw':.3}
                    for packet in packetize(jpg,meta):sock.sendto(packet,dest)
                send_frame(send);sock.close()
            else:
                if not ready.wait(20):raise RuntimeError('tcp connection failed')
                if not done.wait(900):raise TimeoutError('tcp replay')
                http.shutdown();http.server_close()
            if path!='tcp':request(a.http_port,'/strawberry/session/stop',{})
            folder=out/('run_'+sid);deadline=time.monotonic()+90
            while time.monotonic()<deadline:
                try:state=json.loads((folder/'session_status.json').read_text())
                except (OSError,ValueError):state={}
                if state.get('status') in ('COMPLETED','FAILED'):break
                time.sleep(.2)
            else:raise TimeoutError('session drain')
            with sqlite3.connect(folder/'durable_spool/spool.sqlite') as db:finals=db.execute('select count(*) from final_results').fetchone()[0];jobs=dict(db.execute('select state,count(*) from jobs group by state'))
            (out/(path+'_sent.json')).write_text(json.dumps(sent));outcomes.append({'path':path,'session_id':sid,'sent':len(sent),'state':state,'results':finals,'jobs':jobs,'sender_error':sender_error});print(path,'done',outcomes[-1],flush=True)
            while request(a.http_port,'/health')['strawberry'].get('input')!='idle':time.sleep(.1)
        (out/'outcomes.json').write_text(json.dumps(outcomes,indent=2))
    finally:
        sampling.set();(out/'samples.json').write_text(json.dumps(samples));relay.terminate();relay.wait(timeout=5);relaylog.close()
        if server.poll() is None:server.send_signal(signal.SIGINT)
        try:server.wait(timeout=60)
        except subprocess.TimeoutExpired:server.kill();server.wait()
        logs.close()
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--video',required=True);p.add_argument('--output',required=True);p.add_argument('--inference-python',required=True);p.add_argument('--http-port',type=int,default=19602);p.add_argument('--udp-port',type=int,default=19601);p.add_argument('--relay-port',type=int,default=19600);p.add_argument('--tcp-port',type=int,default=19603);main(p.parse_args())
