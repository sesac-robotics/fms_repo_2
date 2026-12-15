"""Exercise normal, dropped packet, and interrupted UDP sessions through the relay."""
import argparse,json,os,signal,socket,sqlite3,subprocess,sys,time,urllib.request,uuid
from pathlib import Path
import cv2
ROOT=Path(__file__).resolve().parents[3];sys.path.insert(0,str(ROOT))
from strawberry_transport.protocol import packetize

def req(port,path,data=None):
    r=urllib.request.Request(f'http://127.0.0.1:{port}'+path,data=None if data is None else json.dumps(data).encode(),headers={'Content-Type':'application/json'})
    with urllib.request.urlopen(r,timeout=5) as response:return json.loads(response.read())

def main(a):
    out=Path(a.output).resolve();out.mkdir(parents=True,exist_ok=False);ai=ROOT/'Servers/AI'
    env={**os.environ,'STRAWBERRY_PYTHON':a.inference_python,'SERVER_PYTHON':sys.executable,'STRAWBERRY_DYNAMIC_SESSIONS':'1','STRAWBERRY_RUNS_DIR':str(out),'AI_PORT':str(a.http_port),'STRAWBERRY_INPUT_TIMEOUT':'2','YOLO_CONFIG_DIR':str(out/'yolo'),'MPLCONFIGDIR':str(out/'mpl')}
    logs=(out/'server.log').open('w');server=subprocess.Popen([str(ai/'start.sh')],cwd=ai,env=env,stdout=logs,stderr=subprocess.STDOUT)
    relaylog=(out/'relay.log').open('w');relay=subprocess.Popen([sys.executable,'-m','strawberry_transport.relay','--bind','127.0.0.1','--port',str(a.relay_port),'--target','127.0.0.1','--target-port',str(a.udp_port)],cwd=ROOT,stdout=relaylog,stderr=subprocess.STDOUT);sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    all_ids=set();results=[]
    try:
        deadline=time.monotonic()+180
        while time.monotonic()<deadline:
            try:
                if req(a.http_port,'/health')['strawberry_ready']:break
            except Exception:pass
            if server.poll() is not None:raise RuntimeError('server exited')
            time.sleep(.2)
        else:raise TimeoutError('startup')
        worker=subprocess.check_output(['pgrep','-P',str(server.pid)],text=True).split();assert len(worker)==1
        for i in range(3):
            sid=req(a.http_port,'/strawberry/session/start',{'robot_id':'mate3','task_id':str(i),'input':f'udp://127.0.0.1:{a.udp_port}'})['session_id'];print('session',i,sid,flush=True);time.sleep(.5)
            cap=cv2.VideoCapture(a.video);cap.set(cv2.CAP_PROP_POS_FRAMES,2700);stream=str(uuid.uuid4());sent=0;missing=0;start=time.monotonic()
            for frame in range(a.frames):
                ok,img=cap.read()
                if not ok:break
                ok,jpeg=cv2.imencode('.jpg',img,[cv2.IMWRITE_JPEG_QUALITY,85]);ts=time.time()
                meta={'robot_id':3,'camera_id':'side','camera_side':'right','stream_id':stream,'frame_id':frame,'capture_timestamp':ts,'pose_timestamp':ts-.1,'pose_valid':True,'coordinate_frame':'map','x':100*i+frame/100,'y':2.,'yaw':.3}
                for j,packet in enumerate(packetize(jpeg.tobytes(),meta)):
                    if i==1 and frame%11==0 and j==0:missing+=1;continue
                    sock.sendto(packet,('127.0.0.1',a.relay_port))
                sent+=1;cap.grab();time.sleep(max(0,start+(frame+1)/15-time.monotonic()))
            cap.release()
            if i!=1:req(a.http_port,'/strawberry/session/stop',{})
            folder=out/('run_'+sid);deadline=time.monotonic()+90
            while time.monotonic()<deadline:
                try:state=json.loads((folder/'session_status.json').read_text())
                except (OSError,ValueError):state={}
                if state.get('status') in ('COMPLETED','FAILED'):break
                time.sleep(.2)
            else:raise TimeoutError('session completion')
            with sqlite3.connect(folder/'durable_spool/spool.sqlite') as db:
                items=[json.loads(r[0]) for r in db.execute('select result from final_results')];jobs=dict(db.execute('select state,count(*) from jobs group by state'))
            api=req(a.http_port,'/strawberry/sessions/run_'+sid+'/results?limit=1000'); assert len(api['results'])==len(items) and {r['object_uuid'] for r in api['results']}=={r['object_uuid'] for r in items}
            objs=[json.loads(x) for x in (folder/'objects.jsonl').read_text().splitlines()];ids={x['object_uuid'] for x in items};assert not ids&all_ids and len(items)==len(objs) and items;all_ids|=ids
            assert not set(jobs)&{'QUEUED','RUNNING','FAILED'} and all(x['session_id']==sid for x in items)
            for obj in objs:
                selected=sorted(obj['selected_observations'],key=lambda x:(x['quality']['score'],x['frame_id']),reverse=True)
                final=next(x for x in items if x['object_uuid']==obj['object_id'])
                if selected: assert selected[0]['frame_metadata']==final['frame_metadata']
                for ob in obj['selected_observations']:
                    m=ob['frame_metadata'];assert m['stream_id']==stream and abs(m['x']-(100*i+m['frame_id']/100))<1e-8
            assert state['status']==('FAILED' if i==1 else 'COMPLETED')
            if i==1:assert state['error']=='stream_disconnected' and missing>0
            assert subprocess.check_output(['pgrep','-P',str(server.pid)],text=True).split()==worker
            results.append({'session_id':sid,'stream_id':stream,'sent_frames':sent,'intentionally_dropped_packets':missing,'state':state,'jobs':jobs,'objects':len(objs),'results':len(items)});print('result',results[-1],flush=True)
            while req(a.http_port,'/health')['strawberry'].get('input')!='idle':time.sleep(.1)
        (out/'verification.json').write_text(json.dumps({'server_pid':server.pid,'worker_pid':worker[0],'sessions':results},indent=2))
    finally:
        sock.close();relay.terminate();relay.wait(timeout=5);relaylog.close()
        if server.poll() is None:server.send_signal(signal.SIGINT)
        try:server.wait(timeout=60)
        except subprocess.TimeoutExpired:server.kill();server.wait()
        logs.close()
    if server.returncode:raise RuntimeError('server shutdown failure')
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--video',required=True);p.add_argument('--output',required=True);p.add_argument('--inference-python',required=True);p.add_argument('--frames',type=int,default=150);p.add_argument('--http-port',type=int,default=19522);p.add_argument('--relay-port',type=int,default=19520);p.add_argument('--udp-port',type=int,default=19521);main(p.parse_args())
