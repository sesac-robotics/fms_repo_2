"""Persistent GPU worker with isolated, independently drained inspection sessions."""
import ctypes
import inspect
import json
import os
import signal
import socketserver
import sys
import textwrap
import threading
import time
import uuid
from collections import Counter
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'app'/'strawberry'))
sys.path.insert(0,str(ROOT.parents[1]))
from Servers.AI.app.archive_manifest import RECEIPT

os.environ['YOLO_AUTOINSTALL']='false'


def main():
    parent=os.getppid()
    libc=ctypes.CDLL(None,use_errno=True)
    if libc.prctl(1,signal.SIGTERM)!=0 or os.getppid()!=parent: raise RuntimeError('parent process unavailable')
    import cv2
    import numpy as np
    import torch
    from ultralytics import YOLO
    from cropai.configuration import load_config
    from cropai.adapters import FruitDetector,Tracker
    import cropai.adapters as adapters
    import cropai.object_pipeline as op
    from cropai.contracts import FramePacket,InspectionRequest
    from cropai.object_models import Job
    from candidate import Gate,GateDetector,ArchivePipeline
    from dispatcher_v2 import Dispatcher
    from motion import MotionTracker
    from quality import capture_edge
    from durable import atomic_write
    from strawberry_transport.inspection_map import InspectionMap
    from types import SimpleNamespace
    runs=Path(os.environ['STRAWBERRY_RUNS_DIR']).resolve();runs.mkdir(parents=True,exist_ok=True)
    status_path=Path(os.environ['STRAWBERRY_STATUS_FILE']);sockpath=runs/'engine.sock'
    assets=Path(os.environ.get('STRAWBERRY_ASSETS_DIR',ROOT/'assets/strawberry')).resolve()
    def status(state,**kw):atomic_write(status_path,json.dumps({'state':state,**kw}).encode())
    status('initializing')
    if not torch.cuda.is_available():raise RuntimeError('CUDA unavailable')
    cfg=load_config(os.environ.get('STRAWBERRY_CONFIG',str(ROOT/'config/strawberry.yaml')));cfg['detector']['weights']=str(assets/'T02.pt');torch.set_num_threads(4)
    source=textwrap.dedent(inspect.getsource(FruitDetector.infer)).replace("head=self.model.model.model[-1] if hasattr(self.model,'model') else None",'head=None');ns={};exec(compile(source,'detector_engine','exec'),adapters.__dict__,ns)
    class Engine(FruitDetector):infer=ns['infer']
    detector=Engine(cfg['detector']);detector.model=YOLO(str(assets/'T02.engine'),task='detect');detector.config={**detector.config,'predict_args':{**detector.config.get('predict_args',{}),'rect':False}}
    weights={'t05':assets/'T05.pt','resnet':assets/'disease_resnet50.pt','t05_engine':assets/'T05.engine','resnet_engine':assets/'resnet50_fp16.engine'}
    gate=Gate()
    def dispatcher(out,models=None):return Dispatcher(out,gate,weights,quota=int(os.getenv('STRAWBERRY_SPOOL_QUOTA','536870912')),min_free=int(os.getenv('STRAWBERRY_MIN_FREE','67108864')),finish_timeout=float(os.getenv('STRAWBERRY_FINISH_TIMEOUT','30')),models=models)
    # Keep the existing recovery location available across upgrades.
    initial=dispatcher(runs/'run_active')
    with gate.lock:
        detector.model.predict(np.zeros((640,640,3),np.uint8),device='cuda',imgsz=640,verbose=False,rect=False)
        initial.t.model.predict(np.zeros((224,224,3),np.uint8),device='cuda',imgsz=224,verbose=False)
        sample=np.zeros((80,80,3),np.uint8);req=InspectionRequest('warmup','warmup','warmup',1,sample,track_id='warmup',kind='disease');initial.d.infer_many([Job(req,SimpleNamespace(image=sample,object_id='warmup'),'warmup',0)]);torch.cuda.synchronize()
    shared=(initial.t,initial.d); recovered=initial.finish()
    if recovered.get('incomplete') or recovered.get('failed') or recovered.get('recovery_problems'):raise RuntimeError('previous queue recovery failed: '+str(recovered))
    for previous in runs.glob('run_*'):
        if previous.name == 'run_active' or not previous.is_dir(): continue
        state_file = previous/'session_status.json'
        try: prior = json.loads(state_file.read_text())
        except (OSError, ValueError): continue
        if prior.get('status') != 'RUNNING' and prior.get('archive_ready', True): continue
        recovery = dispatcher(previous, shared)
        summary = recovery.finish()
        problems = summary.get('recovery_problems', [])
        prior.update(status='FAILED', error='worker_interrupted', completion='partial',
                     archive_ready=not summary.get('worker_alive'), pending=summary.get('pending',0),
                     recovery_pending=summary.get('pending'), recovery_problems=problems,
                     recovery_incomplete=bool(summary.get('incomplete') or summary.get('failed')))
        atomic_write(state_file, json.dumps(prior).encode())
        if prior['recovery_incomplete'] or problems: raise RuntimeError('session recovery failed: '+previous.name)
    lock=threading.Lock();shutdown=threading.Event();active={'thread':None,'stop':None,'session':None};op.capture=capture_edge
    diagnostics_enabled=os.getenv('STRAWBERRY_DIAGNOSTICS')=='1'
    class Track:
        def __init__(self,t):self.t=t
        def reset(self):self.t.reset()
        def update(self,*args):return self.t.update(*args)
    class Detector:
        def __init__(self,d):self.d=d;self.ms=[]
        def infer(self,p):
            t=time.monotonic();result=self.d.infer(p);self.ms.append((time.monotonic()-t)*1000);return result
    class Pipeline(ArchivePipeline):
        def finalize(self,record,reason):
            record.update(robot_id=active['robot_id'],robot_pose=None,coordinate_frame=None,pose_valid=False)
            super().finalize(record,reason)
    def run_session(config,stop):
        sid=config['session_id'];out=runs/('run_'+sid)
        def session_status(state,**kw):atomic_write(out/'session_status.json',json.dumps({'status':state,'session_id':sid,'task_id':config.get('task_id'),'robot_id':config['robot_id'],'location_id':config.get('location_id'),'archive_managed':config.get('archive_managed') is True,**kw}).encode())
        pipeline=disp=cap=receiver=None;error=None;frames=received=0
        received_ids=[];processed_ids=[];arrival_times=[];processing_times=[];metrics={}
        coverage=Counter();previous_location=None
        try:
            layout=InspectionMap(config.get('inspection_map'))
            session_status('RUNNING');disp=dispatcher(out,shared)
            tracker=Track(MotionTracker(Tracker(cfg.get('tracker',{}).get('type','botsort'),cfg.get('tracker',{}).get('config'))))
            pipeline=Pipeline(GateDetector(Detector(detector),gate),tracker,[],{**cfg['object'],'mode':cfg['mode'],'lost_seconds':1.0},
                              out,dispatcher=disp,journals=('objects','observations'))
            path=config['input'];is_file=Path(path).is_file();latest={'frame':None,'id':0,'done':False,'error':None};frame_lock=threading.Lock();read_stop=threading.Event()
            def read():
                nonlocal cap,receiver,received
                try:
                    if path.startswith('udp://'):
                        from urllib.parse import urlparse
                        from strawberry_transport.receiver import Receiver
                        url=urlparse(path);receiver=Receiver(url.hostname or '0.0.0.0',url.port or 5101,robot_id=str(config['robot_id']).removeprefix('mate'),trace_frames=diagnostics_enabled and os.getenv('STRAWBERRY_TRACE_FRAMES')=='1').start();seen=None;stream=None;last=time.monotonic()
                        status('ready',input='running',session_id=sid)
                        while not read_stop.is_set():
                            got=receiver.get()
                            if not got or (got[0]['stream_id'],got[0]['frame_id'])==seen:
                                if time.monotonic()-last>float(os.getenv('STRAWBERRY_INPUT_TIMEOUT','5')):
                                    latest['error']='input_no_frames' if seen is None else 'stream_disconnected';break
                                read_stop.wait(.01);continue
                            meta,jpeg,stamp=got
                            if stream is None:stream=meta['stream_id']
                            if stream!=meta['stream_id']:latest['error']='stream_changed';break
                            image=cv2.imdecode(np.frombuffer(jpeg,dtype=np.uint8),cv2.IMREAD_COLOR)
                            if image is None:continue
                            seen=(stream,meta['frame_id']);last=time.monotonic()
                            with frame_lock:
                                latest.update(frame=(stamp,image,meta),id=meta['frame_id']+1);received+=1
                                if diagnostics_enabled:
                                    received_ids.append(meta['frame_id']);arrival_times.append(stamp)
                    else:
                        cap=cv2.VideoCapture(path)
                        if not cap.isOpened():raise RuntimeError('input_open_failed')
                        status('ready',input='running',session_id=sid)
                        while not read_stop.is_set():
                            ok,image=cap.read();stamp=time.monotonic()
                            if not ok:
                                if not is_file:latest['error']='stream_disconnected'
                                break
                            with frame_lock:
                                latest.update(frame=(stamp,image,{}),id=latest['id']+1);received+=1
                                if diagnostics_enabled:
                                    received_ids.append(latest['id']);arrival_times.append(stamp)
                            if is_file:read_stop.wait(1/float(os.getenv('STRAWBERRY_INPUT_FPS','30')))
                except Exception as exc:latest['error']=repr(exc)
                finally:
                    if receiver:
                        receiver.close();metrics.update(receiver_stats=dict(receiver.assembler.stats),reassembled_frames=receiver.completed_frames)
                    if cap:cap.release()
                    latest['done']=True
            source=threading.Thread(target=read,daemon=True);source.start()
            last=0;period=1/float(os.getenv('STRAWBERRY_PROCESSING_FPS','15'))
            while not stop.is_set() and not shutdown.is_set():
                with frame_lock:frame,fid,done=latest['frame'],latest['id'],latest['done']
                if frame is not None and fid>last:
                    stamp,image,meta=frame;last=fid;gate.next_deadline=time.monotonic()+period
                    if diagnostics_enabled:
                        processed_ids.append(fid-1 if meta else fid);processing_times.append(time.monotonic())
                    result=pipeline.process(FramePacket('camera',sid,fid,stamp,image,robot_id=str(config['robot_id']),metadata=meta),media_timestamp=stamp);frames+=1
                    location=layout.locate(meta)
                    if location:
                        coverage['/'.join(location)]+=1
                    if location != previous_location:
                        print(f'Strawberry session {sid}: frame {fid}, rack face {location}',flush=True)
                        previous_location=location
                    if result:
                        with disp.spool.lock:
                            jobs=dict(disp.spool.db.execute('SELECT state,count(*) FROM jobs GROUP BY state').fetchall())
                            finalized=disp.spool.db.execute('SELECT count(*) FROM final_results').fetchone()[0]
                        row={'session_id':sid,'frame_id':fid,'objects':result['objects'],'previews':{},'jobs':jobs,'finalized_count':finalized,'frame_metadata':meta,'preview_overlay':'boxes'}
                        encoded=json.dumps(row,ensure_ascii=False,default=str).encode()
                        atomic_write(out/'preview.json',encoded)
                        if diagnostics_enabled:
                            with (out/'frames_ai.jsonl').open('ab') as journal:journal.write(encoded+b'\n')
                        view=image.copy()
                        for obj in result['objects']:
                            if obj.get('tracking') != 'active':
                                continue
                            x1,y1,x2,y2=map(int,obj['bbox']);cv2.rectangle(view,(x1,y1),(x2,y2),(0,255,0),1)
                        ok,jpeg=cv2.imencode('.jpg',view)
                        if ok:atomic_write(out/'preview.jpg',jpeg.tobytes())
                    stop.wait(max(0,gate.next_deadline-time.monotonic()))
                elif done:error=latest['error'];break
                else:stop.wait(.01)
                if disp.fatal:raise RuntimeError(disp.fatal)
            read_stop.set();source.join(timeout=3)
            if source.is_alive():raise RuntimeError('input thread did not stop')
        except Exception as exc:error=repr(exc)
        finally:
            problems=[];summary={}
            if pipeline:
                try:pipeline.close()
                except Exception as exc:problems.append('pipeline: '+repr(exc))
            if disp:
                try:
                    summary=disp.finish()
                    if summary.get('incomplete') or summary.get('failed') or summary.get('recovery_problems'):problems.append(str(summary))
                except Exception as exc:
                    problems.append('dispatcher: '+repr(exc))
                    disp.stop=True
            if not frames and not error:error='input_no_frames'
            completion=('timed_out' if summary.get('incomplete') and (summary.get('pending') or summary.get('worker_alive')) else
                        'partial' if problems or (error and frames) else 'failed' if error else 'completed')
            terminal='FAILED' if error or problems else 'COMPLETED'
            pending=summary.get('pending',0)
            diagnostics=dict(error=error,problems=problems,completion=completion,pending=pending,
                             processed_frames=frames,received_frames=received,coverage=dict(coverage),receiver_stats=metrics.get('receiver_stats',{}))
            if diagnostics_enabled:
                atomic_write(out/'transport_metrics.json',json.dumps({'received_frame_ids':received_ids,'processed_frame_ids':processed_ids,'arrival_monotonic':arrival_times,'processing_monotonic':processing_times,**metrics}).encode())
            if disp and disp.thread.is_alive():
                session_status(terminal,archive_ready=False,**diagnostics)
                # Publish the final SQLite snapshot only after its writer has stopped.
                disp.thread.join()
                with disp.spool.lock:
                    diagnostics['pending']=disp.spool.db.execute("SELECT count(*) FROM jobs WHERE state IN ('QUEUED','RUNNING')").fetchone()[0]
            if disp and (summary.get('worker_alive') or pending or not summary):
                disp.spool.close()
            with lock:
                session_status(terminal,archive_ready=True,**diagnostics)
                active.update(thread=None,stop=None,session=None)
                status('ready',input='idle',last_session=sid,last_status=terminal)
    def command(req):
        action=req.get('action')
        with lock:
            if action=='start':
                if active['thread'] is not None:return {'error':'session already active'}
                sid=req.get('session_id') or uuid.uuid4().hex
                if not isinstance(sid,str) or not sid or len(sid)>64 or any(c not in '0123456789abcdefABCDEF-' for c in sid):return {'error':'invalid session_id'}
                if not req.get('input') or not req.get('robot_id'):return {'error':'input and robot_id required'}
                try: (runs/('run_'+sid)).mkdir(exist_ok=False)
                except FileExistsError: return {'error':'session already exists'}
                req['session_id']=sid;st=threading.Event();thread=threading.Thread(target=run_session,args=(req,st),daemon=True);active.update(thread=thread,stop=st,session=sid,robot_id=req['robot_id']);thread.start();return {'session_id':sid,'status':'STARTING'}
            if action=='stop':
                sid=req.get('session_id')
                if sid and sid!=active['session']:
                    if isinstance(sid,str) and len(sid)<=64 and all(c in '0123456789abcdefABCDEF-' for c in sid):
                        run=runs/('run_'+sid)
                        if (run/RECEIPT).is_file():return {'session_id':sid,'status':'COMPLETED'}
                        try: previous=json.loads((run/'session_status.json').read_text())
                        except (OSError,ValueError): previous={}
                        if previous.get('status') in ('COMPLETED','FAILED'):
                            return {'session_id':sid,'status':previous['status']}
                    return {'error':'session is not active'}
                if active['thread'] is None:return {'error':'no active session'}
                active['stop'].set();return {'session_id':active['session'],'status':'STOPPING'}
            if action=='status':return {'session_id':active['session'],'active':active['thread'] is not None}
            return {'error':'invalid action'}
    class Handler(socketserver.StreamRequestHandler):
        def handle(self):
            try:
                line=self.rfile.readline(65537)
                if len(line)>65536:raise ValueError('command too large')
                answer=command(json.loads(line))
            except Exception as exc:answer={'error':str(exc)}
            self.wfile.write(json.dumps(answer).encode()+b'\n')
    class Server(socketserver.ThreadingUnixStreamServer):daemon_threads=True
    sockpath.unlink(missing_ok=True);server=Server(str(sockpath),Handler);os.chmod(sockpath,0o600)
    def terminate(*_):shutdown.set();threading.Thread(target=server.shutdown,daemon=True).start()
    signal.signal(signal.SIGTERM,terminate);signal.signal(signal.SIGINT,terminate)
    status('ready',input='idle');server.serve_forever(poll_interval=.2)
    with lock:thread=active['thread'];st=active['stop']
    if st:st.set()
    if thread:thread.join(timeout=float(os.getenv('STRAWBERRY_SHUTDOWN_TIMEOUT','45')))
    server.server_close();sockpath.unlink(missing_ok=True)
    if thread and thread.is_alive():raise RuntimeError('session shutdown timed out')
if __name__=='__main__':main()
