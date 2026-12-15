"""Separate video candidate, no vehicle or FMS connection."""
import sys,time,json,uuid,threading,inspect,textwrap,sqlite3,shutil,os,resource,signal,subprocess
from pathlib import Path
import yaml,cv2,torch,numpy as np
from dataclasses import asdict
ROOT=Path.cwd();sys.path.insert(0,str(ROOT/'pipelines/current'))
from cropai.configuration import load_config
from cropai.adapters import FruitDetector,Tracker
import cropai.adapters as am
import cropai.object_pipeline as op
from cropai.contracts import FramePacket
from candidate import Gate,GateDetector,ArchivePipeline
from dispatcher_v2 import Dispatcher
from motion import MotionTracker
from quality import capture_edge
from durable import atomic_write,ATOMIC_TIMINGS
selected_png_ms=[]
_original_imwrite=cv2.imwrite
def timed_imwrite(path,*args,**kwargs):
 t=time.monotonic();result=_original_imwrite(path,*args,**kwargs)
 if "/selected/" in str(path):selected_png_ms.append((time.monotonic()-t)*1000)
 return result
cv2.imwrite=timed_imwrite
from ultralytics import YOLO
class Track:
 def __init__(self,t):self.t=t
 def reset(self):self.t.reset()
 def update(self,*a):return self.t.update(*a)
class Detector:
 def __init__(self,d):self.d=d;self.ms=[];self.last=[]
 def infer(self,p):
  t=time.monotonic();v=self.d.infer(p);self.ms.append((time.monotonic()-t)*1000);self.last=[{k:x for k,x in asdict(q).items() if k!="mask"} for q in v];return v
source=textwrap.dedent(inspect.getsource(FruitDetector.infer)).replace("head=self.model.model.model[-1] if hasattr(self.model,'model') else None","head=None")
ns={};exec(compile(source,'detector_engine','exec'),am.__dict__,ns)
class Engine(FruitDetector):infer=ns['infer']
class Source:
 def __init__(self,path,fps):
  self.path=path;self.fps=fps;self.lock=threading.Lock();self.latest=None;self.done=False;self.read=0;self.error=None;self.closed_by_user=False;self.stop_requested=False;self.decode_ms=[];self.times=[];self.record_error=None;self.thread=threading.Thread(target=self.run,daemon=True);self.thread.start()
 def run(self):
  os.environ['no_proxy']='*';os.environ['NO_PROXY']='*'
  for k in ('http_proxy','HTTP_PROXY','https_proxy','HTTPS_PROXY'):os.environ.pop(k,None)
  cap=cv2.VideoCapture(self.path);writer=None; started=time.monotonic(); log=(out/'input_frames.jsonl').open('w')
  if not cap.isOpened():self.error='input_open_failed';self.done=True;log.close();return
  while True:
   begin=time.monotonic();ok,im=cap.read();received=time.monotonic();wall=time.time()
   if not ok:self.error='stream_disconnected';break
   if int(config.get('camera_rotation',0))==180:im=cv2.rotate(im,cv2.ROTATE_180)
   self.decode_ms.append((received-begin)*1000);self.times.append(received);fid=self.read+1
   if config.get('record_video'):
    if shutil.disk_usage(out).free<int(config.get('record_min_free_bytes',536870912)):self.record_error='record_low_disk';self.error=self.record_error;break
    if writer is None:writer=cv2.VideoWriter(str(out/'received_raw.mp4'),cv2.VideoWriter_fourcc(*'mp4v'),self.fps,(im.shape[1],im.shape[0]));self.record_error=None if writer.isOpened() else 'video_writer_failed'
    if self.record_error:self.error=self.record_error;break
    writer.write(im)
   log.write(json.dumps({'frame_id':fid,'received_monotonic':received,'received_unix':wall,'source_capture_timestamp':None,'width':im.shape[1],'height':im.shape[0]})+'\n')
   with self.lock:self.latest=(fid,received,im);self.read=fid
   if self.stop_requested or (float(os.getenv('FARMMATE_DURATION',config.get('live_duration_seconds',20)))>0 and received-started>=float(os.getenv('FARMMATE_DURATION',config.get('live_duration_seconds',20)))):self.closed_by_user=True;break
  if writer:writer.release()
  log.flush();log.close();cap.release();self.done=True
 def get(self):
  with self.lock:return self.latest
class P(ArchivePipeline):
 def finalize(self,record,reason):
  # Bind pose to the selected frame before the object journal is flushed.
  m=sorted(self.pool.for_object(record['object_id']),key=lambda x:(x.quality['score'],x.frame_id),reverse=True);pose=config.get('mock_pose');key=str(m[0].frame_id) if m else None;record.update(robot_id=config['robot_id'],robot_pose=pose.get(key) if pose and key else None,coordinate_frame='mock_map' if pose and key in pose else None,pose_valid=bool(pose and key in pose))
  super(ArchivePipeline,self).finalize(record,reason);self.dispatcher.submit(self.recent_final[-1])
if len(sys.argv)!=2:raise SystemExit('usage: run_video.py CONFIG.yaml')
config=yaml.safe_load(Path(sys.argv[1]).read_text());out=ROOT/config['output']/('run_'+str(time.time_ns()));out.mkdir(parents=True,exist_ok=False);atomic_write(out/'session_status.json',json.dumps({'status':'RUNNING','pid':__import__('os').getpid(),'started_at':time.time()}).encode());cfg=load_config(str(ROOT/config['base_config']));torch.set_num_threads(4);det=Engine(cfg['detector']);det.model=YOLO(str(ROOT/config['t02_engine']),task='detect');det.config={**det.config,'predict_args':{**det.config.get('predict_args',{}),'rect':False}};gate=Gate();worker=Dispatcher(out,gate,{'t05':ROOT/'results/T05_integrated_20261212/model/weights/best.pt','resnet':ROOT/'models/disease_resnet50.pt'},quota=int(config.get('spool_quota_bytes',512*1024*1024)),min_free=int(config.get('min_free_bytes',64*1024*1024)),finish_timeout=float(config.get('finish_timeout_seconds',30)));tracker=Track(MotionTracker(Tracker(cfg.get('tracker',{}).get('type','botsort'),cfg.get('tracker',{}).get('config'))));op.capture=capture_edge;policy={**cfg['object'],'mode':cfg['mode'],'lost_seconds':1.};det_adapter=Detector(det);pipeline=P(GateDetector(det_adapter,gate),tracker,[],policy,out,dispatcher=worker);src=Source(str(config['input']),float(config['input_fps']));sid=uuid.uuid4().hex;last=0;processed=0;start=time.monotonic();slot=1/float(config['processing_fps'])
def stop_signal(signum,frame):src.stop_requested=True
signal.signal(signal.SIGINT,stop_signal)
signal.signal(signal.SIGTERM,stop_signal)
monitor=None
if config.get('visualize'):
 monitor=subprocess.Popen(['/home/jang/.pyenv/versions/pyenv_opencv/bin/python',str(ROOT/'releases/farmmate_camera_trial_20261214/monitor.py'),str(out)])
loop_error=None
try:
 while not src.done or (src.get() and src.get()[0]>last):
  if (out/'stop_requested').exists():src.stop_requested=True
  x=src.get()
  if x is None or x[0]<=last:time.sleep(.002);continue
  fid,stamp,im=x;last=fid;gate.next_deadline=time.monotonic()+slot;result=pipeline.process(FramePacket('mate1_camera',sid,fid,stamp,im,robot_id=config['robot_id']),media_timestamp=stamp);processed+=1;
  if result:
   for ob in result['objects']:
    candidates=pipeline.pool.for_object(ob['object_id'])
    if candidates:worker.request_preview(ob['object_id'],max(candidates,key=lambda x:x.quality['score']))
   with worker.preview_lock:previews=dict(worker.preview_results)
   result['live_preview']=previews
   with worker.spool.lock:
    result['jobs_state']=dict(worker.spool.db.execute("select state,count(*) from jobs group by state").fetchall());result['finalized_count']=worker.spool.db.execute('select count(*) from final_results').fetchone()[0]
   result['process_maxrss_kib']=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss;result['gpu_lock_wait_last_ms']=worker.timing.get('gpu_lock_wait_ms',[None])[-1];result['spool_bytes']=sum(q.stat().st_size for q in (out/'durable_spool/items').glob('*') if q.is_file());result['detections']=det_adapter.last;result['pose_valid']=False;result['received_monotonic']=stamp;result['gmc_warp']=tracker.t.last_warp.tolist() if tracker.t.last_warp is not None else None;result['gmc_bad_count']=tracker.t.bad
   with (out/'frames_ai.jsonl').open('a') as f:f.write(json.dumps(result,ensure_ascii=False,default=str)+'\n')
   if config.get('visualize'):
    view=im.copy();h,w=view.shape[:2];canvas=np.zeros((max(h,420),w+450,3),np.uint8);canvas[:h,:w]=view
    for ob in result['objects']:
     a,b,c,d=map(int,ob['bbox']);cv2.rectangle(canvas,(a,b),(c,d),(0,255,0),1);tr=next((z for z in result['tracks'] if z['track_id']==ob['track_id']),{});det=next((z for z in result['detections'] if z['detection_id']==tr.get('detection_id')),{});label=str(ob['track_id'])+' '+ob['object_id'][:6]+' %.2f'%det.get('confidence',0);label_y=max(23,b);(tw,th),_=cv2.getTextSize(label,cv2.FONT_HERSHEY_SIMPLEX,.55,2);cv2.rectangle(canvas,(a,max(0,label_y-th-7)),(min(w-1,a+tw+8),min(h-1,label_y+5)),(0,0,0),-1);cv2.putText(canvas,label,(a+3,label_y),cv2.FONT_HERSHEY_SIMPLEX,.55,(255,255,255),2,cv2.LINE_AA)
     pv=previews.get(ob['object_id']);rip='pending';dis='pending'
     if pv and 'error' in pv:rip=dis='error'
     elif pv:
      ra=pv['ripeness'];da=pv['disease'];rip='unknown' if ra.get('uncertain') else str(ra.get('ripeness',{}).get('label','unknown'));dc=da.get('class_name','');dis='unknown' if da.get('uncertain') else {'정상':'normal','잿빛곰팡이병':'gray_mold','흰가루병':'powdery'}.get(dc,'unknown')
     attr='R:'+rip+' D:'+dis; y=min(h-8,max(48,b+42));(tw,th),_=cv2.getTextSize(attr,cv2.FONT_HERSHEY_SIMPLEX,.52,2);cv2.rectangle(canvas,(a,max(0,y-th-7)),(min(w-1,a+tw+8),min(h-1,y+5)),(0,0,0),-1);cv2.putText(canvas,attr,(a+3,y),cv2.FONT_HERSHEY_SIMPLEX,.52,(0,255,255),2,cv2.LINE_AA)
    with worker.spool.lock:
     states=worker.spool.db.execute("select state,count(*) from jobs group by state").fetchall();finals=worker.spool.db.execute("select result from final_results order by finalized desc limit 5").fetchall()
    lines=['LIVE PREVIEW - NOT FINAL','Input %.1f FPS | AI %.1f FPS'%((src.read/max(.001,time.monotonic()-start)),processed/max(.001,time.monotonic()-start)), 'GMC bad: '+str(tracker.t.bad), 'Jobs: '+str(dict(states)), 'Final results:']
    for row in finals:
     q=json.loads(row[0]);lines.append(q['object_uuid'][:8]+' '+str({k:v.get('state') for k,v in q['attributes'].items()}))
    for i,line in enumerate(lines):cv2.putText(canvas,line[:52],(w+8,26+i*29),cv2.FONT_HERSHEY_SIMPLEX,.52,(255,255,255),2,cv2.LINE_AA)
    ok,data=cv2.imencode('.jpg',canvas)
    if ok:
     tmp=out/'monitor.tmp';tmp.write_bytes(data.tobytes());os.replace(tmp,out/'monitor.jpg')
  time.sleep(max(0,gate.next_deadline-time.monotonic()))
except Exception as e:
 loop_error=repr(e)
finally:
 if monitor:
  (out/'monitor_stop').touch()
  try:monitor.wait(timeout=2)
  except subprocess.TimeoutExpired:monitor.terminate()
 interrupted=loop_error is not None or sys.exc_info()[0] is not None;problems=[loop_error] if loop_error else [];summary={'jobs':0,'failed':0,'pending':-1,'incomplete':True,'recovery_problems':[]}
 try:pipeline.close()
 except BaseException as e:problems.append('pipeline.close: '+repr(e))
 worker.done=True
 try:summary=worker.finish()
 except BaseException as e:problems.append('worker.finish: '+repr(e))
 src.thread.join(timeout=1)
 if src.thread.is_alive():problems.append('input thread still alive')
 if config.get('mock_receiver') and not summary.get('worker_alive'):
  try:
   receiver=out/'mock_receiver';receiver.mkdir();db=sqlite3.connect(out/'durable_spool/spool.sqlite');db.execute('create table if not exists outbox (object_uuid text primary key, payload text not null, state text not null, error text)');records=[json.loads(x[0]) for x in db.execute('select result from final_results')]
   for r in records:db.execute('insert or ignore into outbox(object_uuid,payload,state) values(?,?,?)',(r['object_uuid'],json.dumps(r,ensure_ascii=False),'PENDING'))
   db.commit()
   try:
    if config.get('mock_send_failure'):raise ConnectionError('injected mock receiver failure')
    (receiver/'results.json').write_text(json.dumps(records,ensure_ascii=False,indent=2))
    for r in records:
     if r.get('observation_id'):
      file=out/'selected'/r['object_uuid']/(r['observation_id']+'.png')
      if not file.is_file():raise FileNotFoundError(file)
      shutil.copy2(file,receiver/(r['object_uuid']+'.png'))
    db.execute("update outbox set state='DELIVERED',error=null where state='PENDING'")
   except Exception as exc:db.execute("update outbox set error=? where state='PENDING'",(repr(exc),))
   db.commit();db.close()
  except Exception as exc:problems.append('outbox: '+repr(exc))
 try:
  db=sqlite3.connect('file:'+str((out/'durable_spool/spool.sqlite').resolve())+'?mode=ro',uri=True);final_count=db.execute('select count(*) from final_results').fetchone()[0];db.close()
 except Exception as exc:final_count=-1;problems.append('final count: '+repr(exc))
 object_count=sum(1 for _ in (out/'objects.jsonl').open()) if (out/'objects.jsonl').exists() else 0
 ok=not interrupted and not getattr(src,'error',None) and processed>0 and not summary.get('failed') and not summary.get('incomplete',True) and not summary.get('pending',0) and not summary.get('recovery_problems') and not problems and final_count==object_count
 status='COMPLETED' if ok else ('FAILED' if summary.get('fatal') or getattr(src,'error',None) else 'INCOMPLETE')
 details={'status':status,'session_id':sid,'finished_at':time.time(),'interrupted':interrupted,'input_error':getattr(src,'error',None),'problems':problems,'inspection_failed':summary.get('failed'),'pending':summary.get('pending'),'worker_alive':summary.get('worker_alive'),'fatal':summary.get('fatal'),'overload':summary.get('overload',[]),'object_count':object_count,'final_count':final_count}
 try:
  atomic_write(out/'session_status.json',json.dumps(details,ensure_ascii=False,indent=2).encode())
  atomic_write(out/'run_summary.json',json.dumps({'read_frames':src.read,'processed_frames':processed,'duration_s':time.monotonic()-start,'jobs':summary.get('jobs'),'state':details,'source_receive_fps':(len(src.times)-1)/(src.times[-1]-src.times[0]) if len(src.times)>1 else None,'source_decode_wait_ms_mean':sum(src.decode_ms)/len(src.decode_ms) if src.decode_ms else None,'capture_timestamp_available':False,'received_to_end_fps':processed/max(0.001,time.monotonic()-start)},ensure_ascii=False,indent=2).encode())
  atomic_write(out/'timings.json',json.dumps({'dispatcher':summary.get('timings',{}),'spool':summary.get('cleanup_timings',{}),'atomic':ATOMIC_TIMINGS,'selected_png_ms':selected_png_ms},ensure_ascii=False).encode())
 except Exception as exc:print('session status write failed:',repr(exc),file=sys.stderr)
 print('output:',out,'status:',status,'frames:',processed,'jobs:',summary.get('jobs'))

if status != 'COMPLETED':raise SystemExit(1)
