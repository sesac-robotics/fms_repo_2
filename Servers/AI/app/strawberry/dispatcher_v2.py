"""Experimental attribute-specific persistent worker; not the baseline dispatcher."""
import time,threading,json,os,cv2,torch,traceback,queue
from pathlib import Path
from types import SimpleNamespace
from ultralytics import YOLO
from cropai.object_models import CropClassifier,Job
from cropai.contracts import InspectionRequest
from backend_adapter import TrtDisease
from durable import Spool
class Dispatcher:
 def __init__(self,out,gate,weights,quota=512*1024*1024,min_free=64*1024*1024,finish_timeout=30,models=None):
  self.finish_timeout=finish_timeout;self.fatal=None;self.overload=[];self.timing={};self.preview_queue=queue.Queue(maxsize=8);self.preview_results={};self.preview_seen=set();self.preview_lock=threading.Lock()
  self.out=Path(out);self.gate=gate;self.done=False;self.stop=False;self.peak_queue=0;self.queue_full_events=0;self.errors=[];self.spool=Spool(self.out/'durable_spool',quota=quota,min_free=min_free);self.limit=self.spool.quota;self.spooled_bytes=0
  if models is None:
   self.t=CropClassifier(dict(weights=str(weights['t05']),model_id='T05_v1',kind='ripeness',device='cuda',imgsz=224,min_confidence=.6));self.t.model=YOLO(str(weights['t05_engine']),task='classify');self.d=TrtDisease(dict(resnet=str(weights['resnet']),model_id='disease_whole_fruit',kind='disease',device='cuda',min_confidence=.6,engine=str(weights['resnet_engine'])))
  else:self.t,self.d=models
  self.recovery_errors=[]
  previous=self.out/'objects.jsonl'
  if previous.exists():
   for line in previous.read_text().splitlines():
    try:self.submit(json.loads(line))
    except Exception as exc:self.recovery_errors.append(repr(exc))
  # Recover a selected PNG written just before an interrupted objects.jsonl append.
  seen=set()
  if previous.exists():
   for line in previous.read_text().splitlines():
    try:seen.add(json.loads(line)['object_id'])
    except Exception:pass
  observations=self.out/'observations.jsonl'
  if observations.exists():
   pending={}
   for line in observations.read_text().splitlines():
    try:
     o=json.loads(line); uid=o['object_id'];path=self.out/'selected'/uid/(o['observation_id']+'.png')
     if uid not in seen and path.is_file() and o['quality']['eligible']:pending.setdefault(uid,[]).append(o)
    except Exception as exc:self.recovery_errors.append(repr(exc))
   for uid,items in pending.items():
    first=items[0];row=dict(object_id=uid,session_id=first['session_id'],source_id=first['source_id'],track_id=first['track_id'],selected_observations=items,eligible_observations=len(items))
    try:self.submit(row)
    except Exception as exc:self.recovery_errors.append(repr(exc))
  for (info,) in self.spool.db.execute("select info from jobs").fetchall():self.spool.finalize_object(json.loads(info)["object_uuid"])
  self.thread=threading.Thread(target=self.worker_guard,daemon=True);self.thread.start()
 def submit(self,row):
  obs=sorted(row.get('selected_observations',[]),key=lambda x:(x['quality']['score'],x['frame_id']),reverse=True)
  if not obs:self.spool.finalize_uninspectable(row);return
  m=obs[0];path=self.out/'selected'/row['object_id']/(m['observation_id']+'.png');data=path.read_bytes(); backups=[dict(observation_id=x['observation_id'],frame=x['frame_id'],capture_monotonic=x.get('capture_monotonic'),capture_timestamp=x.get('observed_at'),frame_metadata=x.get('frame_metadata',{}),image=str(self.out/'selected'/row['object_id']/(x['observation_id']+'.png'))) for x in obs[1:2]]
  started=time.monotonic()
  infos=[]
  for kind in ('ripeness','disease'):
   info=dict(object_uuid=row['object_id'],track_id=row['track_id'],source_id=row['source_id'],session_id=row['session_id'],frame=m['frame_id'],observation_id=m['observation_id'],inspection_type=kind,attempt=0,capture_monotonic=m.get('capture_monotonic'),capture_timestamp=m.get('observed_at'),robot_id=row.get('robot_id'),robot_pose=row.get('robot_pose'),coordinate_frame=row.get('coordinate_frame'),pose_valid=row.get('pose_valid',False),frame_metadata=m.get('frame_metadata',{}),backups=backups);infos.append(info)
  try:self.spool.submit_pair(infos,data)
  except OSError as e:self.overload.append({'object_uuid':row['object_id'],'error':str(e)});raise
  self.timing.setdefault('registration_ms',[]).append((time.monotonic()-started)*1000)
  with self.spool.lock:self.peak_queue=max(self.peak_queue,self.spool.db.execute("select count(*) from jobs where state='QUEUED'").fetchone()[0])
  self.spooled_bytes=sum(p.stat().st_size for p in (self.out/'durable_spool'/'items').glob('*') if p.is_file())
 def request_preview(self,uid,obs):
  with self.preview_lock:
   if uid in self.preview_seen:return
   try:self.preview_queue.put_nowait((uid,obs))
   except queue.Full:return
   self.preview_seen.add(uid)
 def worker_guard(self):
  try:self.worker()
  except BaseException:self.fatal=traceback.format_exc()
 def use_gpu(self,fn):
  while not self.done and time.monotonic()+.025>=self.gate.next_deadline:time.sleep(.002)
  started=time.monotonic()
  with self.gate.lock:
   self.timing.setdefault('gpu_lock_wait_ms',[]).append((time.monotonic()-started)*1000);return fn()
 def worker(self):
  while True:
   j=self.spool.claim()
   if j is None:
    if self.stop:return
    try:uid,obs=self.preview_queue.get_nowait()
    except queue.Empty:time.sleep(.02);continue
    try:
     req=InspectionRequest('preview-'+uid,obs.source_id,obs.session_id,obs.frame_id,obs.image,track_id=obs.track_id,kind='ripeness');job=Job(req,SimpleNamespace(image=obs.image,object_id=uid),'preview',0)
     a=self.use_gpu(lambda:self.t.infer_many([job])[0]);b=self.use_gpu(lambda:self.d.infer_many([job])[0])
     with self.preview_lock:self.preview_results[uid]={'ripeness':a.attributes,'disease':b.attributes}
    except Exception as exc:
     with self.preview_lock:self.preview_results[uid]={'error':str(exc)}
    finally:self.preview_queue.task_done()
    continue
   try:
    im=cv2.imread(j['image']);assert im is not None,'persisted crop unreadable';uid=j['object_uuid'];req=InspectionRequest(j['key'],j['source_id'],j['session_id'],j['frame'],im,track_id=j['track_id'],kind=j['inspection_type']);job=Job(req,SimpleNamespace(image=im,object_id=uid),'worker',0);model=self.t if j['inspection_type']=='ripeness' else self.d;result=self.use_gpu(lambda:model.infer_many([job])[0]);attrs=result.attributes
    if attrs.get('uncertain') and j['attempt']==0 and j.get('backups'):
     b=j['backups'][0];retry={k:v for k,v in j.items() if k not in ('key','image','sha256')};retry.update(attempt=1,observation_id=b['observation_id'],frame=b['frame'],capture_monotonic=b.get('capture_monotonic'),capture_timestamp=b.get('capture_timestamp'),frame_metadata=b.get('frame_metadata',{}),backups=[]);self.spool.submit(retry,Path(b['image']).read_bytes())
    self.spool.complete(j['key'],'UNKNOWN' if attrs.get('uncertain') else 'COMPLETED',{'attributes':attrs,'observation_id':j['observation_id'],'frame':j.get('frame'),'frame_metadata':j.get('frame_metadata',{})})
   except Exception as e:self.spool.complete(j['key'],'FAILED',{'error':repr(e)})
   self.spool.finalize_object(j['object_uuid'])
 def finish(self):
  self.done=True
  deadline=time.monotonic()+self.finish_timeout
  while True:
   with self.spool.lock:
    pending=self.spool.db.execute("select count(*) from jobs where state in ('QUEUED','RUNNING')").fetchone()[0]
   if not pending:break
   if not self.thread.is_alive() or time.monotonic()>=deadline:break
   time.sleep(.02)
  self.stop=True;self.thread.join(timeout=max(0,deadline-time.monotonic()))
  if self.thread.is_alive() or pending:
   return dict(jobs=0,failed=0,pending=pending,worker_alive=self.thread.is_alive(),fatal=self.fatal,overload=self.overload,incomplete=True,recovery_problems=['worker timeout or stopped'],timings=self.timing)
  with self.spool.lock:rows=self.spool.db.execute('select key,info,state,result from jobs').fetchall()
  result=dict(jobs=len(rows),completed=sum(x[2] in ('COMPLETED','UNKNOWN') for x in rows),failed=sum(x[2]=='FAILED' for x in rows),peak_queue=self.peak_queue,queue_full_events=self.queue_full_events,spooled_bytes=self.spooled_bytes,jobs_detail=[dict(uid=x[0],info=json.loads(x[1]),status=x[2],result=json.loads(x[3]) if x[3] else None) for x in rows],quota_bytes=self.limit,recovery_problems=self.spool.problems+self.recovery_errors,job_unit='one attribute inspection')
  result.update(pending=0,worker_alive=False,fatal=self.fatal,overload=self.overload,incomplete=bool(self.fatal or self.overload),timings=self.timing,cleanup_timings=self.spool.timings);self.spool.close();return result
