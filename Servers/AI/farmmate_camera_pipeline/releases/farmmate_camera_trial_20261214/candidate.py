"""Experimental timestamp lifetime and durable bounded asynchronous inspection; no production edits."""
import sys,inspect,textwrap,time,threading,queue,json,os,cv2,torch,sqlite3,numpy as np
from pathlib import Path
from types import SimpleNamespace
from cropai.object_pipeline import ObjectPipeline
import cropai.object_pipeline as op
from cropai.object_models import CropClassifier,Job
from ultralytics import YOLO
from backend_adapter import TrtDisease as WholeFruitResNet
from cropai.contracts import InspectionRequest
# Reuse the installed pipeline process verbatim except timestamp-based lifetime.
src=textwrap.dedent(inspect.getsource(ObjectPipeline.process))
pairs=[("first_capture_monotonic=packet.capture_timestamp,", "first_capture_monotonic=packet.capture_timestamp,last_capture_monotonic=packet.capture_timestamp,"),("last_observed_at=stamp,bbox=track.bbox,tracking='active'", "last_observed_at=stamp,last_capture_monotonic=packet.capture_timestamp,bbox=track.bbox,tracking='active'"),("delta=packet.frame_id-record['last_frame']", "delta=packet.capture_timestamp-record['last_capture_monotonic']"),("delta>self.config.get('lost_frames',30)", "delta>self.config.get('lost_seconds',1.0)")]
for a,b in pairs:
 assert a in src,a
 src=src.replace(a,b)
old_distance="distance=np.hypot((old[0]+old[2]-new[0]-new[2])/2,(old[1]+old[3]-new[1]-new[3])/2)"
assert old_distance in src
src=src.replace(old_distance,"distance=self.tracker.t.residual(record['last_frame'],packet,old,new)\n            if distance is None:\n                self.counters['motion_uncertain']+=1\n                raw=np.hypot((old[0]+old[2]-new[0]-new[2])/2,(old[1]+old[3]-new[1]-new[3])/2)\n                extent=max(old[2]-old[0],old[3]-old[1],new[2]-new[0],new[3]-new[1],1)\n                if raw>self.config.get('jump_ratio',3.)*extent:self.counters['motion_uncertain_quarantined']+=1;continue\n                distance=raw")
# Inspection runs in the durable worker, so after tracking ends do not wait for synchronous inspection deadlines.
src=src.replace('closing_at=start+self.deadline','closing_at=start')
ns={};exec(compile(src,'candidate_timestamp_process','exec'),op.__dict__,ns)
class TimestampPipeline(ObjectPipeline):
 process=ns['process']

class Dispatcher:
 """At most 8 queued UUIDs; selected PNGs and sqlite pending rows persist; 512MiB quota."""
 def __init__(self,out,gate,weights):
  self.out=Path(out);self.gate=gate;self.lock=threading.Lock();self.queue=queue.Queue(maxsize=8);self.done=False;self.stopped=False;self.peak_queue=0;self.queue_full_events=0;self.spooled_bytes=0;self.limit=512*1024*1024;self.errors=[]
  self.db=sqlite3.connect(str(self.out/'work.sqlite'),check_same_thread=False);self.db.execute('create table if not exists jobs (uid text primary key, info text not null, status text not null, result text, created real, finished real)');self.db.execute("update jobs set status='deferred' where status='queued'");self.db.commit()
  self.t=CropClassifier(dict(weights=str(weights['t05']),model_id='T05_v1',kind='ripeness',device='cuda',imgsz=224,min_confidence=.6));self.t.model=YOLO(str(Path.cwd()/'experiments/T02_engine_optimization_20261213/aux_models/T05.engine'),task='classify');self.d=WholeFruitResNet(dict(resnet=str(weights['resnet']),model_id='disease_whole_fruit',kind='disease',device='cuda',min_confidence=.6));
  if os.environ.get('T02_P03_WARM')=='1':
   image=np.zeros((80,80,3),np.uint8);req=InspectionRequest('warm','warm','warm',1,image,track_id='warm',kind='ripeness');job=Job(req,SimpleNamespace(image=image,object_id='warm'),'worker',0);self.t.infer_many([job]);self.d.infer_many([job]);torch.cuda.synchronize()
  self.thread=threading.Thread(target=self.worker,daemon=False);self.thread.start()
 def submit(self,row):
  obs=sorted(row.get('selected_observations',[]),key=lambda x:(x['quality']['score'],x['frame_id']),reverse=True)
  if not obs:return
  meta=obs[0];path=self.out/'selected'/row['object_id']/(meta['observation_id']+'.png');self.spooled_bytes+=sum(p.stat().st_size for p in path.parent.glob('*.png'))
  if self.spooled_bytes>self.limit:
   self.errors.append('spool_limit_exceeded; observation input must stop, saved files retained');raise RuntimeError(self.errors[-1])
  data=dict(uid=row['object_id'],track_id=row['track_id'],source_id=row['source_id'],session_id=row['session_id'],frame=meta['frame_id'],image=str(path),obs=meta['observation_id'])
  with self.lock:
   self.db.execute('insert or ignore into jobs(uid,info,status,created) values (?,?,?,?)',(data['uid'],json.dumps(data),'deferred',time.monotonic()));self.db.commit()
  self.fill()
 def fill(self):
  with self.lock:
   while not self.queue.full():
    row=self.db.execute("select uid,info from jobs where status='deferred' order by created limit 1").fetchone()
    if not row:break
    self.db.execute("update jobs set status='queued' where uid=? and status='deferred'",(row[0],));self.queue.put_nowait(row);self.db.commit();self.peak_queue=max(self.peak_queue,self.queue.qsize())
   if self.queue.full() and self.db.execute("select 1 from jobs where status='deferred' limit 1").fetchone():self.queue_full_events+=1
 def use_gpu(self,fn):
  while not self.done and time.monotonic()+.025>=self.gate.next_deadline:time.sleep(.002)
  with self.gate.lock:return fn()
 def worker(self):
  while True:
   try:uid,info=self.queue.get(timeout=.02)
   except queue.Empty:
    if self.stopped:break
    continue
   try:
    worker_started=time.monotonic();d=json.loads(info);im=cv2.imread(d['image']);assert im is not None,'missing persisted Crop';req=InspectionRequest(uid,d['source_id'],d['session_id'],d['frame'],im,track_id=d['track_id'],kind='ripeness');job=Job(req,SimpleNamespace(image=im,object_id=uid),'worker',0)
    a=self.use_gpu(lambda:self.t.infer_many([job])[0]);t05_finished=time.monotonic();b=self.use_gpu(lambda:self.d.infer_many([job])[0]);disease_finished=time.monotonic();result=dict(t05=a.attributes,disease=b.attributes,observation_id=d['obs'],worker_started_at=worker_started,t05_finished_at=t05_finished,disease_finished_at=disease_finished);state='complete'
   except Exception as e:result={'error':repr(e)};state='failed'
   with self.lock:self.db.execute('update jobs set status=?,result=?,finished=? where uid=?',(state,json.dumps(result,ensure_ascii=False),time.monotonic(),uid));self.db.commit()
   self.queue.task_done();self.fill()
 def finish(self):
  self.done=True
  while True:
   self.fill()
   with self.lock:pending=self.db.execute("select count(*) from jobs where status in ('deferred','queued')").fetchone()[0]
   if not pending:break
   time.sleep(.02)
  self.stopped=True;self.thread.join();rows=self.db.execute('select uid,info,status,result,created,finished from jobs').fetchall();self.db.close();return dict(jobs=len(rows),completed=sum(r[2]=='complete' for r in rows),failed=sum(r[2]=='failed' for r in rows),peak_queue=self.peak_queue,queue_full_events=self.queue_full_events,spooled_bytes=self.spooled_bytes,jobs_detail=[dict(uid=r[0],info=json.loads(r[1]),status=r[2],result=json.loads(r[3]) if r[3] else None,created=r[4],finished=r[5]) for r in rows],quota_bytes=self.limit)
class Gate:
 def __init__(self):self.lock=threading.Lock();self.next_deadline=time.monotonic()+1;self.wait_ms=[]
class GateDetector:
 def __init__(self,wrapped,gate):self.wrapped=wrapped;self.gate=gate;self.ms=wrapped.ms
 def infer(self,p):
  z=time.monotonic()
  with self.gate.lock:
   self.gate.wait_ms.append((time.monotonic()-z)*1000);return self.wrapped.infer(p)
class ArchivePipeline(TimestampPipeline):
 def __init__(self,*a,dispatcher,**kw):self.dispatcher=dispatcher;super().__init__(*a,**kw)
 def finalize(self,record,reason):
  super().finalize(record,reason);self.dispatcher.submit(self.recent_final[-1])
