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
