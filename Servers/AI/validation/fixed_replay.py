import sys,os,time,json,inspect,textwrap,uuid,threading
from pathlib import Path
from dataclasses import asdict
kind,video,out,start,count=sys.argv[1:];start=int(start);count=int(count);out=Path(out);out.mkdir(parents=True,exist_ok=True)
orig=Path('/home/jang/dev_ws/Pinky/strawberry_workspace');repo=Path('/home/jang/orca/workspaces/farmmate/feature-strawberry/Servers/AI'); rel=orig/'releases/farmmate_camera_trial_20261214'; asset=repo/'assets/strawberry'
os.chdir(orig if kind=='original' else repo)
sys.path.insert(0,str(orig/'pipelines/current' if kind=='original' else repo/'app/strawberry'));sys.path.insert(0,str(rel if kind=='original' else repo/'app/strawberry'))
os.environ['YOLO_CONFIG_DIR']=str(out/'yolo');os.environ['MPLCONFIGDIR']=str(out/'mpl');os.environ['YOLO_AUTOINSTALL']='false'
import cv2,numpy as np,torch
from ultralytics import YOLO
from cropai.configuration import load_config
from cropai.adapters import FruitDetector,Tracker
import cropai.adapters as am
import cropai.object_pipeline as op
from cropai.contracts import FramePacket,InspectionRequest
from cropai.object_models import Job
from candidate import Gate,GateDetector,ArchivePipeline
from dispatcher_v2 import Dispatcher
from motion import MotionTracker
from quality import capture_edge
from types import SimpleNamespace
class Clock:
 def __init__(self):self.now=10000.
 def monotonic(self):return self.now
 def __getattr__(self,k):return getattr(time,k)
clock=Clock();op.time=clock;op.capture=capture_edge
torch.set_num_threads(4)
cfg=load_config(str(orig/'experiments/detection_reassessment_20261213/pipeline_T02.yaml' if kind=='original' else repo/'config/strawberry.yaml'))
if kind!='original':cfg['detector']['weights']=str(asset/'T02.pt')
src=textwrap.dedent(inspect.getsource(FruitDetector.infer)).replace("head=self.model.model.model[-1] if hasattr(self.model,'model') else None",'head=None');ns={};exec(compile(src,'engine','exec'),am.__dict__,ns)
class Engine(FruitDetector):infer=ns['infer']
det=Engine(cfg['detector']);det.model=YOLO(str(orig/'experiments/T02_engine_optimization_20261213/aux_models/T02.engine' if kind=='original' else asset/'T02.engine'),task='detect');det.config={**det.config,'predict_args':{**det.config.get('predict_args',{}),'rect':False}}
gate=Gate();weights={'t05':orig/'results/T05_integrated_20261212/model/weights/best.pt','resnet':orig/'models/disease_resnet50.pt'} if kind=='original' else {'t05':asset/'T05.pt','resnet':asset/'disease_resnet50.pt','t05_engine':asset/'T05.engine','resnet_engine':asset/'resnet50_fp16.engine'}
dispatcher=Dispatcher(out,gate,weights,finish_timeout=120)
with gate.lock:
 det.model.predict(np.zeros((640,640,3),np.uint8),device='cuda',imgsz=640,verbose=False,rect=False)
 dispatcher.t.model.predict(np.zeros((224,224,3),np.uint8),device='cuda',imgsz=224,verbose=False)
 sample=np.zeros((80,80,3),np.uint8);req=InspectionRequest('warm','warm','warm',1,sample,track_id='warm',kind='disease');dispatcher.d.infer_many([Job(req,SimpleNamespace(image=sample,object_id='warm'),'warm',0)]);torch.cuda.synchronize()
class Track:
 def __init__(self,t):self.t=t
 def reset(self):self.t.reset()
 def update(self,*a):return self.t.update(*a)
class D:
 def __init__(self,d):self.d=d;self.ms=[];self.last=[]
 def infer(self,p):
  st=time.perf_counter();x=self.d.infer(p);self.ms.append((time.perf_counter()-st)*1000);self.last=[{k:v for k,v in asdict(z).items() if k!='mask'} for z in x];return x
class P(ArchivePipeline):
 def finalize(self,record,reason):
  record.update(robot_id='mate3',robot_pose=None,coordinate_frame=None,pose_valid=False)
  super().finalize(record,reason)
d=D(det); tracker=Track(MotionTracker(Tracker(cfg.get('tracker',{}).get('type','botsort'),cfg.get('tracker',{}).get('config'))));pipeline=P(GateDetector(d,gate),tracker,[],{**cfg['object'],'mode':cfg['mode'],'lost_seconds':1.},out,dispatcher=dispatcher)
cap=cv2.VideoCapture(video);cap.set(cv2.CAP_PROP_POS_FRAMES,start); n=0;beg=time.perf_counter()
with (out/'fixed_frames.jsonl').open('w') as log:
 while count<=0 or n<count:
  ok,im=cap.read()
  if not ok:break
  frame_no=start+2*n
  clock.now=10000+frame_no/30
  gate.next_deadline=time.monotonic()+1/15
  st=time.perf_counter();result=pipeline.process(FramePacket('mate1_camera','fixed',frame_no+1,clock.now,im,robot_id='mate3'),media_timestamp=clock.now);elapsed=(time.perf_counter()-st)*1000
  log.write(json.dumps({'frame_id':frame_no+1,'timestamp':clock.now,'detections':d.last,'tracks':result['tracks'],'objects':result['objects'],'process_ms':elapsed},default=str)+'\n')
  n+=1
  if not cap.grab():break
  if n%500==0:print(kind,'frames',n,flush=True)
cap.release();pipeline.close();summary=dispatcher.finish();torch.cuda.synchronize();(out/'fixed_summary.json').write_text(json.dumps({'frames':n,'elapsed':time.perf_counter()-beg,'summary':summary},default=str,indent=2));print(kind,'done',n,'summary',summary.get('failed'),summary.get('pending'),flush=True)
