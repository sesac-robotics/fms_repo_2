"""Record the exact image-to-image warp BoT-SORT applies; uncertainty defers splitting."""
import numpy as np
class MotionTracker:
 def __init__(self,tracker):self.tracker=tracker;self.reset()
 def reset(self):
  self.tracker.reset();self.history={};self.sequence=0;self.cumulative=np.eye(3);self.bad=0;self.hooked=False
 def update(self,packet,detections):
  self.last_warp=None
  out=self.tracker.update(packet,detections)
  if not self.hooked and self.tracker.backend is not None:
   gmc=self.tracker.backend.gmc; original=gmc.apply
   def apply(*args,**kwargs):
    h=original(*args,**kwargs);self.last_warp=np.asarray(h,dtype=float).copy();return h
   gmc.apply=apply;self.hooked=True
  h=self.last_warp;valid=False
  if h is not None and h.shape==(2,3) and np.isfinite(h).all():
   det=np.linalg.det(h[:,:2]);valid=.8<det<1.2 and not np.allclose(h,np.eye(2,3),atol=1e-6)
  if self.sequence and not valid:self.bad+=1
  if valid:self.cumulative=np.vstack((h,[0,0,1]))@self.cumulative
  self.history[packet.frame_id]=(self.cumulative.copy(),self.bad,packet.capture_timestamp)
  self.sequence+=1
  if len(self.history)>512:self.history.pop(next(iter(self.history)))
  return out
 def residual(self,old_frame,packet,old,new):
  a=self.history.get(old_frame);b=self.history.get(packet.frame_id)
  if not a or not b or a[1]!=b[1] or not 0< b[2]-a[2] <=2:return None
  try:H=b[0]@np.linalg.inv(a[0])
  except np.linalg.LinAlgError:return None
  x=np.array([(old[0]+old[2])/2,(old[1]+old[3])/2,1]);y=np.array([(new[0]+new[2])/2,(new[1]+new[3])/2]);return float(np.linalg.norm((H@x)[:2]-y))
