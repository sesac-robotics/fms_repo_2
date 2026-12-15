"""Internal adapter boundary; this is not a declared FMS contract."""
from dataclasses import dataclass,asdict
from typing import Any,Protocol
@dataclass(frozen=True)
class ObservationLocation:
 robot_id:str
 session_id:str
 track_id:str
 object_uuid:str
 observation_id:str
 capture_timestamp:float
 robot_pose:Any=None
 coordinate_frame:str|None=None
 pose_valid:bool=False
 def __post_init__(self):
  if self.pose_valid and (self.robot_pose is None or not self.coordinate_frame):raise ValueError('valid pose requires coordinates and frame')
class PoseProvider(Protocol):
 def pose_at(self,timestamp:float)->tuple[Any,str|None,bool]:...
class NoPose:
 def pose_at(self,timestamp):return None,None,False
class MockPose:
 def __init__(self,by_timestamp):self.by_timestamp=by_timestamp
 def pose_at(self,timestamp):return self.by_timestamp.get(timestamp,(None,None,False))
def capture_location(provider,*,robot_id,session_id,track_id,object_uuid,observation_id,capture_timestamp):
 pose,frame,valid=provider.pose_at(capture_timestamp)
 return ObservationLocation(robot_id,session_id,track_id,object_uuid,observation_id,capture_timestamp,pose,frame,valid)
class MockReceiver:
 def __init__(self,fail=False):self.fail=fail;self.rows={}
 def send(self,result):
  if self.fail:raise ConnectionError('mock external unavailable')
  self.rows.setdefault(result['object_uuid'],result)
def try_send(receiver,result):
 try:receiver.send(result);return {'status':'DELIVERED'}
 except Exception as exc:return {'status':'FAILED','error':repr(exc)}
