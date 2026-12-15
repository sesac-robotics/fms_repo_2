from interface import *
p=MockPose({1.:({'x':1},'map',True),2.:({'x':2},'map',True)})
a=capture_location(p,robot_id='r',session_id='s',track_id='t',object_uuid='o',observation_id='first',capture_timestamp=1.)
b=capture_location(p,robot_id='r',session_id='s',track_id='t',object_uuid='o',observation_id='best',capture_timestamp=2.)
assert a.robot_pose['x']==1 and b.robot_pose['x']==2 and b.observation_id=='best'
assert NoPose().pose_at(2.)==(None,None,False)
r=MockReceiver();obj={'object_uuid':'o'};assert try_send(r,obj)['status']=='DELIVERED';assert try_send(r,obj)['status']=='DELIVERED';assert len(r.rows)==1
assert try_send(MockReceiver(fail=True),obj)['status']=='FAILED'
print('interface mock tests passed')
