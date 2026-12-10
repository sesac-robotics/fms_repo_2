import json,pathlib,hashlib,time
root=pathlib.Path('/home/pinky/pf-v2-controller-1207')
rows=[json.loads(x) for x in (root/'torqueoff-decisions.jsonl').read_text().splitlines()]
print('ROWS',len(rows),'LAST',rows[-1])
print('HEALTH',(root/'torqueoff-health.json').read_text());print('MOTORLOG',(root/'torqueoff-motor.log').read_text()[-1800:])
print('COVERAGE',next((r['scan_diagnostic'] for r in reversed(rows) if r.get('scan_diagnostic')),None))
for name in ('torqueoff-decisions.jsonl','torqueoff-motor.log','registers-before.json','registers-after.json','torqueoff-health.json'):
 print('HASH',name,hashlib.sha256((root/name).read_bytes()).hexdigest())
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer,TransformException
from rclpy.time import Time
rclpy.init();n=Node('pfv2_tf_readonly_audit');buf=Buffer();records=[]
def callback(msg,static):
 for t in msg.transforms:
  if static:buf.set_transform_static(t,'audit')
  else:buf.set_transform(t,'audit')
  records.append(dict(parent=t.header.frame_id,child=t.child_frame_id,stamp_ns=t.header.stamp.sec*1000000000+t.header.stamp.nanosec,translation=[t.transform.translation.x,t.transform.translation.y,t.transform.translation.z],quaternion_xyzw=[t.transform.rotation.x,t.transform.rotation.y,t.transform.rotation.z,t.transform.rotation.w],static=static))
n.create_subscription(TFMessage,'/mate1/tf',lambda m:callback(m,False),50)
n.create_subscription(TFMessage,'/mate1/tf_static',lambda m:callback(m,True),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
end=time.monotonic()+3
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
lookups=[]
for source in ('rplidar_link','front_camera_link'):
 try:
  t=buf.lookup_transform('base_link',source,Time());lookups.append(dict(target='base_link',source=source,stamp_ns=t.header.stamp.sec*1000000000+t.header.stamp.nanosec,translation=[t.transform.translation.x,t.transform.translation.y,t.transform.translation.z],quaternion_xyzw=[t.transform.rotation.x,t.transform.rotation.y,t.transform.rotation.z,t.transform.rotation.w]))
 except TransformException as e:lookups.append(dict(target='base_link',source=source,error=str(e)))
p=root/'tf-evidence.json';p.write_text(json.dumps(dict(records=records,lookups=lookups,physical_calibration_verified=False),indent=2));print('TF',lookups,'HASH',hashlib.sha256(p.read_bytes()).hexdigest())
n.destroy_node();rclpy.shutdown()
