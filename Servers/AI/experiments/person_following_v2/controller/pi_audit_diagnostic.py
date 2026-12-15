import json,pathlib,hashlib,subprocess
root=pathlib.Path('/home/pinky/pf-v2-controller-1207')
p=root/'decisions-actual.jsonl';rows=[json.loads(x) for x in p.read_text().splitlines()]
print('LOG_SHA',hashlib.sha256(p.read_bytes()).hexdigest())
print('rows',len(rows),'first',rows[0],'last',rows[-1]);print('allzero',all(x['output']==dict(linear_mps=0.,angular_radps=0.,ready=False) for x in rows))
for t in ('scan','tf','tf_static','joint_states','odom'):
 cmd='source /opt/ros/jazzy/setup.bash && source /home/pinky/mate1/install/setup.bash && export ROS_DOMAIN_ID=11 && ros2 topic info /mate1/'+t+' --verbose'
 r=subprocess.run(['bash','-c',cmd],capture_output=True,text=True,timeout=8)
 print('TOPIC',t,r.stdout,r.stderr)
for p in pathlib.Path('/proc').glob('[0-9]*/cmdline'):
 try:
  c=p.read_bytes().replace(b'\0',b' ').decode()
  if any(x in c for x in ('motor_node','robot_node','motor_controller','pinky_motor','dynamixel_controller','ros_local.py')):print('GUARD',c)
 except OSError:pass
