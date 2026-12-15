import hashlib,json,pathlib,subprocess
for path in ['/home/pinky/person_following/control.yaml','/home/pinky/person_following/sensor_fusion/mate1.yaml']:
 p=pathlib.Path(path); print(path,hashlib.sha256(p.read_bytes()).hexdigest());print(p.read_text())
for p in pathlib.Path('/proc').glob('[0-9]*/cmdline'):
 try:
  c=p.read_bytes().replace(b'\0',b' ').decode()
  if any(x in c for x in ('motor_node','robot_node','motor_controller','pinky_motor','dynamixel_controller','ros2 launch')):print('PROCESS',p.parent.name,c)
 except OSError:pass
print(subprocess.run(['bash','-c','source /opt/ros/jazzy/setup.bash && source /home/pinky/farmmate_ws/install/setup.bash && ros2 topic list -t'],capture_output=True,text=True,timeout=15).stdout)
