from pathlib import Path
import subprocess
p=Path('/proc/4844')
print('cwd',p.joinpath('cwd').resolve())
env=dict(x.split('=',1) for x in p.joinpath('environ').read_text().split('\0') if '=' in x)
for k in ('ROS_DOMAIN_ID','RMW_IMPLEMENTATION','AMENT_PREFIX_PATH','PYTHONPATH'):print(k,env.get(k))
cmd='source /opt/ros/jazzy/setup.bash && source /home/pinky/farmmate_ws/install/setup.bash && ros2 topic list -t'
print(subprocess.run(['bash','-c',cmd],env=env,capture_output=True,text=True,timeout=15).stdout)
