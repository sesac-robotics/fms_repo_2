"""Approved torque-off diagnostic supervisor, never sends nonzero goals."""
import hashlib,json,os,pathlib,signal,socket,subprocess,sys,time
from person_following.robot_control.motor_session import port_owners
from dynamixel_sdk import PortHandler,PacketHandler,COMM_SUCCESS
root=pathlib.Path('/home/pinky/pf-v2-controller-1207')
port='/dev/ttyAMA4'
assert socket.gethostname().split('.')[0]=='mate1',socket.gethostname()
assert not port_owners(port),'UART owned'
def readregs():
 p=PortHandler(port);h=PacketHandler(2.0);assert p.openPort();assert p.setBaudRate(1000000)
 try:
  out={}
  for i in (1,2):
   row={}
   for name,addr,size in [('model',0,2),('firmware',6,1),('drive',10,1),('mode',11,1),('startup',60,1),('torque',64,1),('watchdog',98,1),('goal',104,4),('present',128,4)]:
    v,c,e=getattr(h,'read%dByteTxRx'%size)(p,i,addr);assert c==COMM_SUCCESS and e==0,(i,name,c,e);row[name]=v
   out[i]=row
  return out
 finally:p.closePort()
before=readregs();print('BEFORE',before,flush=True);(root/'registers-before.json').write_text(json.dumps(before))
for row in before.values():
 assert row['torque']==0 and row['goal']==0 and row['model']==1200 and row['firmware']>=46
 assert row['startup']&3==0 and row['drive']&8==0
cmd=[sys.executable,'-m','person_following.robot_control.motor_node','--profile','/home/pinky/person_following/sensor_fusion/mate1.yaml','--hardware-approved','--no-motion','--torque-off','--health-file',str(root/'torqueoff-health.json')]
with (root/'torqueoff-motor.log').open('x') as log:
 motor=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT)
 try:
  time.sleep(5)
  assert motor.poll() is None,'motor exited before observer'
  obs=subprocess.run([sys.executable,str(root/'ros_local.py'),'--config',str(root/'diagnostic.json'),'--log',str(root/'torqueoff-decisions.jsonl'),'--seconds','10'],capture_output=True,text=True,timeout=13)
  print('OBSERVER',obs,flush=True)
 finally:
  if motor.poll() is None:motor.send_signal(signal.SIGINT)
  try:motor.wait(timeout=6)
  except subprocess.TimeoutExpired:raise RuntimeError('Graceful stop failed; do not replace/reopen UART')
assert not port_owners(port),'UART not released'
after=readregs();print('AFTER',after,flush=True);(root/'registers-after.json').write_text(json.dumps(after))
assert all(row['torque']==row['goal']==row['watchdog']==0 for row in after.values())
print('UART_RELEASED',not port_owners(port),flush=True)
