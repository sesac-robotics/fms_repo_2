"""Interactive single-controller test; x on exit, h only while this loop runs."""
import sys
sys.path.append('/usr/lib/python3/dist-packages')
import select
import signal

def stop_on_signal(signum, frame):
    raise KeyboardInterrupt

signal.signal(signal.SIGTERM, stop_on_signal)
from cctv_ros_transport import RosPanTilt
controller=RosPanTilt()
try:
    print('Enter c=center/enable, a=right, d=left, w=up, s=down, x=disable, q=quit')
    print('c moves to 90/120. No motion until c is entered.')
    while True:
        if select.select([sys.stdin],[],[],0.1)[0]:
            line=sys.stdin.readline()
            if not line or line.strip()=='q': break
            key=line.strip()
            if key in ('a','d','w','s','c','x'):
                print(controller.send(key))
        if controller.state and controller.state[3]: controller.check_health()
finally:
    controller.close()
