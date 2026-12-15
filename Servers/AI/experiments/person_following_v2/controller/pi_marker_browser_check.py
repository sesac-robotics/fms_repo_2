import pathlib,sys,json,time,socket,hashlib
r=pathlib.Path('/home/pinky/pf-v2-controller-1207');sys.path.insert(0,str(r));sys.path.insert(0,str(r/'marker-left-v2'))
from local_range_hook import LocalRangeHook
hook=LocalRangeHook(str(r/'range_route.py'),str(r/'marker-left-v2/fusion.json'));hook.close();print('ACTUAL_FUSION_CONSTRUCTOR_CLOSED_NO_CAMERA',flush=True)
from marker_ui import MarkerUI
import numpy as np
sock=socket.socket();sock.bind(('127.0.0.1',19653));sock.close()
image=np.zeros((480,640,3),dtype=np.uint8);image[100:350,200:440]=[30,180,220]
ui=MarkerUI();ui.begin(image,'SYNTHETIC-POINTER-TEST:left:1','left',r/'marker-left-v2/synthetic-browser-ack.json',180)
print('SYNTHETIC_UI_READY; NO_CAMERA',flush=True)
end=time.monotonic()+180
try:
 while time.monotonic()<end:
  time.sleep(.1)
finally:ui.close()
