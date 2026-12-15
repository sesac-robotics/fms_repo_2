import sys,time,numpy as np
sys.path.insert(0,'/home/pinky/pf-v2-controller-1207')
from marker_ui import MarkerUI
ui=MarkerUI();ui.offer_frame(np.zeros((480,640,3),dtype=np.uint8),'PLACEHOLDER-NOT-CAMERA')
time.sleep(40);ui.close()
