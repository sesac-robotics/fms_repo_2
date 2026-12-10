"""Existing owner supplies exact transient frame; numeric saved ACK required."""
import time
from marker_ui import MarkerUI
_UI=None

def confirm_roi(frame,*,phase,frame_sequence,output):
    global _UI
    if _UI is None:_UI=MarkerUI()
    _UI.begin(frame,frame_sequence,phase,output,wait_s=180)
    while True:
        status=_UI.status()
        if status['ack'] is not None:return status['ack']
        if status['remaining_s']<=0:raise TimeoutError('ROI expired without saved ACK')
        time.sleep(.05)
