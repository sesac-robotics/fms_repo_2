"""Actual HTTP numeric POST + durable ACK, synthetic frame only."""
import json,tempfile,urllib.request,urllib.error
from pathlib import Path
import numpy as np
from marker_ui import MarkerUI
with tempfile.TemporaryDirectory() as folder:
    ui=MarkerUI(0);port=ui.server.server_address[1];base='http://127.0.0.1:'+str(port)
    try:
        path=Path(folder)/'confirmation.json';ui.begin(np.zeros((480,640,3),dtype=np.uint8),'FAKE:7','left',path,180)
        status=json.load(urllib.request.urlopen(base+'/status'))
        item={k:status[k] for k in ('session_id','frame_sequence','phase')};item['roi']=[10,20,110,220]
        request=urllib.request.Request(base+'/confirm',data=json.dumps(item).encode(),headers={'Content-Type':'application/json'})
        ack=json.load(urllib.request.urlopen(request));assert ack['saved'] and json.loads(path.read_text())==ack
        assert json.load(urllib.request.urlopen(base+'/status'))['ack']==ack
        ui.begin(np.zeros((480,640,3),dtype=np.uint8),'FAKE:8','left',Path(folder)/'next.json',180)
        try:urllib.request.urlopen(request);raise AssertionError('stale accepted')
        except urllib.error.HTTPError as e:assert e.code==409
        print('HTTP POST persisted ACK; status ACK; stale session409; synthetic frame only')
    finally:ui.close()
