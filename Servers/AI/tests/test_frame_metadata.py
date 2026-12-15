import json
import sqlite3
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'app'/'strawberry'))
import cv2
import numpy as np
from cropai.contracts import FramePacket,Detection,TrackedObject
from cropai.observations import capture
from durable import Spool

def test_crop_metadata_and_sqlite_roundtrip(tmp_path):
    meta={'frame_id':8,'robot_id':1,'pose_valid':True,'x':1.,'y':2.,'yaw':.5,'pose_timestamp':123.,'capture_timestamp':123.1,'coordinate_frame':'map','camera_side':'right'}
    packet=FramePacket('camera','session',9,123.,np.full((100,100,3),100,np.uint8),metadata=meta)
    det=Detection(0,(20,20,70,70),'strawberry','fruit',.9,'model',{})
    track=TrackedObject('1',9,(20,20,70,70),0)
    obs=capture(packet,track,det,'object',123.,[],{'min_sharpness':0})
    meta['x']=99
    assert obs.metadata()['frame_metadata']['x']==1.
    spool=Spool(tmp_path,min_free=0)
    try:
        for kind in ('ripeness','disease'):
            info={'session_id':'session','object_uuid':'object','observation_id':'obs','inspection_type':kind,'attempt':0,'frame':9,'frame_metadata':obs.metadata()['frame_metadata']}
            spool.submit(info,b'png');job=spool.claim();assert spool.complete(job['key'],'COMPLETED',{'attributes':{},'observation_id':'obs','frame_metadata':job['frame_metadata']})
        assert spool.finalize_object('object')
        result=json.loads(spool.db.execute('select result from final_results').fetchone()[0])
        assert result['frame_id']==8 and result['robot_pose']['x']==1. and result['pose_timestamp']==123.
    finally:spool.close()
