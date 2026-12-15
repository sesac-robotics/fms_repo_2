"""CPU test: real object pipeline and durable queue with deterministic model stubs."""
import sys
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'app' / 'strawberry'))
import cv2
import numpy as np
import cropai.object_pipeline as op
from cropai.contracts import FramePacket, Detection, TrackedObject
from candidate import ArchivePipeline, Gate
from dispatcher_v2 import Dispatcher
from quality import capture_edge

class FakeClassifier:
    def __init__(self, config): self.model = None
    def infer_many(self, jobs):
        return [SimpleNamespace(attributes={'ripeness': {'label':'ripe'}, 'uncertain': False}) for _ in jobs]
class FakeDisease:
    def __init__(self, config): pass
    def infer_many(self, jobs):
        return [SimpleNamespace(attributes={'class_name':'unknown', 'uncertain':True}) for _ in jobs]
class Move:
    def residual(self, *args): return 0
class Tracker:
    def __init__(self): self.t=Move()
    def reset(self): pass

class ObjectPipelineIntegrationTest(unittest.TestCase):
    def test_video_frames_become_durable_final_results(self):
        old_capture=op.capture; op.capture=capture_edge
        try:
            with tempfile.TemporaryDirectory() as tmp, patch('dispatcher_v2.CropClassifier', FakeClassifier), patch('dispatcher_v2.TrtDisease', FakeDisease), patch('dispatcher_v2.YOLO', return_value=object()):
                out=Path(tmp); video=out/'sample.avi'
                writer=cv2.VideoWriter(str(video),cv2.VideoWriter_fourcc(*'MJPG'),10,(160,100))
                self.assertTrue(writer.isOpened())
                rng=np.random.default_rng(2)
                for _ in range(4): writer.write(rng.integers(30,210,(100,160,3),dtype=np.uint8))
                writer.release()
                cap=cv2.VideoCapture(str(video)); self.assertTrue(cap.isOpened())
                gate=Gate(); dispatcher=Dispatcher(out,gate,{'t05':'unused','resnet':'unused','t05_engine':'unused','resnet_engine':'unused'},min_free=0,finish_timeout=5)
                pipeline=ArchivePipeline(None,Tracker(),[],dict(mode='D',quality=dict(min_size=8,min_sharpness=0,max_dark_fraction=1,max_bright_fraction=1,reject_boundary=False,max_neighbor_overlap=1),observations=dict(min_gap_frames=1)),out,dispatcher=dispatcher)
                try:
                    for i in range(1,5):
                        ok,frame=cap.read(); self.assertTrue(ok)
                        box=(25,20,65,70)
                        pipeline.process(FramePacket('cam','session',i,time.monotonic(),frame),detections=[Detection(0,box,'strawberry','strawberry',.9,'stub')],tracks=[TrackedObject('1',i,box,0)])
                    pipeline.close()
                    summary=dispatcher.finish()
                    self.assertFalse(summary['incomplete']); self.assertEqual(summary['failed'],0)
                    import sqlite3, json
                    with sqlite3.connect(out/'durable_spool'/'spool.sqlite') as db:
                        rows=db.execute('SELECT result FROM final_results').fetchall()
                    self.assertEqual(len(rows),1)
                    result=json.loads(rows[0][0]); self.assertEqual(result['attributes']['disease']['state'],'UNKNOWN')
                    self.assertTrue(result['object_uuid'])
                finally: cap.release()
        finally: op.capture=old_capture
