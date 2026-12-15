"""Test-only model substitutions; production entry point has no fake mode."""
import runpy
import sys
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import torch
import ultralytics

root=Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root/'app'/'strawberry'))
torch.cuda.is_available=lambda: True
torch.cuda.synchronize=lambda: None

class FakeBoxes:
    def __init__(self): self.data=np.array([[25,20,65,70,.95,0]],dtype=np.float32)
    def cpu(self): return self
class FakeYolo:
    def __init__(self, *args, **kwargs): self.names={0:'strawberry'}; self.task='detect'
    def predict(self, *args, **kwargs): return [SimpleNamespace(boxes=FakeBoxes(), masks=None)]
ultralytics.YOLO=FakeYolo

import dispatcher_v2
class FakeClassifier:
    def __init__(self, config): self.model=None
    def infer_many(self,jobs): return [SimpleNamespace(attributes={'ripeness':{'label':'ripe'},'uncertain':False}) for _ in jobs]
class FakeDisease:
    def __init__(self, config): pass
    def infer_many(self,jobs): return [SimpleNamespace(attributes={'class_name':'unknown','uncertain':True}) for _ in jobs]
dispatcher_v2.CropClassifier=FakeClassifier
dispatcher_v2.TrtDisease=FakeDisease
runpy.run_path(str(root/'app'/'strawberry_worker.py'), run_name='__main__')
