"""Run the extracted unchanged calculation functions; never import the server.

The extraction artifact carries its origin hash. Only model/config bindings change.
"""
import ast
import hashlib
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import time
import threading
import numpy as np
from .adapters import configure_runtime
from .contracts import result_for

DEFAULTS = dict(imgsz=1280, imgsz2=640, conf=.25, thr=.5, v2_min_px=150,
                small_conf=.5, small_nmax=.9, suspect_conf=.4, suspect_nmax=.9,
                suspect_thr=.4, type_min_px=100, type_conf=.8)

def extracted_functions():
    path = Path(__file__).with_name('_team_disease_calculation.py')
    source = path.read_text()
    tree = ast.parse(source)
    selected = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name in ('crop_box', '_judge')]
    if len(selected) != 2:
        raise RuntimeError('upstream extraction boundary changed')
    version=next(ast.literal_eval(n.value) for n in tree.body if isinstance(n,ast.Assign)
                 and any(isinstance(t,ast.Name) and t.id=='UPSTREAM_SHA256' for t in n.targets))
    return compile(ast.Module(body=selected, type_ignores=[]), str(path), 'exec'), version

class DiseaseAnalyzer:
    model_id = 'team-disease-v5-resnet-v5'
    def __init__(self, config=None):
        configure_runtime()
        import torch
        from ultralytics import YOLO
        config = config or {}
        from . import _team_resnet_helpers as fit
        self.device = config.get('device', 'cpu')
        if self.device not in ('cpu','cuda'):
            raise ValueError('Original disease calculation supports cpu or cuda (GPU 0) only')
        if not config.get('weights') or not config.get('resnet'):
            raise ValueError('DiseaseAnalyzer requires explicit weights and resnet paths')
        yolo = Path(config['weights'])
        resnet = Path(config['resnet'])
        if not yolo.is_file() or not resnet.is_file():
            raise FileNotFoundError('local disease weights required')
        if yolo.suffix.lower()!='.pt':
            raise ValueError('Host disease adapter accepts .pt only; prevent backend dependency auto-install')
        self.yolo = YOLO(str(yolo)); self.resnet, classes = fit.load_model(resnet, self.device)
        self._lock=threading.Lock();self._captured={}
        def capture_features(model,batch,dev):
            values=fit.features(model,batch,dev)
            self._captured[id(model)]=values[0]
            return values
        settings = dict(DEFAULTS); settings.update(config.get('rules', {}))
        self.namespace = dict(np=np, torch=torch, args=SimpleNamespace(**settings), DEV=self.device,
                              YM=self.yolo, V2=self.resnet, CLASSES=classes,
                              V2B=None, TM=None, features=capture_features, to_tensor=fit.to_tensor,
                              YOLO2CLS={0:'잿빛곰팡이병', 1:'흰가루병'})
        # Preserve optional ensembles, validating their class ordering explicitly.
        for key, target in [('v2b','V2B'), ('type_model','TM')]:
            if config.get(key):
                model, names = fit.load_model(config[key], self.device)
                expected = classes if key == 'v2b' else ['잿빛곰팡이병','흰가루병']
                if list(names) != list(expected): raise ValueError('incompatible class order '+key)
                self.namespace[target] = model
        code, self.source_hash = extracted_functions()
        self.resnet_source_hash=fit.UPSTREAM_SHA256
        exec(code, self.namespace)

    def infer(self, frame):
        return self._compute(frame)[0]

    def _compute(self,frame):
        import torch
        with self._lock:
            self._captured.clear();raw=self.namespace['_judge'](frame)
            probabilities=None
            if raw:
                probabilities=torch.softmax(torch.as_tensor(self._captured[id(self.resnet)]).float(),1).numpy()
                other=self.namespace['V2B']
                if other is not None:
                    probabilities=(probabilities+torch.softmax(torch.as_tensor(self._captured[id(other)]).float(),1).numpy())/2
            return raw,probabilities

    def inspect(self, request):
        started = time.perf_counter()
        # Original pixel thresholds are preserved; no ROI-mode reinterpretation.
        if request.track_id is not None or request.transform != (1.,1.,0.,0.):
            return result_for(request, self.model_id, status='failed',
                              error='Existing disease model requires full-frame input; ROI input distribution unvalidated')
        try:
            raw,probabilities = self._compute(request.image)
            candidates = []
            for i, d in enumerate(raw):
                candidates.append(dict(d, candidate_id=i, bbox=d['box'],
                    decision='disease' if d['cls'] != '정상' else 'suspect' if d.get('suspect') else 'rejected',
                    resnet_class=self.namespace['CLASSES'][int(probabilities[i].argmax())],
                    resnet_probabilities_full_precision={c:float(p) for c,p in zip(self.namespace['CLASSES'],probabilities[i])},
                    decision_score_source='resnet' if d['v2_used'] else 'yolo'))
            return result_for(request, self.model_id, candidates, duration_ms=(time.perf_counter()-started)*1000)
        except Exception as exc:
            return result_for(request, self.model_id, status='failed', error=str(exc),
                              duration_ms=(time.perf_counter()-started)*1000)

class MockInspector:
    model_id = 'mock-inspection'
    def __init__(self, fail=False): self.fail = fail
    def inspect(self, request):
        if self.fail: return result_for(request, self.model_id, status='failed', error='injected failure')
        if request.kind=='ripeness':
            return result_for(request,self.model_id,attributes={'ripeness':{'label':'ripe','confidence':.8}})
        sx,sy,tx,ty = request.transform
        return result_for(request, self.model_id, [dict(candidate_id=0,
            bbox=[tx+15*sx,ty+15*sy,tx+20*sx,ty+20*sy], decision='suspect',
            cls='정상', suspect='mock-disease', yolo_conf=.7, probs={'normal':.3,'mock-disease':.7})])
