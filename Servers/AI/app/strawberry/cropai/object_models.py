"""Small adapters over existing inspectors/Ultralytics; per-model preprocessing stays local."""
from dataclasses import dataclass
from .contracts import InspectionRequest, result_for
from .adapters import configure_runtime
from .labels import build_class_mapping


@dataclass
class Job:
    request:InspectionRequest
    observation:object
    model_id:str
    submitted_at:float


class CropClassifier:
    """Ultralytics classification weights, separate from experimental detector-on-ROI reuse."""
    def __init__(self,config):
        from pathlib import Path
        configure_runtime()
        from ultralytics import YOLO
        if not Path(config['weights']).is_file():raise FileNotFoundError(config['weights'])
        self.model=YOLO(config['weights'])
        if self.model.task!='classify':raise ValueError('crop_classifier requires classification weights')
        self.model_id=config['model_id'];self.config=config;self.counters={}
        self.mapping=build_class_mapping(self.model.names) if config.get('kind')=='ripeness' else None

    def infer_many(self,jobs):
        results=self.model.predict([j.request.image for j in jobs],imgsz=self.config.get('imgsz',224),
            device=self.config.get('device','cpu'),verbose=False)
        if len(results)!=len(jobs):raise ValueError('classification batch length mismatch')
        self.counters['classifier_calls']=self.counters.get('classifier_calls',0)+1
        self.counters['classifier_images']=self.counters.get('classifier_images',0)+len(jobs)
        outputs=[]
        for j,r in zip(jobs,results):
            cid=int(r.probs.top1);confidence=float(r.probs.top1conf)
            value=dict(label=self.mapping[cid] if self.mapping else self.model.names[cid],confidence=confidence)
            attrs={'ripeness':value} if self.mapping else value
            attrs.update(uncertain=confidence<self.config.get('min_confidence',.6),
                probabilities=r.probs.data.cpu().tolist())
            outputs.append(result_for(j.request,self.model_id,attributes=attrs))
        return outputs


def whole_fruit_tensor(image):
    """Reuse the previous whole-fruit mean-colour padding and original team preprocessing."""
    import cv2
    from . import _team_resnet_helpers as fit
    h,w=image.shape[:2];side=max(h,w);top=(side-h)//2;left=(side-w)//2
    padded=cv2.copyMakeBorder(image,top,side-h-top,left,side-w-left,cv2.BORDER_CONSTANT,value=(104,116,124))
    return fit.to_tensor(padded)
