"""Small adapters over existing inspectors/Ultralytics; per-model preprocessing stays local."""
from dataclasses import dataclass
from dataclasses import replace
import threading
import time
import numpy as np
from .contracts import InspectionRequest,result_for
from .adapters import configure_runtime
from .labels import build_class_mapping
from .observations import intersection


@dataclass
class Job:
    request:InspectionRequest
    observation:object
    model_id:str
    submitted_at:float


class InspectorAdapter:
    """Existing local/remote inspect(request), with no fictitious batch claim."""
    def __init__(self,inspector):self.inspector=inspector;self.model_id=getattr(inspector,'model_id','remote');self.counters={}
    def infer_many(self,jobs):
        results=[]
        for job in jobs:
            self.counters['calls']=self.counters.get('calls',0)+1
            self.counters['images']=self.counters.get('images',0)+1
            results.append(self.inspector.inspect(job.request))
        return results


class MockAttribute:
    def __init__(self,model_id='mock',kind='ripeness',fail=False,delay=0.,label='ripe'):
        self.model_id,self.kind,self.fail,self.delay,self.label=model_id,kind,fail,delay,label;self.counters={}
    def infer_many(self,jobs):
        if self.delay:time.sleep(self.delay)
        self.counters['calls']=self.counters.get('calls',0)+1
        self.counters['images']=self.counters.get('images',0)+len(jobs)
        return [result_for(j.request,self.model_id,status='failed',error='injected failure') if self.fail else
            result_for(j.request,self.model_id,attributes=({'ripeness':dict(label=self.label,confidence=.9)} if self.kind=='ripeness' else {'value':'observed','confidence':.9})) for j in jobs]


class DetectorRipeness:
    """Reuse immutable joint-detector output for the selected observation; no inference."""
    def __init__(self,model_id):self.model_id=model_id;self.counters={}
    def infer_many(self,jobs):
        self.counters['reused_observations']=self.counters.get('reused_observations',0)+len(jobs)
        return [result_for(j.request,self.model_id,attributes={
            'ripeness':dict(label=j.observation.detection_attributes['ripeness'],confidence=j.observation.confidence),
            'origin_model_id':j.observation.detection_attributes['model_id'],'reused_detector_result':True})
            if j.observation.detection_attributes.get('ripeness') else
            result_for(j.request,self.model_id,attributes={'uncertain':True,'reason':'detector has no maturity attribute'}) for j in jobs]


class RipenessROI:
    """Experimental use of a detection/ripeness YOLO on fruit crops, not a trained crop classifier."""
    def __init__(self,config):
        configure_runtime()
        from pathlib import Path
        from ultralytics import YOLO
        if not Path(config['weights']).is_file():raise FileNotFoundError(config['weights'])
        self.model=YOLO(config['weights']);self.mapping=build_class_mapping(self.model.names)
        self.config=config;self.model_id=config.get('model_id','ripeness-roi');self.counters={}

    def infer_many(self,jobs):
        start=time.monotonic()
        results=self.model.predict([j.request.image for j in jobs],imgsz=self.config.get('imgsz',640),
            device=self.config.get('device','cpu'),conf=.1,iou=.7,agnostic_nms=True,max_det=30,verbose=False)
        self.counters['yolo_calls']=self.counters.get('yolo_calls',0)+1
        self.counters['yolo_images']=self.counters.get('yolo_images',0)+len(jobs)
        if len(results)!=len(jobs):raise ValueError('ROI batch length mismatch')
        output=[]
        for j,r in zip(jobs,results):
            h,w=j.request.image.shape[:2];target=(0,0,w,h);choices=[];raw=[]
            for row in r.boxes.cpu().data.tolist():
                box=tuple(row[:4]);inter=intersection(box,target)
                iou=inter/max(w*h+(box[2]-box[0])*(box[3]-box[1])-inter,1e-9)
                value=dict(bbox=box,label=self.mapping[int(row[5])],confidence=float(row[4]),target_iou=iou)
                raw.append(value)
                if iou>=self.config.get('target_iou',.3):choices.append(value)
            choices.sort(key=lambda v:v['confidence']*v['target_iou'],reverse=True)
            attrs=dict(raw_detections=raw,experimental_roi_input=True,score_kind='YOLO detection confidence, not calibrated classification probability')
            if choices:
                attrs['ripeness']=dict(label=choices[0]['label'],confidence=choices[0]['confidence'])
                attrs['uncertain']=len(choices)>1 and choices[1]['label']!=choices[0]['label'] and abs(choices[0]['confidence']-choices[1]['confidence'])<.1
            else:attrs['uncertain']=True
            output.append(result_for(j.request,self.model_id,attributes=attrs,duration_ms=(time.monotonic()-start)*1000/len(jobs)))
        return output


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


class WholeFruitResNet:
    """Classify RGB fruit ROI directly; scores describe the selected crop only."""
    def __init__(self,config):
        from pathlib import Path
        from . import _team_resnet_helpers as fit
        self.config=config;self.model_id=config['model_id'];self.counters={};self.device=config.get('device','cpu')
        if not Path(config['resnet']).is_file():raise FileNotFoundError(config['resnet'])
        self.model,self.classes=fit.load_model(config['resnet'],self.device)
        if list(self.classes)!=['정상','잿빛곰팡이병','흰가루병']:raise ValueError('unexpected disease class ordering')
    def infer_many(self,jobs):
        import torch
        from . import _team_resnet_helpers as fit
        start=time.perf_counter();batch=np.stack([whole_fruit_tensor(j.request.image) for j in jobs])
        self.counters['resnet_calls']=self.counters.get('resnet_calls',0)+1;self.counters['resnet_images']=self.counters.get('resnet_images',0)+len(jobs)
        logits,_=fit.features(self.model,batch,self.device);probs=torch.softmax(torch.as_tensor(logits).float(),1).numpy();out=[]
        for j,p in zip(jobs,probs):
            i=int(p.argmax());conf=float(p[i]);uncertain=conf<float(self.config.get('min_confidence',.6))
            out.append(result_for(j.request,self.model_id,attributes={'whole_crop_classification':True,'class_name':self.classes[i],
                'confidence':conf,'probabilities':{name:float(v) for name,v in zip(self.classes,p)},'uncertain':uncertain,
                'scope':'selected RGB crop; not verified whole-fruit or lesion localization'},duration_ms=(time.perf_counter()-start)*1000/len(jobs)))
        return out


class DiseaseROI:
    """Experimental ROI path; original DiseaseAnalyzer and calculation artifacts remain unchanged.

    YOLO accepts a list of native-size crops. _judge consumes cached YOLO results;
    its unchanged crop/normalization/100/150px rules still run in ROI ORIGINAL pixels.
    ResNet remains candidate-batched within each ROI. No cross-ROI ResNet batching claim.
    """
    def __init__(self,config):
        from .disease import DiseaseAnalyzer
        sizes=config.get('sizes',[640])
        if len(sizes) not in (1,2) or any(int(v)<=0 for v in sizes):raise ValueError('sizes must contain one or two positive dimensions')
        c={**config,'rules':{**config.get('rules',{}),'imgsz':sizes[0],'imgsz2':sizes[1] if len(sizes)>1 else 0}}
        self.engine=DiseaseAnalyzer(c);self.model_id=config.get('model_id','disease-roi-experimental')
        self.config=config;self.sizes=sizes;self.counters={};self.lock=threading.Lock()
        self.engine.model_id=self.model_id
        feature=self.engine.namespace['features']
        def counted(model,batch,device):
            self.counters['resnet_calls']=self.counters.get('resnet_calls',0)+1
            self.counters['resnet_images']=self.counters.get('resnet_images',0)+len(batch)
            return feature(model,batch,device)
        self.engine.namespace['features']=counted

    def infer_many(self,jobs):
        invalid=[j for j in jobs if tuple(j.request.transform[:2])!=(1.,1.)]
        if invalid:
            ids={j.request.request_id for j in invalid};valid=[j for j in jobs if j.request.request_id not in ids]
            mapped={r.request_id:r for r in self.infer_many(valid)} if valid else {}
            return [mapped[j.request.request_id] if j.request.request_id in mapped else
                result_for(j.request,self.model_id,status='failed',error='native ROI pixels required: resize would change 100/150px rules') for j in jobs]
        start=time.monotonic()
        with self.lock:
            images=[j.request.image for j in jobs];cache={}
            for size in self.sizes:
                cache[size]=self.engine.yolo.predict(images,imgsz=size,conf=self.engine.namespace['args'].conf,
                    device=self.config.get('device','cpu'),max_det=self.config.get('max_candidates_per_roi',16),verbose=False)
                if len(cache[size])!=len(jobs):raise ValueError('disease YOLO batch length mismatch')
                self.counters['yolo_calls']=self.counters.get('yolo_calls',0)+1
                self.counters['yolo_images']=self.counters.get('yolo_images',0)+len(jobs)
            indices={id(im):i for i,im in enumerate(images)}
            class CachedYOLO:
                def predict(self,frame,imgsz,**unused):return [cache[imgsz][indices[id(frame)]]]
            original=self.engine.namespace['YM'];self.engine.namespace['YM']=CachedYOLO();output=[]
            try:
                for j in jobs:
                    # Call original full-frame interface on an identity-only view of this ROI.
                    # The explicit adapter, not the baseline ROI guard, owns the coordinate conversion.
                    local=replace(j.request,track_id=None,transform=(1.,1.,0.,0.))
                    r=self.engine.inspect(local);sx,sy,tx,ty=j.request.transform;converted=[]
                    for candidate in r.candidates:
                        box=candidate['bbox'];globalbox=[box[0]*sx+tx,box[1]*sy+ty,box[2]*sx+tx,box[3]*sy+ty]
                        converted.append({**candidate,'roi_bbox':list(box),'bbox':globalbox,'box':globalbox,
                            'native_pixel_long_side':max(box[2]-box[0],box[3]-box[1])})
                    output.append(replace(r,track_id=j.request.track_id,candidates=converted,
                        attributes={**r.attributes,'experimental_roi_input':True,'sizes':self.sizes,
                            'pixel_rule_scope':'native input ROI pixels; no resize before original _judge',
                            'roi_boundary_context_changed':True,'max_candidates_per_roi_per_scale':self.config.get('max_candidates_per_roi',16)}))
            finally:self.engine.namespace['YM']=original
        elapsed=(time.monotonic()-start)*1000
        return [replace(r,attributes={**r.attributes,'batch_total_ms':elapsed,'batch_images':len(jobs)}) for r in output]


def build_object_model(config):
    kind=config['type']
    if kind=='disease_frame':
        from .disease import DiseaseAnalyzer
        model=DiseaseAnalyzer(config);model.model_id=config['model_id'];adapter=InspectorAdapter(model)
        feature=model.namespace['features']
        def counted(model,batch,device):
            adapter.counters['resnet_calls']=adapter.counters.get('resnet_calls',0)+1
            adapter.counters['resnet_images']=adapter.counters.get('resnet_images',0)+len(batch)
            return feature(model,batch,device)
        model.namespace['features']=counted
        return adapter
    if kind=='detector_ripeness':return DetectorRipeness(config['model_id'])
    if kind=='mock':return MockAttribute(config['model_id'],config.get('kind','ripeness'),config.get('fail',False),config.get('delay',0.),config.get('label','ripe'))
    if kind=='ripeness_roi':return RipenessROI(config)
    if kind=='crop_classifier':return CropClassifier(config)
    if kind=='whole_fruit_resnet':return WholeFruitResNet(config)
    if kind=='disease_roi':return DiseaseROI(config)
    if kind=='remote':
        from .remote import RemoteInspector
        adapter=InspectorAdapter(RemoteInspector(config['endpoint'],config.get('timeout',3)))
        adapter.model_id=config['model_id'];return adapter
    raise ValueError('Unsupported object inspector; add a small adapter for '+kind)
