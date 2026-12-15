"""Library-backed model/tracker adapters without another project's src imports."""
import os
import tempfile
from pathlib import Path
import numpy as np
from .contracts import Detection, TrackedObject

def configure_runtime():
    """Process-local settings only; never edit user shell/profile or install packages."""
    lab=Path(__file__).resolve().parents[1]
    cache=lab/'results/runtime_config' if os.access(lab,os.W_OK) else Path(tempfile.gettempdir())/'cropai-cache'
    os.environ['YOLO_AUTOINSTALL']='false'
    os.environ.setdefault('YOLO_CONFIG_DIR',str(cache))
    os.environ.setdefault('MPLCONFIGDIR',str(cache/'matplotlib'))

class FruitDetector:
    def __init__(self, config):
        configure_runtime()
        from ultralytics import YOLO
        from .labels import build_class_mapping
        self.config = config
        weights = Path(config['weights'])
        if not weights.is_file():
            raise FileNotFoundError(weights)  # Never implicit download.
        if weights.suffix.lower()!='.pt':
            raise ValueError('Host adapter accepts .pt only; run other backends in an isolated container adapter')
        self.model = YOLO(str(weights))
        self.model_id = config.get('model_id', weights.stem)
        explicit = config.get('class_mapping')
        self.mapping = ({int(k): v for k, v in explicit.items()} if explicit is not None
                        else build_class_mapping(self.model.names))
        if set(self.mapping)!=set(self.model.names):
            raise ValueError('class_mapping must cover exactly the model class IDs')
        if any(v not in (None,'unripe','semiripe','ripe') for v in self.mapping.values()):
            raise ValueError('class_mapping values must be unripe/semiripe/ripe or null')
        self.last_inference={}

    def infer(self, packet):
        kwargs = dict(conf=self.config.get('confidence', .1), imgsz=self.config.get('imgsz', 640),
                      device=self.config.get('device', 'cpu'), verbose=False,
                      iou=self.config.get('iou', .7), agnostic_nms=self.config.get('agnostic_nms', False))
        # Do not pass newer API flags to 8.4.190. Optional overrides are version-specific.
        kwargs.update(self.config.get('predict_args', {}))
        result = self.model.predict(packet.image, **kwargs)[0]
        head=self.model.model.model[-1] if hasattr(self.model,'model') else None
        self.last_inference=dict(model_id=self.model_id,head_type=type(head).__name__,
            head_end2end=getattr(head,'end2end',None),predict_options=kwargs,
            note='Reported head metadata/options; does not prove a specific internal NMS path')
        detections = []
        for i, row in enumerate(result.boxes.cpu().data.tolist()):
            cid = int(row[5]); label = str(self.model.names[cid])
            if cid not in self.mapping:
                raise ValueError(f'unmapped detector class {cid}={label}; explicit mapping required')
            ripe = self.mapping.get(cid)
            attrs = {'original_class_id':cid}
            if ripe is not None:attrs['ripeness']=ripe
            mask=None
            if self.config.get('include_masks',False) and getattr(result,'masks',None) is not None:
                import cv2
                mask=np.zeros(packet.image.shape[:2],np.uint8)
                cv2.fillPoly(mask,[np.rint(result.masks.xy[i]).astype(np.int32)],1)
                mask=mask.astype(bool)
            detections.append(Detection(i, tuple(row[:4]), 'strawberry', label,
                                        float(row[4]), self.model_id, attrs,mask))
        return detections

class MockDetector:
    model_id = 'mock-fruit'
    def infer(self, packet):
        x = 10. + packet.frame_id % 20
        return [Detection(0, (x, 10., x+30., 50.), 'strawberry', 'ripe', .9,
                          self.model_id, {'ripeness': 'ripe'})]

class Tracker:
    """The sole fruit ID owner. Reuse existing one-class tracker backends."""
    def __init__(self, kind='botsort', config=None):
        if kind not in ('mock','bytetrack','botsort','tracktrack'):
            raise ValueError('Unsupported Python tracker: '+kind+'; NvDCF is a separate experiment')
        self.kind, self.config = kind, config
        self.reset()

    def reset(self):
        self.backend = None

    def update(self, packet, detections):
        if self.kind == 'mock':
            return [TrackedObject(str(d.detection_id+1), packet.frame_id, d.bbox, d.detection_id)
                    for d in detections]
        configure_runtime()
        if self.backend is None:
            if self.kind not in ('bytetrack','botsort','tracktrack'):
                raise ValueError('Unsupported Python tracker: '+self.kind+'; NvDCF uses the container experiment')
            import yaml
            from types import SimpleNamespace
            from ultralytics.trackers.byte_tracker import BYTETracker
            from ultralytics.trackers.bot_sort import BOTSORT
            path=Path(self.config) if self.config else Path(__file__).resolve().parent/'tracker_configs'/(self.kind+'.yaml')
            settings=yaml.safe_load(path.read_text())
            if settings.get('with_reid',False):
                raise ValueError('ReID requires an explicitly validated feature/model adapter; no implicit download')
            backend={'bytetrack':BYTETracker,'botsort':BOTSORT}
            if self.kind=='tracktrack':
                from ultralytics.trackers.track_tracker import TRACKTRACK
                backend['tracktrack']=TRACKTRACK
            self.backend=backend[self.kind](SimpleNamespace(**settings))
        from ultralytics.engine.results import Boxes
        rows=np.array([(*d.bbox,d.confidence,0) for d in detections],np.float32).reshape(-1,6)
        # Original classes remain in Detection. Only the association class is zero.
        rows = self.backend.update(Boxes(rows,packet.image.shape[:2]), packet.image)
        output = []
        for row in rows:
            idx = int(row[7])
            if not 0 <= idx < len(detections):
                raise RuntimeError('tracker returned an unmatched/predicted row; explicit adapter support required')
            output.append(TrackedObject(str(int(row[4])), packet.frame_id, tuple(map(float, row[:4])),
                                        detections[idx].detection_id))
        return output

def deduplicate(detections, mode='none', iou=.7):
    if not 0<=iou<=1:
        raise ValueError('NMS iou must lie in [0,1]')
    if mode in ('none', 'model') or not detections:
        return detections
    if mode not in ('class_agnostic', 'class_aware'):
        raise ValueError('unknown NMS policy '+mode)
    import cv2
    groups = {}
    for index, d in enumerate(detections):
        groups.setdefault(d.original_class if mode == 'class_aware' else '*', []).append(index)
    kept = []
    for indices in groups.values():
        boxes = [[detections[i].bbox[0],detections[i].bbox[1],
                  detections[i].bbox[2]-detections[i].bbox[0],detections[i].bbox[3]-detections[i].bbox[1]] for i in indices]
        keep = cv2.dnn.NMSBoxes(boxes, [detections[i].confidence for i in indices], 0., iou)
        kept.extend(indices[int(i)] for i in np.asarray(keep).reshape(-1))
    return [detections[i] for i in sorted(kept)]
