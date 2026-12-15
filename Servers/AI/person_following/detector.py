"""Reuse the measured native DEIMv2 adapter and its local checkpoint."""
import os
import sys
from time import perf_counter

from .settings import ROOT


class Detector:
    def __init__(self, config, device):
        os.environ["HF_HUB_OFFLINE"]="1"
        directory=str(ROOT/"experiments/detection")
        if directory not in sys.path:
            sys.path.insert(0,directory)
        from evaluate_deimv2 import DEIMv2Adapter
        self.model=DEIMv2Adapter(config["name"])
        self.options=dict(imgsz=config["imgsz"],conf=config["confidence"],classes=[0],device=device)

    def frame(self,image, *, confidence=None):
        from io_data import valid_detections
        start=perf_counter()
        options = self.options if confidence is None else dict(self.options, conf=confidence)
        result=self.model.predict(image,**options)[0]
        raw=[dict(bbox=b,confidence=c) for b,c in zip(result.boxes.xyxy.tolist(),result.boxes.conf.tolist())]
        detections=valid_detections(raw,image.shape)
        return detections,{"detection_ms":(perf_counter()-start)*1000,
                           "detector_forward_ms":result.speed["inference"]}
