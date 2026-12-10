"""Direct CPU NCNN candidate; measured YOLO26n export is raw 84x2100.

No Torch/Ultralytics, downloads, installation, target selection or camera opening.
Export metadata/blob names and output contract must be verified before real use.
"""
from pathlib import Path
import numpy as np


def preprocess(frame, size=320):
    import cv2
    if not isinstance(frame, np.ndarray) or frame.dtype != np.uint8 or frame.ndim != 3 or frame.shape[2] != 3:
        raise ValueError('uint8 HWC BGR image required')
    h, w = frame.shape[:2]
    if min(h, w) <= 0 or size != 320:
        raise ValueError('nonempty frame and fixed 320 input required')
    scale = min(size/w, size/h)
    rw, rh = max(1, round(w*scale)), max(1, round(h*scale))
    left, top = (size-rw)//2, (size-rh)//2
    resized = cv2.resize(frame, (rw, rh), interpolation=cv2.INTER_LINEAR)
    canvas = np.full((size, size, 3), 114, dtype=np.uint8)
    canvas[top:top+rh, left:left+rw] = resized
    tensor = np.ascontiguousarray(canvas[:, :, ::-1].transpose(2, 0, 1), dtype=np.float32)/255.
    # Exact rounded resize ratios, not inferred sensor geometry.
    return tensor, (w, h, rw/w, rh/h, left, top)


def decode_end2end(output, geometry, confidence=0.25):
    """Nx6 = x1,y1,x2,y2,score,class, pixel coords in the 320 letterbox.

    Model already performs end-to-end selection; no extra NMS. Raw-head formats
    are deliberately rejected. Returned boxes are normalized original-frame xyxy.
    """
    if not 0 <= confidence <= 1 or not np.isfinite(confidence):
        raise ValueError('confidence bound')
    rows = np.asarray(output)
    if rows.ndim != 2 or rows.shape[1] != 6 or rows.dtype.kind not in 'fi' or not np.isfinite(rows).all():
        raise ValueError('verified finite Nx6 output required')
    w, h, sx, sy, left, top = geometry
    if not all(np.isfinite(v) for v in geometry) or min(w, h, sx, sy) <= 0:
        raise ValueError('geometry')
    results = []
    for x1, y1, x2, y2, score, cls in rows:
        if not 0 <= score <= 1 or cls < 0 or int(cls) != cls:
            raise ValueError('score/class')
        if cls != 0 or score < confidence:
            continue
        if x2 <= x1 or y2 <= y1:
            continue
        box = [float(np.clip((x1-left)/sx/w, 0, 1)),
               float(np.clip((y1-top)/sy/h, 0, 1)),
               float(np.clip((x2-left)/sx/w, 0, 1)),
               float(np.clip((y2-top)/sy/h, 0, 1))]
        if box[2] > box[0] and box[3] > box[1]:
            results.append(dict(bbox_xyxy=box, confidence=float(score), class_id=0))
    return results


class DirectNCNN:
    def __init__(self, param, weights, input_name, output_name, *, verified_raw=False, threads=1):
        if not verified_raw:
            raise ValueError('export output contract must first be verified')
        if not Path(param).is_file() or not Path(weights).is_file():
            raise ValueError('explicit local model files required')
        if type(threads) is not int or threads < 1 or threads > 4:
            raise ValueError('bounded CPU threads required')
        import ncnn
        self.ncnn = ncnn
        self.net = ncnn.Net()
        self.net.opt.use_vulkan_compute = False
        self.net.opt.use_fp16_packed = False
        self.net.opt.use_fp16_storage = False
        self.net.opt.use_fp16_arithmetic = False
        self.net.opt.num_threads = threads
        if self.net.load_param(str(param)) != 0 or self.net.load_model(str(weights)) != 0:
            raise RuntimeError('NCNN model load failed')
        if input_name not in self.net.input_names() or output_name not in self.net.output_names():
            raise ValueError('explicit verified blob names required')
        self.input_name, self.output_name = input_name, output_name

    def detect(self, frame, confidence=0.25):
        tensor, geometry = preprocess(frame)
        with self.net.create_extractor() as extractor:
            if extractor.input(self.input_name, self.ncnn.Mat(tensor)) != 0:
                raise RuntimeError('NCNN input failed')
            code, output = extractor.extract(self.output_name)
            if code != 0:
                raise RuntimeError('NCNN extraction failed')
            return decode_yolo26_raw(np.array(output, copy=True), geometry, confidence)


def decode_yolo26_raw(output, geometry, confidence=0.25, iou_threshold=0.7):
    """Measured export contract: 84x2100 xywh pixels + 80 class probabilities."""
    raw = np.asarray(output)
    if raw.shape != (84, 2100) or raw.dtype.kind not in 'fi' or not np.isfinite(raw).all():
        raise ValueError('verified 84x2100 raw output required')
    if not 0 <= confidence <= 1 or not 0 <= iou_threshold <= 1:
        raise ValueError('threshold')
    scores = raw[4:]
    if np.any(scores < 0) or np.any(scores > 1):
        raise ValueError('class probability')
    cls = scores.argmax(axis=0)
    select = (cls == 0) & (scores[0] >= confidence) & (raw[2] > 0) & (raw[3] > 0)
    xywh = raw[:4, select].T
    boxes = np.column_stack((xywh[:, :2]-xywh[:, 2:]/2, xywh[:, :2]+xywh[:, 2:]/2))
    values = scores[0, select]
    order = np.argsort(-values, kind='stable')
    keep = []
    while len(order) and len(keep) < 300:
        best = order[0]
        keep.append(best)
        rest = order[1:]
        lt = np.maximum(boxes[best, :2], boxes[rest, :2])
        rb = np.minimum(boxes[best, 2:], boxes[rest, 2:])
        inter = np.maximum(rb-lt, 0).prod(axis=1)
        areas = (boxes[:, 2:]-boxes[:, :2]).prod(axis=1)
        overlap = inter/(areas[best]+areas[rest]-inter+1e-9)
        order = rest[overlap <= iou_threshold]
    rows = np.column_stack((boxes[keep], values[keep], np.zeros(len(keep))))
    return decode_end2end(rows, geometry, confidence)
