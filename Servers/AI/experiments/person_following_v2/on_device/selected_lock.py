"""Explicit offline operator fixture; sticky loss requires a new selection."""
import math


def iou(a,b):
    overlap = max(0,min(a[2],b[2])-max(a[0],b[0]))*max(0,min(a[3],b[3])-max(a[1],b[1]))
    return overlap/((a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-overlap+1e-12)


class SelectedLock:
    def __init__(self, bbox, target_id, generation):
        if any(type(v) is not int or v < 0 for v in (target_id,generation)):
            raise ValueError('explicit integer identity required')
        if len(bbox)!=4 or not all(math.isfinite(v) and 0<=v<=1 for v in bbox) or bbox[0]>=bbox[2] or bbox[1]>=bbox[3]:
            raise ValueError('explicit normalized selection required')
        self.box, self.target_id, self.generation = list(bbox), target_id, generation
        self.lost = False
        self.stop_reason = None

    def associate(self, detections):
        if self.lost:
            return None
        for detection in detections:
            b = detection.get('bbox_xyxy')
            c = detection.get('confidence')
            if (not isinstance(b,(list,tuple)) or len(b)!=4 or
                not all(type(v) in (int,float) and math.isfinite(v) for v in b) or
                not all(0 < v < 1 for v in b) or b[0]>=b[2] or b[1]>=b[3] or
                type(c) not in (int,float) or not math.isfinite(c) or not 0<=c<=1):
                self.lost = True
                self.stop_reason = 'invalid_or_clipped_box'
                return None
        # Every plausible overlap competes, irrespective of confidence.
        candidates = [d for d in detections if iou(self.box,d['bbox_xyxy']) >= .3]
        if len(candidates)!=1 or iou(self.box,candidates[0]['bbox_xyxy']) < .5:
            self.lost = True
            self.stop_reason = 'ambiguous_or_lost'
            return None
        chosen = candidates[0]
        self.box = list(chosen['bbox_xyxy'])
        return chosen
