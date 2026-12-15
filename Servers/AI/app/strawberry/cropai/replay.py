"""Recover detection links for archived tracks using SciPy one-to-one assignment, never GT."""
import numpy as np
from scipy.optimize import linear_sum_assignment
from .adapters import deduplicate
from .contracts import Detection,TrackedObject
from .observations import intersection


def replay_frame(raw,tracked):
    if raw['frame_id']!=tracked['frame_id']:raise ValueError('cache frame mismatch')
    ds=deduplicate([Detection(**{**d,'bbox':tuple(d['bbox'])}) for d in raw['detections']],'class_agnostic',.7)
    objects=tracked['objects'];scores=np.zeros((len(objects),len(ds)))
    for i,t in enumerate(objects):
        a=t['bbox']
        for j,d in enumerate(ds):
            b=d.bbox;inter=intersection(a,b)
            scores[i,j]=inter/max((a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-inter,1e-9)
    rows,cols=linear_sum_assignment(-(1000*(scores>=.3)+scores))
    tracks=[TrackedObject(str(objects[i]['id']),raw['frame_id'],tuple(objects[i]['bbox']),ds[j].detection_id) for i,j in zip(rows,cols) if scores[i,j]>=.3]
    return ds,tracks,len(objects)-len(tracks)
