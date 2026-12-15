"""Bounded CPU observations. No video frame or GPU tensor is retained."""
from dataclasses import dataclass,field
import hashlib
import math
import uuid
import cv2
import numpy as np


def intersection(a,b):
    return max(0.,min(a[2],b[2])-max(a[0],b[0]))*max(0.,min(a[3],b[3])-max(a[1],b[1]))


def containment(lesion, fruit):
    x1, y1, x2, y2 = lesion
    a, b, c, d = fruit
    overlap = max(0, min(x2, c) - max(x1, a)) * max(0, min(y2, d) - max(y1, b))
    return overlap / max((x2 - x1) * (y2 - y1), 1e-9)


@dataclass
class Observation:
    observation_id:str
    object_id:str
    session_id:str
    track_id:str
    frame_id:int
    observed_at:float
    source_id:str
    bbox:tuple
    origin:tuple
    original_size:tuple
    confidence:float
    image:object=field(repr=False)
    mask:object=field(default=None,repr=False)
    neighbors:list=field(default_factory=list)
    quality:dict=field(default_factory=dict)
    thumb:object=field(default=None,repr=False)
    pins:int=0
    retained:bool=True
    capture_monotonic:float=0.
    detection_attributes:dict=field(default_factory=dict)
    frame_metadata:dict=field(default_factory=dict)

    @property
    def nbytes(self):return self.image.nbytes+(self.mask.nbytes if self.mask is not None else 0)+self.thumb.nbytes

    def metadata(self):
        return dict(observation_id=self.observation_id,object_id=self.object_id,source_id=self.source_id,
            session_id=self.session_id,track_id=self.track_id,frame_id=self.frame_id,observed_at=self.observed_at,
            bbox=self.bbox,crop_origin=self.origin,crop_size=(self.image.shape[1],self.image.shape[0]),
            original_size=self.original_size,confidence=self.confidence,quality=self.quality,
            mask_available=self.mask is not None,capture_monotonic=self.capture_monotonic,
            timestamp_note='observed_at is caller/source time; capture_monotonic is software capture clock',
            detection_attributes=self.detection_attributes, frame_metadata=self.frame_metadata,
            input_sha256=hashlib.sha256(self.image.tobytes()).hexdigest())


def capture(packet,track,detection,object_id,timestamp,neighbors,settings):
    if not track.observed or detection is None:return None
    w,h=packet.image_size;x1,y1,x2,y2=track.bbox
    margin=float(settings.get('crop_margin',0.))
    if not 0. <= margin <= 1.:raise ValueError('crop_margin must be between 0 and 1')
    dx,dy=(x2-x1)*margin,(y2-y1)*margin
    a,b=max(0,int(math.floor(x1-dx))),max(0,int(math.floor(y1-dy)))
    c,d=min(w,int(math.ceil(x2+dx))),min(h,int(math.ceil(y2+dy)))
    if c<=a or d<=b or (c-a)*(d-b)*4>settings.get('max_crop_bytes',8*1024**2):return None
    image=packet.image[b:d,a:c].copy();mask=None
    if detection.mask is not None:
        raw=np.asarray(detection.mask)
        if raw.shape!=(h,w):raise ValueError('Detection.mask must be original-frame HxW')
        mask=raw[b:d,a:c].astype(bool,copy=True)
    gray=cv2.cvtColor(image,cv2.COLOR_BGR2GRAY);pixels=gray[mask] if mask is not None and mask.any() else gray.ravel()
    sharp=float(cv2.Laplacian(gray,cv2.CV_64F).var())
    dark=float(np.mean(pixels<15));bright=float(np.mean(pixels>245))
    area=max((x2-x1+2*dx)*(y2-y1+2*dy),1e-9);clipped=max(0.,1.-(c-a)*(d-b)/area)
    boundary=x1-dx<=1 or y1-dy<=1 or x2+dx>=w-1 or y2+dy>=h-1
    overlap=max([intersection((a,b,c,d),box)/max((c-a)*(d-b),1) for box in neighbors] or [0.])
    reasons=[]
    if min(image.shape[:2])<settings.get('min_size',18):reasons.append('too_small')
    if sharp<settings.get('min_sharpness',15.):reasons.append('blur')
    if dark>settings.get('max_dark_fraction',.65):reasons.append('underexposed')
    if bright>settings.get('max_bright_fraction',.65):reasons.append('overexposed')
    if boundary and settings.get('reject_boundary',True):reasons.append('boundary')
    if overlap>settings.get('max_neighbor_overlap',.35):reasons.append('neighbor_overlap')
    if mask is not None and float(mask.mean())<.15:reasons.append('insufficient_mask_area')
    score=(.25*min(1.,min(image.shape[:2])/96)+.25*min(1.,math.log1p(sharp)/math.log(1001))
        +.2*max(0.,1-dark-bright)+.2*detection.confidence+.1*(1-overlap))
    score*=.5 if boundary else 1.
    quality=dict(score=float(score),sharpness=sharp,min_size=min(image.shape[:2]),dark_fraction=dark,
        bright_fraction=bright,boundary=boundary,clipped_fraction=clipped,neighbor_overlap=overlap,
        eligible=not reasons,reasons=reasons,occlusion_scope='neighbor bbox overlap only; leaf occlusion unknown',
        crop_margin=margin,surface_scope='instance_mask' if mask is not None else 'bbox_approximation_not_surface_proof')
    return Observation(uuid.uuid4().hex,object_id,packet.session_id,track.track_id,packet.frame_id,float(timestamp),
        packet.source_id,tuple(track.bbox),(a,b),(w,h),detection.confidence,image,mask,list(neighbors),quality,
        cv2.resize(gray,(24,24)),capture_monotonic=packet.capture_timestamp,
        detection_attributes={**detection.attributes,'model_id':detection.model_id,'original_class':detection.original_class},
        frame_metadata=dict(packet.metadata))


class ObservationPool:
    def __init__(self,top_k=3,max_bytes=64*1024**2,min_gap_frames=5,min_difference=.025):
        if top_k<1 or max_bytes<1:raise ValueError('Invalid observation limits')
        self.top_k,self.max_bytes,self.min_gap,self.min_difference=top_k,max_bytes,min_gap_frames,min_difference
        self.entries={};self.peak_bytes=0;self.drops={}

    @property
    def bytes(self):return sum(o.nbytes for o in self.entries.values())

    def for_object(self,uid):return [o for o in self.entries.values() if o.object_id==uid and o.retained]

    def drop(self,reason):self.drops[reason]=self.drops.get(reason,0)+1

    def release(self,oid):
        obj=self.entries.get(oid)
        if obj and not obj.retained and obj.pins==0:del self.entries[oid]

    def unpin(self,oid):
        if oid in self.entries:
            self.entries[oid].pins-=1;assert self.entries[oid].pins>=0;self.release(oid)

    def add(self,obs,periodic=False):
        old=self.for_object(obs.object_id)
        similar=[o for o in old if abs(o.frame_id-obs.frame_id)<self.min_gap or
            np.abs(o.thumb.astype(float)-obs.thumb).mean()/255.<self.min_difference]
        victims=[]
        if similar:
            best=max(similar,key=lambda o:o.quality['score'])
            if not periodic and obs.quality['score']<=best.quality['score']:
                self.drop('redundant');return None
            victims=similar
        elif len(old)>=self.top_k:
            worst=min(old,key=lambda o:o.quality['score'])
            if not periodic and obs.quality['score']<=worst.quality['score']:
                self.drop('topk');return None
            victims=[worst]
        recoverable=sum(o.nbytes for o in victims if o.pins==0)
        if self.bytes-recoverable+obs.nbytes>self.max_bytes:
            self.drop('memory_limit');return None
        for o in victims:o.retained=False;self.release(o.observation_id)
        self.entries[obs.observation_id]=obs;self.peak_bytes=max(self.peak_bytes,self.bytes)
        assert self.bytes<=self.max_bytes
        return obs

    def discard_object(self,uid):
        for obj in list(self.entries.values()):
            if obj.object_id==uid:obj.retained=False;self.release(obj.observation_id)
