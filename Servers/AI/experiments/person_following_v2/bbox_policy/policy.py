"""Dimensionless requests only: no lidar, metric geometry, motor or I/O imports."""
import math
from statistics import median


class BboxPolicy:
    def __init__(self):
        self.key=None;self.baseline=None;self.samples=[];self.previous=None
        self.retired=True;self.last_sequence=-1;self.last_frame=-1

    def lock(self, source, epoch, target_id, lock_generation):
        key=(source,epoch,target_id,lock_generation)
        if key==self.key:raise ValueError('Explicit new lock generation required')
        if self.key and key[:2]==self.key[:2] and lock_generation<=self.key[3]:
            raise ValueError('Lock generation must increase')
        if not isinstance(source,str) or not source or any(type(v) is not int or v<0 for v in key[1:]):
            raise ValueError('Invalid lock identity')
        self.key=key;self.baseline=None;self.samples=[];self.previous=None
        self.retired=False;self.last_sequence=-1;self.last_frame=-1

    def step(self, observation, *, now_ns, received_ns, quality):
        """quality flags must come from producer; a bbox cannot prove occlusion.

        now/received are SAME local monotonic ns, received stamped once at ingress.
        No source capture timestamp remapping or metric range interpretation.
        """
        def stop(reason, retire=False):
            if retire:self.retired=True
            self.samples=[]
            return dict(status='STOP',reason=reason,forward_fraction=0.,center_error=None,
                        size_ratio=None,baseline_ready=self.baseline is not None,
                        motion_authority=False)
        if self.retired:return stop('lock_required')
        try:
            o=observation
            if (o['source'],o['source_epoch'],o['target_id'],o['lock_generation'])!=self.key:
                return stop('identity_changed',True)
            if o['schema_version']!=1 or o['status']!='valid':return stop('target_lost',True)
            if any(type(v) is not int for v in (now_ns,received_ns,o['sequence'])) or not 0<=now_ns-received_ns<300_000_000:
                return stop('stale',True)
            if o['sequence']<=self.last_sequence:return stop('nonincreasing_sequence',True)
            if type(o['frame_sequence']) is not int or o['frame_sequence']<=self.last_frame:
                return stop('nonincreasing_frame',True)
            self.last_sequence=o['sequence']
            self.last_frame=o['frame_sequence']
            # Require explicit trusted producer diagnostics; missing means unknown.
            if not all(quality.get(k) is True for k in ('fully_visible','pose_stable','size_certain')):
                return stop('quality_unknown_or_ambiguous')
            box=o['bbox_xyxy']
            if len(box)!=4 or any(type(v) not in (float,int) or not math.isfinite(v) for v in box):
                return stop('invalid_box',True)
            l,t,r,b=box;w=r-l;h=b-t
            if not 0.02<l<r<.98 or not .02<t<b<.98 or min(w,h)<=0:
                return stop('clipped_or_invalid')
            aspect=w/h
            if self.previous is not None:
                stamp,old_h,old_aspect=self.previous
                if received_ns<=stamp or received_ns-stamp>=300_000_000:
                    return stop('observation_gap',True)
                if abs(h/old_h-1)>.10 or abs(aspect/old_aspect-1)>.10:
                    self.previous=(received_ns,h,aspect)
                    return stop('abrupt_shape_change')
            self.previous=(received_ns,h,aspect)
            if self.baseline is None:
                self.samples.append((received_ns,h,aspect))
                self.samples=self.samples[-32:]
                if len(self.samples)<5 or received_ns-self.samples[0][0]<200_000_000:
                    return self._pending()
                heights=[v[1] for v in self.samples];aspects=[v[2] for v in self.samples]
                if max(heights)/min(heights)>1.05 or max(aspects)/min(aspects)>1.05:
                    return stop('baseline_unstable')
                self.baseline=(median(heights),median(aspects));self.samples=[]
                return stop('baseline_fixed')
            base_h,base_aspect=self.baseline
            if abs(aspect/base_aspect-1)>.10:return stop('pose_or_occlusion_change')
            ratio=h/base_h;error=l+r-1.
            # Consecutive smaller boxes required; no inverse-distance model.
            self.samples.append((received_ns,h,aspect));self.samples=self.samples[-3:]
            stable=len(self.samples)==3 and max(v[1] for v in self.samples)/min(v[1] for v in self.samples)<=1.05
            request=stable and ratio<.90
            return dict(status='REQUEST' if request else 'STOP',reason='stable_smaller' if request else 'reference_larger_or_uncertain',
                        forward_fraction=.2 if request else 0.,center_error=error,size_ratio=ratio,
                        baseline_ready=True,motion_authority=False)
        except (KeyError,TypeError,ValueError,ZeroDivisionError):return stop('invalid_input',True)

    def _pending(self):
        return dict(status='STOP',reason='baseline_pending',forward_fraction=0.,center_error=None,
                    size_ratio=None,baseline_ready=False,motion_authority=False)
