"""Map a same-Pi reported realtime header; never certify sensor exposure."""
from dataclasses import dataclass
import time


@dataclass(frozen=True)
class RealtimeBracket:
    mono_before_ns: int
    realtime_ns: int
    mono_after_ns: int

    def offsets(self, max_width_ns):
        values=(self.mono_before_ns,self.realtime_ns,self.mono_after_ns)
        if any(type(v) is not int or v < 0 for v in values):
            raise ValueError('Invalid clock sample')
        if not 0 <= self.mono_after_ns-self.mono_before_ns <= max_width_ns:
            raise ValueError('Clock sample too wide or reversed')
        return self.mono_before_ns-self.realtime_ns,self.mono_after_ns-self.realtime_ns

    @classmethod
    def sample(cls):
        before=time.monotonic_ns()
        realtime=time.time_ns()
        return cls(before,realtime,time.monotonic_ns())


class LocalHeaderMapper:
    def __init__(self, *, same_pi_clock_verified=False, max_sample_width_ns=2_000_000):
        if type(max_sample_width_ns) is not int or max_sample_width_ns <= 0:
            raise ValueError('Explicit positive sample width bound required')
        self.verified=same_pi_clock_verified
        self.max_width=max_sample_width_ns
        self.previous_id=-1
        self.previous_stamp=-1

    def map(self, headers, before, after, decision_ns):
        """before precedes local request; after precedes the local decision.

        Header keys are case insensitive. Bound is for conversion of a reported
        realtime value only. Sensor conversion/exposure uncertainty stays unknown.
        """
        result=dict(status='unverified-local-clock', reported_realtime_ns=None,
                    frame_id=None, mapped_monotonic_lower_ns=None,
                    mapped_monotonic_upper_ns=None, header_age_lower_ns=None,
                    header_age_upper_ns=None, local_mapping_width_ns=None,
                    sensor_mapping_uncertainty_ns=None, exposure_latency_ns=None,
                    total_uncertainty_ns=None, motion_authority=False)
        h={k.lower():v for k,v in headers.items()}
        try:
            if h['x-clock-domain']!='unix_realtime_ns':raise ValueError('domain')
            stamp=int(h['x-capture-timestamp-ns']);frame=int(h['x-frame-id'])
            if stamp<=0 or frame<0:raise ValueError('range')
        except (KeyError,ValueError,TypeError):
            result['status']='missing-or-invalid-header';return result
        result.update(reported_realtime_ns=stamp,frame_id=frame)
        if not self.verified:return result
        try:
            if type(decision_ns) is not int or decision_ns<after.mono_after_ns:
                raise ValueError('decision')
            a=before.offsets(self.max_width);b=after.offsets(self.max_width)
            if before.mono_after_ns>after.mono_before_ns or max(a[0],b[0])>min(a[1],b[1]):
                raise ValueError('clock step or nonoverlap')
            low=stamp+min(a[0],b[0]);high=stamp+max(a[1],b[1])
            if low<before.mono_before_ns or high>decision_ns:
                raise ValueError('outside local acquisition window')
            if frame<=self.previous_id or stamp<=self.previous_stamp:
                raise ValueError('regressed frame or timestamp')
        except ValueError:
            result['status']='invalid-mapping';return result
        self.previous_id,self.previous_stamp=frame,stamp
        result.update(status='reported-header-mapped-exposure-unknown',
                      mapped_monotonic_lower_ns=low,mapped_monotonic_upper_ns=high,
                      header_age_lower_ns=decision_ns-high,header_age_upper_ns=decision_ns-low,
                      local_mapping_width_ns=high-low)
        return result
