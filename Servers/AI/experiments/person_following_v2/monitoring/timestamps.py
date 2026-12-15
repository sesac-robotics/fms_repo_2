"""Local diagnostic only. Never imports a camera, model, network or controller."""
from dataclasses import asdict, dataclass
from threading import Lock
import time


@dataclass(frozen=True)
class ClockBracket:
    mono_before_ns: int
    boottime_ns: int
    mono_after_ns: int

    def __post_init__(self):
        if min(self.mono_before_ns, self.boottime_ns) < 0 or self.mono_after_ns < self.mono_before_ns:
            raise ValueError('Invalid clock bracket')

    @classmethod
    def sample(cls):
        before = time.monotonic_ns()
        boot = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
        return cls(before, boot, time.monotonic_ns())

    def offset(self):
        return self.mono_before_ns-self.boottime_ns, self.mono_after_ns-self.boottime_ns


def decision_diagnostic(*, frame_id, sensor_ns, decision_ns, before, after,
                        sensor_domain_verified=False, exposure_semantics_verified=False,
                        sensor_uncertainty_ns=None):
    """Call with metadata from the SAME existing-owner captured_request.

    decision_ns is sampled locally at the existing control-decision boundary.
    Verification flags are evidence assertions by the integrator, never inferred.
    Brackets must straddle capture-to-decision; discontinuity invalidates mapping.
    """
    if type(frame_id) is not int or frame_id < 0 or type(decision_ns) is not int or decision_ns < 0:
        raise ValueError('Invalid frame/decision')
    result = dict(schema_version=1, frame_id=frame_id, sensor_timestamp_ns=sensor_ns,
                  decision_monotonic_ns=decision_ns, sensor_clock='reported-SensorTimestamp',
                  decision_clock='local-CLOCK_MONOTONIC', before=asdict(before), after=asdict(after),
                  latency_lower_ns=None, latency_upper_ns=None, uncertainty_ns=None,
                  sensor_domain_verified=sensor_domain_verified,
                  exposure_semantics_verified=exposure_semantics_verified,
                  status='unverified', motion_authority=False)
    if not (sensor_domain_verified and exposure_semantics_verified):
        return result
    if type(sensor_ns) is not int or sensor_ns <= 0 or type(sensor_uncertainty_ns) is not int or sensor_uncertainty_ns < 0:
        result['status']='missing-sensor-bound';return result
    a,b=before.offset(),after.offset()
    if after.mono_before_ns < before.mono_after_ns or decision_ns < after.mono_after_ns or max(a[0],b[0]) > min(a[1],b[1]):
        result['status']='clock-discontinuity';return result
    low=min(a[0],b[0]);high=max(a[1],b[1])
    exposure_low=sensor_ns+low-sensor_uncertainty_ns
    exposure_high=sensor_ns+high+sensor_uncertainty_ns
    if exposure_low < before.mono_before_ns or exposure_high > decision_ns:
        result['status']='outside-bracket';return result
    result.update(status='bounded',latency_lower_ns=decision_ns-exposure_high,
                  latency_upper_ns=decision_ns-exposure_low,
                  uncertainty_ns=high-low+2*sensor_uncertainty_ns)
    return result


class DropOnlyMonitor:
    """One diagnostic slot. No I/O, waits, callbacks or worker creation.

    Optional monitoring consumer owns serialization/remote I/O outside follow loop.
    try_offer never waits on a consumer lock; consumer failure cannot backpressure.
    Pass immutable records (or relinquish ownership of the supplied dict).
    """
    def __init__(self):
        self._lock=Lock();self._latest=None
    def try_offer(self, record):
        if not self._lock.acquire(blocking=False):return False
        try:self._latest=record;return True
        finally:self._lock.release()
    def take(self):
        if not self._lock.acquire(blocking=False):return None
        try:
            result,self._latest=self._latest,None
            return result
        finally:self._lock.release()


if __name__=='__main__':
    import json
    # Synthetic numbers only: never presented as measured hardware latency.
    print(json.dumps(decision_diagnostic(frame_id=1,sensor_ns=1500,decision_ns=2200,
        before=ClockBracket(1000,1100,1010),after=ClockBracket(2000,2100,2010))))
