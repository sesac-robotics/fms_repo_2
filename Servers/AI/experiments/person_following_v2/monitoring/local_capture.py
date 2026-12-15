"""Explicit-owner capture seam; importing this module never opens a device."""
import argparse
from dataclasses import dataclass
import json
import threading
import time
import uuid
from timestamps import DropOnlyMonitor

SETTINGS=dict(size=(640,480),format='RGB888',hflip=1,vflip=1,queue=False)


def clocks():
    m0=time.monotonic_ns()
    b0=time.clock_gettime_ns(time.CLOCK_BOOTTIME)
    real=time.time_ns()
    b1=time.clock_gettime_ns(time.CLOCK_BOOTTIME)
    m1=time.monotonic_ns()
    return dict(monotonic_before_ns=m0,boottime_before_ns=b0,realtime_ns=real,
                boottime_after_ns=b1,monotonic_after_ns=m1,
                sandwich_width_ns=m1-m0)


def event_bounds(sensor, before, after, decision_ns, domain_verified=False):
    """Bounds a reported sensor event, never asserts exposure semantics."""
    result=dict(status='sensor-domain-unverified',sensor_event_to_decision_lower_ns=None,
                sensor_event_to_decision_upper_ns=None,exposure_to_decision_ns=None,
                interval_scope='reported-sensor-timestamp-clock-mapping-only',
                total_sensor_event_uncertainty_ns=None)
    if not domain_verified:return result
    if type(sensor) is not int or sensor<=0:
        result['status']='missing-sensor-event';return result
    offsets=[]
    for sample in (before,after):
        if not 0<=sample['sandwich_width_ns']<=2_000_000:
            result['status']='wide-clock-sample';return result
        offsets.append((sample['monotonic_before_ns']-sample['boottime_after_ns'],
                        sample['monotonic_after_ns']-sample['boottime_before_ns']))
    a,b=offsets
    if max(a[0],b[0])>min(a[1],b[1]):
        result['status']='clock-discontinuity';return result
    lo=sensor+min(a[0],b[0]);hi=sensor+max(a[1],b[1])
    if lo<before['monotonic_before_ns'] or hi>decision_ns:
        result['status']='outside-capture-window';return result
    result.update(status='sensor-event-mapped',sensor_event_to_decision_lower_ns=decision_ns-hi,
                  sensor_event_to_decision_upper_ns=decision_ns-lo,
                  mapping_interval_width_ns=hi-lo,
                  sensor_event_timestamp_uncertainty_ns=None)
    return result


@dataclass(frozen=True)
class CapturedFrame:
    image: object
    metadata: dict


class LocalCapture:
    """One owner and a drop-only slot; model consumer lives in the same process.

    consumer takes the newest CapturedFrame and retains metadata with the array.
    No pickle/JPEG/network path or model restart per frame is involved.
    """
    def __init__(self, camera_factory=None, transform_factory=None):
        self.factory=camera_factory;self.transform=transform_factory
        self.latest=DropOnlyMonitor();self.stop=threading.Event()
        self.session=str(uuid.uuid4())

    def produce(self, seconds, frame_limit=0):
        if not 0<seconds<=300 or frame_limit<0:raise ValueError('Invalid bounds')
        factory,transform=self.factory,self.transform
        if factory is None:
            from picamera2 import Picamera2
            from libcamera import Transform
            factory,transform=Picamera2,Transform
        started=time.monotonic();sequence=0;last_sensor=0
        with factory() as camera:
            config=camera.create_video_configuration(main={'size':(640,480),'format':'RGB888'},
                transform=transform(hflip=1,vflip=1),queue=False)
            camera.configure(config);camera.start()
            try:
                actual=camera.camera_configuration()
                while not self.stop.is_set() and time.monotonic()-started<seconds:
                    before=clocks()
                    with camera.captured_request() as request:
                        inside=clocks();raw=dict(request.get_metadata())
                        image=request.make_array('main').copy()
                    after=clocks()
                    sensor=raw.get('SensorTimestamp')
                    offsets=[s['realtime_ns']-(s['boottime_before_ns']+s['boottime_after_ns'])//2 for s in (before,inside)]
                    # Preserve inspected source capture rejection limits.
                    if type(sensor) is not int or sensor<=last_sensor or max(s['boottime_after_ns']-s['boottime_before_ns'] for s in (before,inside))>2_000_000 or abs(offsets[1]-offsets[0])>5_000_000:
                        continue
                    last_sensor=sensor;sequence+=1
                    record=dict(schema_version=1,owner_session=self.session,frame_id=sequence,
                        sensor_timestamp_ns=sensor,sensor_clock='reported-SensorTimestamp',
                        sensor_domain_verified=False,exposure_semantics='unknown',
                        exposure_time_us=raw.get('ExposureTime'),frame_duration_us=raw.get('FrameDuration'),
                        request_metadata=raw,clock_before=before,clock_inside=inside,clock_after=after,
                        sensor_uncertainty_ns=None,settings=SETTINGS,actual_camera_configuration=actual,
                        geometry=dict(requested_size=[640,480],actual_array_shape=list(image.shape),
                            pixel_format='RGB888',camera_transform=dict(hflip=1,vflip=1),
                            scaler_crop=raw.get('ScalerCrop'),software_crop=None,software_resize=None,
                            rectification=None,intrinsics=None,extrinsics=None),
                        array_owned_copy=True,capture_received_monotonic_ns=time.monotonic_ns())
                    self.latest.try_offer(CapturedFrame(image,record))
                    if frame_limit and sequence>=frame_limit:break
            finally:camera.stop()
        return sequence


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--seconds',type=float,default=10)
    p.add_argument('--frames',type=int,default=0)
    p.add_argument('--confirm-exclusive-owner',action='store_true',required=True,
        help='Requires coordinator-approved takeover; never run beside existing owner')
    args=p.parse_args();producer=LocalCapture()
    try:count=producer.produce(args.seconds,args.frames)
    except KeyboardInterrupt:producer.stop.set();return
    frame=producer.latest.take()
    print(json.dumps(dict(frames=count,last_metadata=frame.metadata if frame else None),default=str))

if __name__=='__main__':main()
