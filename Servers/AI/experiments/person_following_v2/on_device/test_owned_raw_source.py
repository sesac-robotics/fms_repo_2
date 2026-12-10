"""Inject actual W2 capture module with fake owner, no Picamera2 import/open."""
import argparse
from pathlib import Path
import time
import numpy as np
from owned_raw_source import OwnedRawSource


class Request:
    def __enter__(self): return self
    def __exit__(self,*args): pass
    def get_metadata(self):
        return dict(SensorTimestamp=time.clock_gettime_ns(time.CLOCK_BOOTTIME),ScalerCrop=(0,0,640,480))
    def make_array(self,name): return np.zeros((480,640,3),dtype=np.uint8)


class Camera:
    stopped = closed = False
    def __enter__(self): return self
    def __exit__(self,*args): self.closed=True
    def create_video_configuration(self,**kwargs): self.config=kwargs; return kwargs
    def configure(self,config): pass
    def start(self): pass
    def stop(self): self.stopped=True
    def camera_configuration(self): return self.config
    def captured_request(self): return Request()


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--capture-module',required=True)
    a=p.parse_args()
    try: OwnedRawSource(a.capture_module,1,2)
    except ValueError: pass
    else: raise AssertionError('missing exclusive owner gate')
    camera=Camera()
    source=OwnedRawSource(a.capture_module,1,2,True,lambda:camera,lambda **k:k)
    assert not hasattr(camera,'config')  # construct/load once opens nothing
    source.start(); source.thread.join(2)
    image,metadata=source.take()
    assert metadata['frame_id']==2 and image.flags.owndata
    assert source.take() is None
    assert metadata['actual_camera_configuration']['main']['format']=='RGB888'
    assert metadata['geometry']['scaler_crop']==(0,0,640,480)
    assert not metadata['consumer_image_convention']['calibration_geometry_verified']
    diagnostic=source.diagnostic(metadata,time.monotonic_ns())
    assert diagnostic['status']=='sensor-domain-unverified'
    assert diagnostic['total_sensor_event_uncertainty_ns'] is None
    assert diagnostic['exposure_to_decision_ns'] is None
    source.close()
    assert camera.stopped and camera.closed
    print('PASS actual W2 module-path, owned raw metadata, latest-only, unknown sensor/exposure mapping, owner cleanup; no device opened')


if __name__=='__main__': main()
