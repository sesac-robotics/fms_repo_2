import time
import unittest
from local_capture import LocalCapture,event_bounds

class Array:
    shape=(480,640,3)
    def copy(self):return Array()
class Request:
    def __enter__(self):return self
    def __exit__(self,*args):pass
    def get_metadata(self):return dict(SensorTimestamp=time.clock_gettime_ns(time.CLOCK_BOOTTIME),ExposureTime=1000,FrameDuration=33333,ScalerCrop=(0,0,640,480))
    def make_array(self,name):assert name=='main';return Array()
class Camera:
    stopped=False
    closed=False
    def __enter__(self):return self
    def __exit__(self,*args):self.closed=True
    def create_video_configuration(self,**kwargs):self.config=kwargs;return kwargs
    def configure(self,config):pass
    def start(self):pass
    def stop(self):self.stopped=True
    def camera_configuration(self):return self.config
    def captured_request(self):return Request()

class Tests(unittest.TestCase):
    def test_same_request_owned_copy_and_cleanup(self):
        camera=Camera();p=LocalCapture(lambda:camera,lambda **kw:kw)
        self.assertEqual(p.produce(1,2),2)
        f=p.latest.take();self.assertEqual(f.metadata['frame_id'],2)
        self.assertEqual(f.metadata['exposure_time_us'],1000)
        self.assertIsNone(f.metadata['geometry']['rectification'])
        self.assertFalse(f.metadata['sensor_domain_verified'])
        self.assertTrue(camera.stopped and camera.closed)
        self.assertFalse(camera.config['queue'])
        self.assertEqual(camera.config['transform'],dict(hflip=1,vflip=1))
    def test_sensor_event_not_exposure(self):
        a=dict(monotonic_before_ns=100,monotonic_after_ns=110,boottime_before_ns=200,boottime_after_ns=210,sandwich_width_ns=10)
        b=dict(monotonic_before_ns=1000,monotonic_after_ns=1010,boottime_before_ns=1100,boottime_after_ns=1110,sandwich_width_ns=10)
        self.assertEqual(event_bounds(600,a,b,1200)['status'],'sensor-domain-unverified')
        r=event_bounds(600,a,b,1200,True)
        self.assertEqual((r['sensor_event_to_decision_lower_ns'],r['sensor_event_to_decision_upper_ns']),(690,710))
        self.assertIsNone(r['exposure_to_decision_ns'])

if __name__=='__main__':unittest.main()
