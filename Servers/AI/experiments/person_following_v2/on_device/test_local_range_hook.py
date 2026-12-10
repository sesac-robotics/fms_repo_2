"""CPU gate tests; never construct ROS source or claim physical calibration."""
import threading
from collections import deque
from types import SimpleNamespace
import unittest
import numpy as np
from local_range_hook import LocalRangeHook


class HookTests(unittest.TestCase):
    def test_unknown_geometry_and_time_cannot_publish_range(self):
        hook=LocalRangeHook.__new__(LocalRangeHook)
        hook.buffer=SimpleNamespace(condition=threading.Condition(),scans=deque())
        hook.config={}
        selected=dict(bbox_xyxy=[.2,.2,.5,.9])
        metadata=dict(consumer_image_convention=dict(calibration_geometry_verified=False))
        image=np.zeros((480,640,3),dtype=np.uint8)
        result=hook.observe(image,metadata,selected,[selected],1)
        self.assertEqual(result['reason'],'body_to_optical_flip_crop_calibration_lineage_unverified')
        self.assertIsNone(result['range_m'])
        self.assertIsNone(result['local_scan_snapshot']['scan_stamp_ns'])
        metadata['consumer_image_convention']['calibration_geometry_verified']=True
        result=hook.observe(image,metadata,selected,[selected],1)
        self.assertEqual(result['reason'],'sensor_event_clock_mapping_uncertainty_unverified')
        self.assertIsNone(result['bearing_rad'])
        self.assertEqual(hook.observe(image,metadata,None,[],None)['reason'],'selected_target_unavailable')


if __name__=='__main__':unittest.main()
