"""Preserve legacy handler contract with a stub; no facility engine is implied."""
import base64
import threading
import unittest
import cv2
import numpy as np
from fastapi import Request
from app.main import app, inspect, InspectRequest

class LegacyFacilityContractTest(unittest.TestCase):
    def test_facility_detection_is_forwarded_when_backend_is_present(self):
        class Pipeline:
            def inspect(self, frame, **kwargs):
                return {'detections':[{'target':'facility','kind':'door_open'}], 'counts':{'fruits':0,'unripe':0,'ripe':0}}
        app.state.pipeline=Pipeline()
        app.state.inference_lock=threading.Lock()
        try:
            _, image=cv2.imencode('.jpg',np.zeros((8,8,3),dtype=np.uint8))
            request=InspectRequest(robot_id=1,task_id=1,camera='side',image=base64.b64encode(image).decode())
            result=inspect(request,Request({'type':'http','app':app}))
            self.assertEqual(result.model_dump(exclude_unset=True)['detections'],[{'target':'facility','kind':'door_open'}])
        finally:
            app.state.pipeline=None
