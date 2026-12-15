import unittest
from log_audit import evaluate_timestamp,audit_geometry

class Tests(unittest.TestCase):
    def test_missing_log_fields(self):
        self.assertEqual(evaluate_timestamp({}, {})['status'],'missing-fields')
    def test_frame_identity_not_receipt(self):
        row=dict(frame_id=1,owner_session='s',sensor_timestamp_ns=1,clock_before={},decision_clock_sample={},decision_monotonic_ns=2)
        self.assertEqual(evaluate_timestamp(row,{})['status'],'frame-identity-unverified')
    def test_missing_calibration_never_identity(self):
        self.assertEqual(audit_geometry({}, {})['status'],'unverified')
    def test_flip_mismatch(self):
        metadata={'geometry':{'camera_transform':{'hflip':1,'vflip':1}}}
        self.assertIn('camera_transform',audit_geometry(metadata,{'camera_transform':{'hflip':0,'vflip':0}})['mismatch'])

if __name__=='__main__':unittest.main()
