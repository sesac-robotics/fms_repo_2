"""Association behavior against actual local Ultralytics trackers."""
import unittest
import numpy as np
from facility_defect.contracts import Detection
from facility_defect.pipeline import DefectPipeline

class Detector:
    def __init__(self): self.rows=[]
    def predict(self, image): return list(self.rows)

class PipelineTests(unittest.TestCase):
    def test_tracking_recovery_class_isolation_and_reset(self):
        for kind in ('bytetrack','botsort'):
            with self.subTest(kind=kind):
                detector=Detector();p=DefectPipeline(detector,kind)
                image=np.zeros((120,160,3),np.uint8)
                crack=Detection(0,'crack',.9,[20.,20.,70.,90.])
                mold=Detection(1,'mold',.9,[20.,20.,70.,90.])
                detector.rows=[crack,mold]
                first=p.process(image,0)
                self.assertTrue(all(d.track_id for d in first))
                self.assertNotEqual(first[0].track_id,first[1].track_id)
                detector.rows=[];self.assertEqual(p.process(image,1),[])
                detector.rows=[crack,mold]
                recovered=p.process(image,2)
                self.assertEqual([d.track_id for d in first],[d.track_id for d in recovered])
                self.assertEqual(recovered[0].bbox_xyxy,crack.bbox_xyxy)
                session=p.session_id;p.reset();self.assertNotEqual(session,p.session_id)
                self.assertEqual(p.backends,{})
                p.process(image,0)
                with self.assertRaises(ValueError):p.process(image,0)

    def test_expired_track_is_not_reused(self):
        detector=Detector();p=DefectPipeline(detector,'bytetrack');image=np.zeros((120,160,3),np.uint8)
        detector.rows=[Detection(0,'crack',.9,[20.,20.,70.,90.])]
        first=p.process(image,0)[0].track_id
        detector.rows=[]
        for i in range(1,12):p.process(image,i)
        detector.rows=[Detection(0,'crack',.9,[20.,20.,70.,90.])]
        p.process(image,12) # Newly seen tracks may need a second observation.
        self.assertNotEqual(first,p.process(image,13)[0].track_id)

    def test_timed_expiry_applies_before_matching_with_irregular_updates(self):
        image = np.zeros((120, 160, 3), np.uint8)
        crack = Detection(0, "crack", .9, [20., 20., 70., 90.])
        for gap, expected_to_keep in ((.5, True), (.501, False)):
            for misses in ((), (.13, .27)):
                with self.subTest(gap=gap, misses=misses):
                    detector = Detector()
                    pipeline = DefectPipeline(detector, hold_seconds=.5)
                    detector.rows = [crack]
                    original_id = pipeline.process(image, 0, 0)[0].track_id
                    detector.rows = []
                    for index, timestamp in enumerate(misses, 1):
                        pipeline.process(image, index, timestamp)
                    detector.rows = [crack]
                    first_return = pipeline.process(image, 10, gap)[0].track_id
                    second_return = pipeline.process(image, 11, gap + .05)[0].track_id
                    self.assertEqual(first_return, original_id if expected_to_keep else None)
                    self.assertEqual(second_return == original_id, expected_to_keep)

    def test_new_type_does_not_reset_existing_type_ids(self):
        detector=Detector();p=DefectPipeline(detector,'bytetrack');image=np.zeros((160,200,3),np.uint8)
        a=Detection(0,'crack',.9,[10.,10.,40.,50.])
        b=Detection(0,'crack',.9,[130.,90.,180.,140.])
        detector.rows=[a];old=p.process(image,0)[0].track_id
        detector.rows=[a,Detection(1,'mold',.9,[60.,10.,90.,50.])];p.process(image,1)
        detector.rows=[a,b];p.process(image,2)
        current=p.process(image,3)
        self.assertEqual(current[0].track_id,old)
        self.assertIsNotNone(current[1].track_id)
        self.assertNotEqual(current[0].track_id,current[1].track_id)

    def test_disabled_and_low_confidence_keep_raw_detection(self):
        image=np.zeros((120,160,3),np.uint8);detector=Detector()
        detector.rows=[Detection(0,'crack',.03,[20.,20.,70.,90.])]
        for kind in ('none','bytetrack'):
            result=DefectPipeline(detector,kind).process(image,0)
            self.assertEqual(result,detector.rows)
            self.assertIsNone(result[0].track_id)
