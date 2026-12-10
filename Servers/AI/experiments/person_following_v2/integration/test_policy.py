import unittest
from policy import BboxPolicy

class Tests(unittest.TestCase):
    def setUp(self):
        self.p=BboxPolicy();self.p.lock('pi',1,1,1);self.seq=0;self.stamp=1_000_000_000
    def step(self,h=.4,c=.5,quality=True,status='valid',age=0):
        self.seq+=1;self.stamp+=50_000_000;w=h*.4
        o=dict(schema_version=1,source='pi',source_epoch=1,target_id=1,lock_generation=1,sequence=self.seq,frame_sequence=self.seq,status=status,bbox_xyxy=[c-w/2,.3,c+w/2,.3+h])
        return self.p.step(o,now_ns=self.stamp+age,received_ns=self.stamp,quality=dict(fully_visible=quality,pose_stable=quality,size_certain=quality))
    def baseline(self):
        for _ in range(5):self.assertEqual(self.step()['status'],'STOP')
        self.assertIsNotNone(self.p.baseline)
    def test_baseline_and_signed_error(self):
        self.baseline();self.assertLess(self.step(c=.4)['center_error'],0);self.assertGreater(self.step(c=.6)['center_error'],0)
    def test_small_stable_forward_no_reverse(self):
        self.baseline()
        for h in (.38,.36,.34,.34,.34):r=self.step(h=h)
        self.assertEqual(r['forward_fraction'],.2)
        self.assertEqual(self.step(h=.4)['forward_fraction'],0)
        self.assertEqual(self.step(h=.44)['forward_fraction'],0)
    def test_ambiguity_loss_reselection_expiry(self):
        self.baseline();self.assertEqual(self.step(quality=False)['status'],'STOP')
        self.assertEqual(self.step(status='lost')['reason'],'target_lost')
        self.assertEqual(self.step()['reason'],'lock_required')
        self.p.lock('pi',1,1,2);self.assertIsNone(self.p.baseline)
        self.assertEqual(self.step()['reason'],'identity_changed')
    def test_stale_and_clipping(self):
        self.baseline();self.assertEqual(self.step(age=300_000_000)['reason'],'stale')
    def test_no_automatic_relearning(self):
        self.baseline();baseline=self.p.baseline
        for h in (.38,.36,.34):self.step(h=h)
        self.assertEqual(baseline,self.p.baseline)

if __name__=='__main__':unittest.main()
