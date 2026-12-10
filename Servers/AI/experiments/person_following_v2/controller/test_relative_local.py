import unittest
from local_follow import LocalFollow
from test_controller import Checks

class RelativeTests(unittest.TestCase):
 def make(self):
  c=LocalFollow(dict(clock_id='irrelevant-capture-clock',max_age_ns=300000000,max_safety_age_ns=300000000,stand_off_m=1.,forward_gain=0.,max_forward=0.,max_turn=0.),dict(track_id=3,lock_generation=1,robot_id='fixture',source_id='offline'),dict(bearing_deadband_deg=5))
  c.select('offline',1,3,1);c.attach_policy(lambda packet:(.05,0.))
  c.feedback(100,(0.,0.),(5,5))
  c.lidar.lidar_fault=lambda tick,wall:None;c.lidar.blocked=False;c.lidar.rotation_clear=True
  packet=Checks().obs(range_m=None,bearing_rad=None)
  self.assertTrue(c.receive_local(packet,100,90,same_host_verified=True))
  return c
 def test_internal_vs_published(self):
  c=self.make();self.assertEqual(c.proposal(110,110),(.05,0.));self.assertEqual(c.output(110,110),(0.,0.))
 def test_tick_gates(self):
  for fault in ('obstacle','coverage','scan_tf_stale','feedback_stale','publisher_stopped','EOF','lost','session','occlusion'):
   with self.subTest(fault=fault):
    c=self.make()
    if fault=='obstacle':c.lidar.blocked=True
    if fault in ('coverage','scan_tf_stale'):c.lidar.lidar_fault=lambda *args:'fault'
    if fault=='feedback_stale':c.feedback_tick=None
    if fault=='publisher_stopped':c.ingress_ns=None
    if fault=='EOF':c.stop()
    if fault in ('lost','occlusion'):c.receive(Checks().obs(status='lost'),101)
    if fault=='session':c.receive(Checks().obs(source_epoch=2),101)
    self.assertEqual(c.proposal(110,110),(0.,0.));self.assertEqual(c.output(110,110),(0.,0.))
 def test_rotation_clearance(self):
  c=self.make();c.attach_policy(lambda packet:(0.,.1));c.lidar.rotation_clear=False
  self.assertEqual(c.proposal(110,110),(0.,0.))
 def test_unverified_ingress(self):
  c=self.make();self.assertFalse(c.receive_local(Checks().obs(),101,100));self.assertTrue(c.stopped)

if __name__=='__main__':unittest.main()
