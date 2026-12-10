import unittest
from local_follow import LocalFollow

class LocalTests(unittest.TestCase):
    def core(self):
        return LocalFollow(dict(clock_id='local',max_age_ns=100,max_safety_age_ns=100,stand_off_m=1.,forward_gain=.1,max_forward=.1,max_turn=.1),
                           dict(track_id=1,lock_generation=1,robot_id='fixture',source_id='fixture'),
                           dict(bearing_deadband_deg=5))
    def test_no_scan_and_stop(self):
        c=self.core();c.select('fixture',0,1,1)
        self.assertEqual(c.output(1,1),(0.,0.))
        c.stop()
        self.assertTrue(c.stopped)
        self.assertFalse(c.receive({},2))
    def test_actual_watchdog_fault_latches(self):
        c=self.core();c.select('fixture',0,1,1)
        c.feedback(1,(0.,0.),(255,255))
        self.assertEqual(c.fault,'bus_watchdog_tripped')
        c.feedback(2,(0.,0.),(5,5))
        self.assertEqual(c.fault,'bus_watchdog_tripped')
        self.assertTrue(c.stopped)

if __name__=='__main__':unittest.main()
