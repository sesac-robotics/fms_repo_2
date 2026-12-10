import unittest
from timestamps import ClockBracket, decision_diagnostic, DropOnlyMonitor

class Tests(unittest.TestCase):
    def diagnostic(self,**kw):
        args=dict(frame_id=1,sensor_ns=1500,decision_ns=2200,before=ClockBracket(1000,1100,1010),after=ClockBracket(2000,2100,2010))
        args.update(kw);return decision_diagnostic(**args)
    def test_unknown_is_not_exposure(self):
        self.assertIsNone(self.diagnostic()['latency_lower_ns'])
    def test_bracket_bounds(self):
        r=self.diagnostic(sensor_domain_verified=True,exposure_semantics_verified=True,sensor_uncertainty_ns=5)
        self.assertEqual((r['latency_lower_ns'],r['latency_upper_ns']),(785,805))
    def test_suspend_or_mapping_jump(self):
        r=self.diagnostic(sensor_domain_verified=True,exposure_semantics_verified=True,sensor_uncertainty_ns=0,after=ClockBracket(2000,2200,2010))
        self.assertEqual(r['status'],'clock-discontinuity')
    def test_monitor_drops_without_waiting(self):
        m=DropOnlyMonitor();m.try_offer(1);m.try_offer(2);self.assertEqual(m.take(),2)
        m._lock.acquire()
        try:self.assertFalse(m.try_offer(3));self.assertIsNone(m.take())
        finally:m._lock.release()

if __name__=='__main__':unittest.main()
