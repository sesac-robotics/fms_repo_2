import unittest
from header_mapping import LocalHeaderMapper,RealtimeBracket

class Tests(unittest.TestCase):
    def setUp(self):
        self.h={'X-Clock-Domain':'unix_realtime_ns','X-Capture-Timestamp-Ns':'1500','X-Frame-ID':'1'}
        self.before=RealtimeBracket(100,1100,110)
        self.after=RealtimeBracket(1000,2000,1010)
    def mapping(self,m=None,**kw):
        return (m or LocalHeaderMapper(same_pi_clock_verified=True)).map(kw.get('headers',self.h),self.before,kw.get('after',self.after),1200)
    def test_actual_header_conversion_unknown_sensor(self):
        r=self.mapping()
        self.assertEqual((r['mapped_monotonic_lower_ns'],r['mapped_monotonic_upper_ns']),(500,510))
        self.assertEqual((r['header_age_lower_ns'],r['header_age_upper_ns']),(690,700))
        self.assertIsNone(r['total_uncertainty_ns']);self.assertIsNone(r['exposure_latency_ns'])
    def test_not_same_pi(self):
        self.assertIsNone(self.mapping(LocalHeaderMapper())['mapped_monotonic_lower_ns'])
    def test_missing_header(self):
        self.assertEqual(self.mapping(headers={})['status'],'missing-or-invalid-header')
    def test_jump(self):
        self.assertEqual(self.mapping(after=RealtimeBracket(1000,2100,1010))['status'],'invalid-mapping')
    def test_wide_sample(self):
        self.assertEqual(self.mapping(after=RealtimeBracket(1000,2000,3_001_001))['status'],'invalid-mapping')
    def test_regression(self):
        m=LocalHeaderMapper(same_pi_clock_verified=True)
        self.mapping(m)
        self.assertEqual(self.mapping(m)['status'],'invalid-mapping')

if __name__=='__main__':unittest.main()
