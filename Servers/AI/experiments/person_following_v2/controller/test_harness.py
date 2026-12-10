import unittest
from harness import Binding, Harness
from test_controller import Checks


class HarnessTests(Checks):
    def bridge(self, **changes):
        args = dict(source='offline', epoch=1, target_id=3, generation=1,
                    capture_clock_id='local', offset_ns=0, uncertainty_ns=1,
                    mapping_valid_until_ns=1000, provenance='synthetic test only')
        args.update(changes)
        return Harness(self.controller(), Binding(**args))

    def test_lane_forms_and_fence(self):
        for wrapped in (False, True):
            h = self.bridge()
            message = self.obs()
            if wrapped:
                message = dict(evidence='detector', observation=message)
            self.assertEqual(h.consume(message, 110, 111, self.safe()), (0., 0.))
            self.assertIsNotNone(h.controller.latest)
            h.consume(self.obs(source_epoch=2), 112, 113, self.safe())
            self.assertIsNone(h.controller.latest)

    def test_mapping_uncertainty(self):
        for changes in (dict(uncertainty_ns=101), dict(mapping_valid_until_ns=100),
                        dict(capture_clock_id='untrusted')):
            h = self.bridge(**changes)
            h.consume(self.obs(), 110, 111, self.safe())
            self.assertIsNone(h.controller.latest)
        h = self.bridge(offset_ns=50)
        h.consume(self.obs(capture_time_ns=50), 110, 111, self.safe())
        self.assertEqual(h.controller.latest[0]['capture_time_ns'], 99)
        self.assertEqual(h.disconnect(), (0., 0.))
        self.assertIsNone(h.controller.latest)


if __name__ == '__main__':
    unittest.main()
