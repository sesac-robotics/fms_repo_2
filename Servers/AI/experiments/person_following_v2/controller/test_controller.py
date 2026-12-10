import unittest
from controller import Controller, SafetyEvidence


class Checks(unittest.TestCase):
    def controller(self):
        return Controller(clock_id='local', max_age_ns=100, max_safety_age_ns=50,
                          stand_off_m=1., forward_gain=.1, max_forward=.1, max_turn=.2)

    def obs(self, **changes):
        value = dict(schema_version=1, source='offline', source_epoch=1,
                     sequence=1, frame_sequence=1, capture_clock_id='local',
                     capture_time_ns=100, publish_time_ns=101, target_id=3,
                     lock_generation=1, status='valid', bbox_xyxy=[0, 0, 1, 1],
                     bearing_rad=.1, range_m=2., confidence=.9)
        value.update(changes)
        return value

    def safe(self, **changes):
        value = dict(measured_ns=105, clock_id='local', valid_for_ns=40,
                     uncertainty_ns=1, clear=True)
        value.update(changes)
        return SafetyEvidence(**value)

    def test_stop_conditions(self):
        for changes in (dict(status='lost'), dict(status='invalid'), dict(range_m=None),
                        dict(capture_time_ns=0), dict(capture_clock_id='unknown')):
            with self.subTest(changes=changes):
                c = self.controller()
                c.receive(self.obs(**changes), 110)
                self.assertEqual(c.intent(111, safety=self.safe()), (0., 0.))

    def test_safety_and_now(self):
        c = self.controller()
        c.receive(self.obs(), 110)
        self.assertGreater(c.intent(111, safety=self.safe())[0], 0)
        for evidence in (None, True, self.safe(clear=False), self.safe(measured_ns=0),
                         self.safe(clock_id='lidar'), self.safe(uncertainty_ns=100)):
            self.assertEqual(c.intent(111, safety=evidence), (0., 0.))
        for now in (float('nan'), float('inf'), -1, True, 110.5, 99, 200):
            self.assertEqual(c.intent(now, safety=self.safe()), (0., 0.))
        c.disconnect()
        self.assertEqual(c.intent(111, safety=self.safe()), (0., 0.))

    def test_malformed_first_identity(self):
        for changes in (dict(target_id=[]), dict(lock_generation=True), dict(status='bad'),
                        dict(confidence=float('nan')), dict(bearing_rad=float('inf'))):
            c = self.controller()
            self.assertFalse(c.receive(self.obs(**changes), 110))
            self.assertIsNone(c.identity)
            self.assertTrue(c.receive(self.obs(), 111))

    def test_restart_replay_identity(self):
        for changes in (dict(source_epoch=0), {}, dict(target_id=4, sequence=2, frame_sequence=2),
                        dict(source_epoch=2, sequence=0, frame_sequence=0)):
            c = self.controller()
            c.receive(self.obs(), 110)
            self.assertFalse(c.receive(self.obs(**changes), 111))
            self.assertEqual(c.intent(112, safety=self.safe()), (0., 0.))

    def test_snapshot(self):
        c = self.controller()
        packet = self.obs()
        c.receive(packet, 110)
        packet['bbox_xyxy'][2] = 0
        packet['range_m'] = 100
        self.assertEqual(c.latest[0]['bbox_xyxy'][2], 1)
        self.assertEqual(c.latest[0]['range_m'], 2.)
        self.assertEqual(c.sink.emit((1, 1)), (0., 0.))


if __name__ == '__main__':
    unittest.main()
