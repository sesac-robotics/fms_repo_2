import json
import tempfile
import unittest
from observation import Publisher, LatestReceiver, reserve_epoch


class ProtocolTests(unittest.TestCase):
    def packet(self, **changes):
        item = json.loads(Publisher('fixture', 100, 3).publish(1, 10, [0., 0., 1., 1.], target_id=0, now_ns=20))
        item.update(changes)
        return json.dumps(item)

    def test_lifecycle_and_fence(self):
        r = LatestReceiver(100, 'fixture', 3)
        first = self.packet()
        self.assertTrue(r.receive(first, 1000))
        self.assertFalse(r.receive(first, 1001))
        self.assertIsNone(r.read(1050)['range_m'])
        self.assertFalse(r.receive(self.packet(source_epoch=4), 1001))
        r.disconnect()
        self.assertFalse(r.receive(self.packet(sequence=2, frame_sequence=2), 1001))
        self.assertIsNone(r.read(1001))
        with self.assertRaises(ValueError): r.bind(3)
        r.bind(4)
        self.assertFalse(r.receive(first, 1002))
        self.assertTrue(r.receive(self.packet(source_epoch=4), 1002))

    def test_bad_payloads_do_not_refresh(self):
        mutations = {'schema_version': True, 'source_epoch': '3', 'sequence': -1,
                     'frame_sequence': False, 'capture_time_ns': 1.5,
                     'publish_time_ns': None, 'lock_generation': -1,
                     'target_id': None, 'confidence': float('nan'),
                     'range_m': float('inf'), 'bearing_rad': '0',
                     'bbox_xyxy': [0, 0, 0, 1], 'source': 'other', 'extra': 1}
        r = LatestReceiver(100, 'fixture', 3)
        self.assertTrue(r.receive(self.packet(), 1000))
        for key, value in mutations.items():
            with self.subTest(key=key):
                self.assertFalse(r.receive(self.packet(**{key: value}), 1050))
        for payload in ('null', '[]', '{', '{"a":1,"a":2}', '['*10000):
            self.assertFalse(r.receive(payload, 1050))
        self.assertEqual(r.received_ns, 1000)
        self.assertFalse(r.receive(self.packet(sequence=2, frame_sequence=0), 1050))
        self.assertFalse(r.receive(self.packet(sequence=2), 1050))
        copy = r.read(1050)
        copy['bbox_xyxy'][0] = 0.8
        self.assertEqual(r.read(1050)['bbox_xyxy'][0], 0.)

    def test_epoch_and_unlocked(self):
        with tempfile.TemporaryDirectory() as directory:
            self.assertEqual(reserve_epoch(directory), 0)
            self.assertEqual(reserve_epoch(directory), 1)
        p = Publisher('fixture', 100, 3)
        self.assertEqual(json.loads(p.publish(0, 10, [0., 0., 1., 1.], now_ns=20))['status'], 'lost')
        self.assertEqual(json.loads(p.publish(1, 0, now_ns=101))['status'], 'invalid')
        with self.assertRaises(ValueError): p.publish(2, 0, confidence=float('nan'), now_ns=1)


if __name__ == '__main__':
    unittest.main()
