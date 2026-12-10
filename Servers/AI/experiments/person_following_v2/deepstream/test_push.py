import asyncio
import unittest
from push import Latest, Receiver, validate, MAX_LINE
from native_callback import NativeCallback
import json


def sample(sequence=1, epoch=1):
    return dict(schema_version=1, source='ds', source_epoch=epoch, sequence=sequence,
                frame_sequence=sequence, capture_clock_id='other', capture_time_ns=1,
                publish_time_ns=2, target_id=1, lock_generation=0, status='valid',
                bbox_xyxy=[0., 0., 1., 1.], confidence=.9, range_m=None)


class TransportTests(unittest.IsolatedAsyncioTestCase):
    def test_snapshots_and_native_callback(self):
        q = Latest()
        item = sample()
        q.offer(item)
        item['bbox_xyxy'][0] = .5
        self.assertEqual(json.loads(q.queue.get_nowait())['bbox_xyxy'][0], 0)
        r = Receiver('ds', 'local')
        r.accept(item)
        item['bbox_xyxy'][0] = .7
        self.assertEqual(r.latest['bbox_xyxy'][0], .5)
        adapter = NativeCallback(q, 'ds', 1, 'capture-domain')
        args = dict(frame_sequence=1, capture_time_ns=1, publish_time_ns=2,
                    width=100, height=100, selected_target_id=4, lock_generation=1)
        adapter.frame(**args, records=[dict(track_id=4, detector_associated=True,
                      detector_bbox_ltwh=[10, 20, 30, 40], confidence=.8)])
        result = json.loads(q.queue.get_nowait())
        self.assertEqual(result['bbox_xyxy'], [.1, .2, .4, .6])
        self.assertIsNone(result['range_m'])
        adapter.frame(**args, records=[])
        self.assertEqual(json.loads(q.queue.get_nowait())['status'], 'lost')

    def test_validation(self):
        for field, value in [('confidence', float('nan')), ('range_m', -1),
                             ('sequence', True), ('schema_version', 2),
                             ('bearing_rad', float('inf')), ('bbox_xyxy', [0, 0, 2, 1]),
                             ('unexpected', 1)]:
            with self.subTest(field=field), self.assertRaises(ValueError):
                validate(dict(sample(), **{field: value}))

    def test_ordering_and_clocks(self):
        r = Receiver('ds', 'local')
        self.assertTrue(r.accept(sample()))
        self.assertIsNone(r.latest['capture_to_receive_ns'])
        self.assertFalse(r.accept(sample()))
        self.assertFalse(r.accept(sample(0)))
        self.assertTrue(r.accept(sample(0, 2)))
        self.assertFalse(r.accept(sample(100, 1)))

    def test_latest(self):
        q = Latest()
        for i in range(10000):
            q.offer(sample(i))
        self.assertEqual(q.queue.qsize(), 1)
        self.assertEqual(q.replaced, 9999)

    async def test_disconnect_timeout_and_bad_line(self):
        for payload in (b'', b'{bad}\n', b'x' * (MAX_LINE + 1) + b'\n', None):
            r = Receiver('ds', 'local', freshness_s=.01)
            r.accept(sample())
            reader = asyncio.StreamReader(limit=MAX_LINE)
            if payload is not None:
                reader.feed_data(payload)
                reader.feed_eof()
            try:
                await r.consume(reader)
            except (ValueError, asyncio.LimitOverrunError):
                pass
            self.assertIsNone(r.latest)

    async def test_backpressure(self):
        class Blocked:
            closed = False
            def write(self, data): pass
            async def drain(self): await asyncio.Event().wait()
            def close(self): self.closed = True
        writer = Blocked()
        q = Latest()
        q.offer(sample())
        with self.assertRaises(asyncio.TimeoutError):
            await q.push(writer)
        self.assertTrue(writer.closed)


if __name__ == '__main__':
    unittest.main()
