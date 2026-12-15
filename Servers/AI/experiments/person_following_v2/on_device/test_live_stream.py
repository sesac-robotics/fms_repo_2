import time
import unittest
from live_stream import LatestMJPEG


class LatestTests(unittest.TestCase):
    def test_take_stale_and_close(self):
        stream = LatestMJPEG('http://unused.invalid/video_feed',lambda r:iter(()))
        # No start call and no network. Exercise mailbox semantics only.
        stream.disconnected = False
        stream.latest = dict(frame_sequence=1,receive_time_ns=time.monotonic_ns())
        stream.latest = dict(frame_sequence=2,receive_time_ns=time.monotonic_ns())
        self.assertEqual(stream.take(1_000_000_000)['frame_sequence'],2)
        self.assertIsNone(stream.take(1_000_000_000))
        stream.latest = dict(receive_time_ns=0)
        self.assertIsNone(stream.take(1))
        stream.latest = dict(receive_time_ns=time.monotonic_ns())
        stream.close()
        self.assertIsNone(stream.take(1_000_000_000))


if __name__ == '__main__':
    unittest.main()
