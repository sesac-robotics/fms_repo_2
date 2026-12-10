import tempfile
import unittest
from pathlib import Path
from session import Session, OperatorLock
from push import Receiver, Latest
from native_callback import NativeCallback
from test_push import sample


class SessionTests(unittest.TestCase):
    def test_restart_fence(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'epoch'
            first = Session(path)
            with self.assertRaises(BlockingIOError):
                Session(path)
            old_epoch = first.epoch
            first.close()
            second = Session(path)
            try:
                self.assertGreater(second.epoch, old_epoch)
                receiver = Receiver('ds', 'clock', expected_epoch=second.epoch)
                self.assertFalse(receiver.accept(sample(epoch=old_epoch)))
                self.assertTrue(receiver.accept(sample(epoch=second.epoch)))
                self.assertFalse(receiver.accept(sample(2, old_epoch)))
            finally:
                second.close()

    def test_explicit_lock_mapping(self):
        import json
        mailbox = Latest()
        adapter = NativeCallback(mailbox, 'ds', 1, 'media-only')
        lock = OperatorLock(50, 7, 3)
        args = dict(frame_sequence=1, capture_time_ns=0, publish_time_ns=0,
                    width=100, height=100)
        adapter.locked_frame(lock, **args, records=[dict(track_id=7,
                    detector_associated=True, detector_bbox_ltwh=[1,2,3,4], confidence=.8)])
        result = json.loads(mailbox.queue.get_nowait())
        self.assertEqual((result['target_id'], result['lock_generation']), (50, 3))
        adapter.locked_frame(lock, **args, records=[])
        with self.assertRaises(ValueError):
            adapter.locked_frame(lock, **args, records=[])
