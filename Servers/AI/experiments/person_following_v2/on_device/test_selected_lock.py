import unittest
from selected_lock import SelectedLock


class LockTests(unittest.TestCase):
    def test_ambiguity_and_sticky_loss(self):
        box = [.2,.2,.5,.8]
        d = dict(bbox_xyxy=box,confidence=.9)
        lock = SelectedLock(box,1,1)
        self.assertIsNotNone(lock.associate([d]))
        self.assertIsNone(lock.associate([d,dict(bbox_xyxy=box,confidence=.1)]))
        self.assertIsNone(lock.associate([d]))

    def test_no_high_confidence_switch(self):
        lock = SelectedLock([.1,.1,.3,.8],1,1)
        self.assertIsNone(lock.associate([dict(bbox_xyxy=[.6,.1,.9,.8],confidence=1.)]))


if __name__ == '__main__':
    unittest.main()
