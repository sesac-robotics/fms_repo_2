import unittest
from selected_lock import SelectedLock

class BoxOnlyTests(unittest.TestCase):
    def test_loss_never_reacquires_same_generation(self):
        d=dict(bbox_xyxy=[.2,.2,.5,.9],confidence=.9)
        lock=SelectedLock(d['bbox_xyxy'],7,4)
        self.assertIsNotNone(lock.associate([d]))
        self.assertIsNone(lock.associate([]))
        self.assertIsNone(lock.associate([d]))
        self.assertEqual((lock.target_id,lock.generation),(7,4))
    def test_clipped_box_invalid_sticky(self):
        lock=SelectedLock([.2,.2,.5,.9],7,4)
        self.assertIsNone(lock.associate([dict(bbox_xyxy=[0,.2,.5,.9],confidence=.9)]))
        self.assertEqual(lock.stop_reason,'invalid_or_clipped_box')
        self.assertIsNone(lock.associate([dict(bbox_xyxy=[.2,.2,.5,.9],confidence=.9)]))
    def test_ambiguity_cannot_follow_highest_confidence(self):
        lock=SelectedLock([.2,.2,.5,.9],7,4)
        a=dict(bbox_xyxy=[.2,.2,.5,.9],confidence=.9)
        b=dict(bbox_xyxy=[.21,.2,.51,.9],confidence=.1)
        self.assertIsNone(lock.associate([a,b]))
        self.assertEqual(lock.stop_reason,'ambiguous_or_lost')
if __name__=='__main__':unittest.main()
