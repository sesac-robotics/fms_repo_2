import numpy as np
from types import SimpleNamespace
from motion import MotionTracker

class G:

    def __init__(self):
        self.next = np.eye(2, 3)

    def apply(self, *args):
        return self.next

class T:

    def reset(self):
        self.backend = None

    def update(self, p, d):
        if self.backend is None:
            self.backend = SimpleNamespace(gmc=G())
        self.backend.gmc.apply(None)
        return []

def test_motion():
    t = MotionTracker(T())
    p = lambda i: SimpleNamespace(frame_id=i, capture_timestamp=i * 0.1)
    t.update(p(1), [])
    t.tracker.backend.gmc.next = np.array([[1.0, 0, -42], [0, 1, 0]])
    t.update(p(2), [])
    assert abs(t.residual(1, p(2), [100, 100, 112, 112], [58, 100, 70, 112])) < 1e-09
    assert t.residual(1, p(2), [100, 100, 112, 112], [0, 100, 12, 112]) > 36
    t.tracker.backend.gmc.next = np.eye(2, 3)
    t.update(p(3), [])
    assert t.residual(2, p(3), [1, 1, 2, 2], [1, 1, 2, 2]) is None
