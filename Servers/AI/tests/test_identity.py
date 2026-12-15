import time
import numpy as np
from candidate import TimestampPipeline
from cropai.contracts import FramePacket, Detection, TrackedObject

class Move:

    def __init__(self, value):
        self.value = value

    def residual(self, *a):
        return self.value

class Wrapper:

    def __init__(self, value):
        self.t = Move(value)

    def reset(self):
        pass

def run(residual, image):
    t = Wrapper(residual)
    p = TimestampPipeline(None, t, [], dict(mode='D', quality=dict(min_size=8, min_sharpness=0, max_dark_fraction=1, max_bright_fraction=1, reject_boundary=False, max_neighbor_overlap=1), observations=dict(min_gap_frames=1)), None)

    def feed(i, box):
        d = Detection(0, box, 'strawberry', 'strawberry', 0.9, 'x')
        tr = TrackedObject('1', i, box, 0)
        p.process(FramePacket('s', 'x', i, time.monotonic(), image), detections=[d], tracks=[tr])
    feed(1, (100, 20, 110, 30))
    feed(2, (50, 20, 60, 30))
    return p

def test_identity():
    im = np.random.default_rng(2).integers(20, 220, (100, 160, 3), dtype=np.uint8)
    p = run(0, im)
    assert len(p.records) == 1 and p.counters['identity_jumps'] == 0
    p = run(50, im)
    assert p.counters['identity_jumps'] == 1 and len(p.records) == 2
    p = run(None, im)
    assert p.counters['motion_uncertain_quarantined'] == 1 and len(p.records) == 1 and (next(iter(p.records.values()))['observations'] == 1)
