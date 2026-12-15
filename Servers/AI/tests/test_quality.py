import time
import numpy as np
from cropai.contracts import FramePacket, Detection, TrackedObject
from quality import capture_edge

def run(packet, b):
    t = TrackedObject('1', 1, b, 0)
    d = Detection(0, b, 'strawberry', 'strawberry', 0.9, 'test')
    return capture_edge(packet, t, d, 'o', 0, [], {'crop_margin': 0.1, 'reject_boundary': True})

def test_quality():
    rng = np.random.default_rng(5)
    im = rng.integers(30, 210, (100, 100, 3), dtype=np.uint8)
    p = FramePacket('s', 's', 1, time.monotonic(), im)
    a = run(p, (3, 20, 30, 70))
    b = run(p, (0, 20, 30, 70))
    assert a.quality['eligible'] and a.quality['margin_touches_frame']
    assert not b.quality['eligible'] and b.quality['bbox_touches_frame']
