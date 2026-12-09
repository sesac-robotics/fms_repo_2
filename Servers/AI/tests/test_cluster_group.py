"""[12-09] 같은 사진에 흩어진 같은 병 반점(딸기 밖)을 1건으로 묶는 동작 확인 (모델 없이 세션만)"""
import collections
import unittest
from types import SimpleNamespace

import numpy as np

from app.strawberry.strawberry_pipeline import _Session

FRAME = np.zeros((480, 640, 3), np.uint8)


def session():
    p = SimpleNamespace(track_window=4, track_confirm=2, track_promote=4, track_min_frames=3, vel_hold_max=10, vel_decay=1.0)
    s = _Session('t1', p, 0.4)
    s.frames = 10
    return s


def ltrack(s, lid, box):
    t = {'hist': collections.deque(maxlen=4), 'frames': 2, 'alarm': None, 'box': box, 'last': s.frames, 'own': []}
    s.ltracks[lid] = t
    return t


class ClusterGroupTest(unittest.TestCase):
    def test_near_same_kind_in_same_frame_is_one_alarm(self):
        s = session()
        a, b = ltrack(s, 'L1', [100, 100, 200, 200]), ltrack(s, 'L2', [220, 120, 310, 210])  # 빈틈 20px ≤ 25
        s._fire(a, 'L1', '흰가루병', 'x', FRAME, a['box'])
        s._fire(b, 'L2', '흰가루병', 'x', FRAME, b['box'])
        self.assertEqual(s.alarm_seq, 1)
        self.assertEqual(b['alarm']['dup_of'], 'L1')

    def test_chain_points_to_first(self):
        s = session()
        a, b, c = ltrack(s, 'L1', [100, 100, 200, 200]), ltrack(s, 'L2', [220, 100, 320, 200]), ltrack(s, 'L3', [340, 100, 440, 200])
        for t, n in ((a, 'L1'), (b, 'L2'), (c, 'L3')):
            s._fire(t, n, '흰가루병', 'x', FRAME, t['box'])
        self.assertEqual(s.alarm_seq, 1)
        self.assertEqual(c['alarm']['dup_of'], 'L1')

    def test_far_or_other_kind_alarms(self):
        s = session()
        a = ltrack(s, 'L1', [10, 10, 60, 60])
        far = ltrack(s, 'L2', [400, 300, 460, 360])
        other = ltrack(s, 'L3', [70, 10, 120, 60])
        s._fire(a, 'L1', '흰가루병', 'x', FRAME, a['box'])
        s._fire(far, 'L2', '흰가루병', 'x', FRAME, far['box'])
        s._fire(other, 'L3', '잿빛곰팡이병', 'x', FRAME, other['box'])
        self.assertEqual(s.alarm_seq, 3)

    def test_old_alarm_not_in_view_does_not_group(self):
        s = session()
        a = ltrack(s, 'L1', [100, 100, 200, 200])
        s._fire(a, 'L1', '흰가루병', 'x', FRAME, a['box'])
        s.frames += 5  # L1 은 5장 전에 마지막으로 보임
        b = ltrack(s, 'L2', [230, 100, 330, 200])  # 가깝지만 겹치지 않음 (겹치면 기존 _dup_of 가 시간 상관없이 막음)
        s._fire(b, 'L2', '흰가루병', 'x', FRAME, b['box'])
        self.assertEqual(s.alarm_seq, 2)

    def test_fruit_alarms_are_not_grouped(self):
        s = session()
        a = ltrack(s, 'L1', [100, 100, 200, 200])
        s._fire(a, 'L1', '흰가루병', 'x', FRAME, a['box'])
        ft = {'hist': collections.deque(maxlen=4), 'frames': 3, 'alarm': None}
        s._fire(ft, 7, '흰가루병', 'x', FRAME, [300, 100, 400, 220])
        self.assertEqual(s.alarm_seq, 2)

    def test_off_switch(self):
        s = session(); s.cluster_group = False
        a, b = ltrack(s, 'L1', [100, 100, 200, 200]), ltrack(s, 'L2', [220, 120, 310, 210])
        s._fire(a, 'L1', '흰가루병', 'x', FRAME, a['box'])
        s._fire(b, 'L2', '흰가루병', 'x', FRAME, b['box'])
        self.assertEqual(s.alarm_seq, 2)


if __name__ == '__main__':
    unittest.main()
