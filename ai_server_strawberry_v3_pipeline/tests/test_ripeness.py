"""[12-09] 숙성도 분류기·미정 처리 연결 확인 (진짜 가중치 없이)"""
import os
import tempfile
import unittest
from types import SimpleNamespace

import numpy as np
import torch

from app.strawberry.strawberry_pipeline import _Ripeness, _Session, _ripeness_counts

FRAME = np.zeros((480, 640, 3), np.uint8)


def fake_yolo(boxes, ids, cls):
    b = SimpleNamespace(xyxy=torch.tensor(boxes, dtype=torch.float32), conf=torch.tensor([0.9] * len(boxes)),
                        cls=torch.tensor(cls, dtype=torch.float32), id=torch.tensor(ids))
    b.__len__ = lambda: len(boxes)
    return SimpleNamespace(boxes=b)


def session():
    p = SimpleNamespace(track_window=4, track_confirm=2, track_promote=4, track_min_frames=1, vel_hold_max=10, vel_decay=1.0)
    return _Session('t', p, 0.4)


class RipenessTest(unittest.TestCase):
    def _ck(self, d, **kw):
        import torchvision
        m = torchvision.models.efficientnet_v2_s(weights=None)
        m.classifier[1] = torch.nn.Linear(m.classifier[1].in_features, 3)
        p = os.path.join(d, 'best.pt')
        torch.save({'arch': 'effv2s', 'classes': ['미숙', '반숙', '완숙'], 'size': 64, 'state_dict': m.state_dict()}, p)
        return _Ripeness(p, 'cpu', **kw)

    def test_classifier_result_replaces_yolo_class(self):
        s = session()
        r = fake_yolo([[10, 10, 60, 60], [100, 10, 160, 60]], [1, 2], [0, 0])  # YOLO 는 둘 다 ripe
        fruits, _ = s.process(FRAME, [], r, ripeness=lambda fr, bx: ['half', 'unripe'])
        self.assertEqual([f['ripe'] for f in fruits], ['half', 'unripe'])
        self.assertEqual(s.tracks[1]['ripe'].most_common(1)[0][0], 'half')

    def test_without_classifier_keeps_yolo_class(self):
        s = session()
        fruits, _ = s.process(FRAME, [], fake_yolo([[10, 10, 60, 60]], [1], [1]))
        self.assertEqual(fruits[0]['ripe'], 'unripe')

    def test_majority_over_frames(self):
        s = session()
        for k in ('half', 'ripe', 'ripe'):
            s.frames += 1
            s.process(FRAME, [], fake_yolo([[10, 10, 60, 60]], [1], [0]), ripeness=lambda fr, bx, k=k: [k])
        self.assertEqual(s.tracks[1]['ripe'].most_common(1)[0][0], 'ripe')

    def test_checkpoint_loads_and_maps_names(self):
        with tempfile.TemporaryDirectory() as d:
            rk = self._ck(d, min_px=0, min_conf=0)
            out = rk(FRAME, [[10, 10, 60, 60], [0, 0, 5, 5]])
        self.assertEqual(len(out), 2)
        self.assertTrue(set(out) <= {'ripe', 'half', 'unripe'})
        self.assertEqual(rk(FRAME, []), [])

    def test_small_box_and_low_conf_are_undetermined(self):
        with tempfile.TemporaryDirectory() as d:
            rk = self._ck(d, min_px=24, min_conf=0.99)
            out = rk(FRAME, [[0, 0, 10, 10], [10, 10, 100, 100]])
        self.assertEqual(out, [None, None])
        self.assertEqual(rk.last_why, ['small', 'low_conf'])

    def test_counts_split_yolo_and_classifier_with_undetermined(self):
        s = session(); s.frames += 1
        s.process(FRAME, [], fake_yolo([[10, 10, 60, 60], [100, 10, 160, 60], [200, 10, 260, 60]], [1, 2, 3], [0, 0, 1]),
                  ripeness=lambda fr, bx: ['half', None, 'ripe'])
        counts = _ripeness_counts(list(s.tracks.values()), True)
        self.assertEqual(counts, {'fruits': 3, 'ripe': 1, 'unripe': 0, 'half_ripe': 1, 'undetermined': 1, 'yolo_ripe': 2, 'yolo_unripe': 1})

    def test_classifier_error_keeps_running_as_undetermined(self):
        def boom(frame, boxes):
            raise RuntimeError('x')
        s = session(); s.frames += 1
        fruits, _ = s.process(FRAME, [], fake_yolo([[10, 10, 60, 60]], [1], [0]), ripeness=boom)
        self.assertIsNone(fruits[0]['ripe'])
        counts = _ripeness_counts(list(s.tracks.values()), True)
        self.assertEqual((counts['undetermined'], counts['yolo_ripe']), (1, 1))

    def test_later_frame_classifies_so_not_undetermined(self):
        s = session()
        for k in (None, 'unripe'):
            s.frames += 1
            s.process(FRAME, [], fake_yolo([[10, 10, 60, 60]], [1], [1]), ripeness=lambda fr, bx, k=k: [k])
        counts = _ripeness_counts(list(s.tracks.values()), True)
        self.assertEqual((counts['unripe'], counts['undetermined']), (1, 0))

    def test_without_classifier_no_undetermined_field_value(self):
        s = session(); s.frames += 1
        s.process(FRAME, [], fake_yolo([[10, 10, 60, 60]], [1], [0]))
        counts = _ripeness_counts(list(s.tracks.values()), False)
        self.assertEqual((counts['ripe'], counts['half_ripe'], counts['undetermined'], counts['yolo_ripe']), (1, None, None, 1))


if __name__ == '__main__':
    unittest.main()
