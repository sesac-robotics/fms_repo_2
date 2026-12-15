import unittest
import numpy as np
from ncnn_adapter import preprocess, decode_end2end, decode_yolo26_raw, DirectNCNN


class DecoderTests(unittest.TestCase):
    def test_measured_raw_head_nms(self):
        raw = np.zeros((84, 2100), dtype=np.float32)
        raw[:4, :2] = np.array([[160,160],[160,160],[100,100],[100,100]])
        raw[4, :2] = [.9,.8]
        decoded = decode_yolo26_raw(raw, (320,320,1,1,0,0))
        self.assertEqual(len(decoded), 1)
        self.assertAlmostEqual(decoded[0]['confidence'], .9)
        raw[4, 0] = np.nan
        with self.assertRaises(ValueError): decode_yolo26_raw(raw, (320,320,1,1,0,0))
    def test_letterbox_and_inverse(self):
        frame = np.zeros((100, 200, 3), dtype=np.uint8)
        frame[:] = [0, 0, 255]
        tensor, geometry = preprocess(frame)
        self.assertEqual(tensor.shape, (3, 320, 320))
        self.assertEqual(tensor.dtype, np.float32)
        self.assertTrue(tensor.flags.c_contiguous)
        self.assertEqual(tensor[0, 160, 160], 1.)
        self.assertAlmostEqual(float(tensor[0, 0, 0]), 114/255)
        detections = decode_end2end(np.array([[0, 80, 320, 240, .9, 0]]), geometry)
        self.assertEqual(detections[0]['bbox_xyxy'], [0., 0., 1., 1.])

    def test_filter_and_clip(self):
        geometry = (320, 320, 1., 1., 0, 0)
        rows = np.array([[-10, -10, 330, 330, .9, 0], [0, 0, 1, 1, .1, 0],
                         [0, 0, 1, 1, .9, 1], [2, 2, 1, 1, .9, 0]])
        self.assertEqual(len(decode_end2end(rows, geometry)), 1)
        self.assertEqual(decode_end2end(rows, geometry)[0]['bbox_xyxy'], [0., 0., 1., 1.])
        self.assertEqual(decode_end2end(np.empty((0, 6)), geometry), [])

    def test_reject_unknown_contract_and_bad_values(self):
        geometry = (320, 320, 1., 1., 0, 0)
        for rows in (np.zeros((84, 2100)), np.zeros((1, 2, 6)),
                     np.array([[0, 0, 10, 10, np.nan, 0]]),
                     np.array([[0, 0, 10, 10, .9, .5]]),
                     np.array([[0, 0, 10, 10, 2., 0]])):
            with self.assertRaises(ValueError): decode_end2end(rows, geometry)
        with self.assertRaises(ValueError): preprocess(np.zeros((3, 3), dtype=np.uint8))
        with self.assertRaises(ValueError): DirectNCNN('missing', 'missing', 'in0', 'out0')


if __name__ == '__main__':
    unittest.main()
