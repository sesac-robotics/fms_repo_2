import threading
import time
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from facility_defect.contracts import Detection
from facility_defect.inspection import InspectionSession, InspectionSettings
from facility_defect.inspection_sources import video_frames, webcam_frames


class Detector:
    names = {0: "crack", 1: "mold"}
    rows = ()

    def predict(self, frame):
        return list(self.rows)


class InspectionTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.detector = Detector()
        self.session = InspectionSession(temp.name, detector=self.detector)
        self.image = np.full((120, 180, 3), 225, np.uint8)
        self.crack = Detection(0, "crack", 0.5, [20, 20, 60, 85])
        self.mold = Detection(1, "mold", 0.8, [95, 40, 155, 100])

    def feed(self, index, *rows):
        self.detector.rows = rows
        return self.session.process_frame(self.image, index, index / 4)

    def test_live_confirmation_update_separate_results_and_interrupt(self):
        self.feed(0, self.crack, self.mold)
        self.assertEqual(self.session.snapshot()["defects"], [])
        _, confirmed = self.feed(1, self.crack, self.mold)
        self.assertEqual(len(confirmed), 2)
        self.assertEqual(confirmed, self.session.snapshot()["defects"])
        before, mold = confirmed
        self.assertNotEqual(before["defect_id"], before["track_id"])
        self.assertNotEqual(before["defect_id"], mold["defect_id"])
        strong = Detection(0, "crack", 0.9, self.crack.bbox_xyxy)
        self.assertEqual(self.feed(2, strong, self.mold)[1], [])
        result = self.session.finish("interrupted")
        self.assertEqual(result["status"], "interrupted")
        after = result["defects"][0]
        self.assertEqual(after["defect_id"], before["defect_id"])
        self.assertEqual(after["frame_index"], 2)
        self.assertEqual(after["observation_count"], 3)
        self.assertEqual(after["first_observed_s"], 0)
        self.assertEqual(after["last_observed_s"], 0.5)
        self.assertEqual(result["metrics"]["defects_saved"], 2)
        for record in (before, after, mold):
            for photo in record["representative_photos"].values():
                self.assertIsNotNone(cv2.imread(str(self.session.path / photo)))

    def test_empty_and_duplicate_frame_index(self):
        self.feed(0)
        with self.assertRaises(ValueError):
            self.feed(0)
        self.feed(5)
        result = self.session.finish()
        self.assertEqual(result["defects"], [])
        self.assertEqual(result["metrics"]["frames_processed"], 2)

    def test_warmup_is_detector_only_and_confirmation_requires_elapsed_time(self):
        class WarmupDetector(Detector):
            calls = 0

            def predict(detector, frame):
                detector.calls += 1
                if detector.calls <= 3:
                    self.assertFalse(output.exists())
                return [self.crack]

        output = self.session.path / "warm_session"
        detector = WarmupDetector()
        settings = InspectionSettings(track_hold_seconds=.5, min_observation_seconds=.1, warmup_frames=3)
        session = InspectionSession(output, settings, detector=detector, warmup_frame=self.image)
        self.assertEqual(detector.calls, 3)
        self.assertEqual(session.pipeline.backends, {})
        self.assertEqual(session.snapshot()["metrics"]["frames_processed"], 0)
        self.assertEqual(list((session.path / "evidence").iterdir()), [])
        for index, timestamp in enumerate((0, .03, .07)):
            self.assertEqual(session.process_frame(self.image, index, timestamp)[1], [])
        _, confirmed = session.process_frame(self.image, 3, .1)
        self.assertEqual(len(confirmed), 1)
        self.assertEqual(confirmed[0]["observation_count"], 4)
        self.assertEqual(session.finish()["metrics"]["frames_processed"], 4)

    def test_short_occlusion_and_new_track_after_expiry(self):
        self.feed(0, self.crack)
        self.feed(1, self.crack)
        for index in (2, 3):
            self.feed(index)
        self.assertEqual(self.feed(4, self.crack)[1], [])
        self.assertEqual(self.session.snapshot()["defects"][0]["observation_count"], 3)
        for index in range(5, 18):
            self.feed(index)
        for index in range(18, 21):
            self.feed(index, self.crack)
        results = self.session.finish()["defects"]
        self.assertEqual(len(results), 2)
        self.assertNotEqual(results[0]["track_id"], results[1]["track_id"])

    def test_failed_photo_update_preserves_published_files(self):
        self.feed(0, self.crack)
        self.feed(1, self.crack)
        original = self.session.snapshot()
        strong = Detection(0, "crack", 0.9, self.crack.bbox_xyxy)
        with patch("facility_defect.inspection.cv2.imencode", return_value=(False, None)):
            with self.assertRaises(RuntimeError):
                self.feed(2, strong)
        self.assertEqual(self.session.snapshot(), original)
        failed = self.session.finish("failed", "photo encoder failure")
        self.assertEqual(failed["defects"], original["defects"])
        for filename in failed["defects"][0]["representative_photos"].values():
            self.assertTrue((self.session.path / filename).is_file())

    def test_video_sequential_and_deterministic_sampling(self):
        path = Path(self.session.path) / "test.avi"
        writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"MJPG"), 10, (180, 120))
        self.assertTrue(writer.isOpened())
        for _ in range(10):
            writer.write(self.image)
        writer.release()
        stop = threading.Event()
        all_indices = [index for _, index, _ in video_frames(path, 0, stop)]
        sampled = [index for _, index, _ in video_frames(path, 4, stop)]
        self.assertEqual(all_indices, list(range(10)))
        self.assertEqual(sampled, [0, 3, 5, 8])

    def test_webcam_consumer_can_skip_frames_and_release(self):
        image = self.image
        advance = threading.Event()
        captured = threading.Event()
        release = threading.Event()

        class Capture:
            count = 0

            def isOpened(self):
                return True

            def set(self, *_):
                return True

            def read(self):
                self.count += 1
                if self.count == 2:
                    advance.wait(timeout=2)
                if self.count == 30:
                    captured.set()
                time.sleep(0.001)
                return True, image

            def release(self):
                release.set()

        stop = threading.Event()
        with patch("facility_defect.inspection_sources.cv2.VideoCapture", return_value=Capture()):
            stream = webcam_frames("0", 0, stop)
            try:
                _, first, _ = next(stream)
                advance.set()
                self.assertTrue(captured.wait(timeout=2))
                _, second, _ = next(stream)
                self.assertGreater(second - first, 10)
            finally:
                advance.set()
                stream.close()
        self.assertTrue(release.is_set())


if __name__ == "__main__":
    unittest.main()
