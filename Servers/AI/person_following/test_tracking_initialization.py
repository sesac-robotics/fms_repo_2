"""CPU regressions with fixed detections and embeddings. No models are loaded."""

import unittest

import numpy as np

from .pipeline import Following
from .settings import load_settings
from .video import Frame
from pipeline import Target


PERSON = dict(index=0, bbox=[12, 10, 32, 65], confidence=.95)
OTHER = dict(index=0, bbox=[74, 10, 96, 65], confidence=.95)
ANCHOR = np.array([[1., 0.]], dtype=np.float32)


class FixedEmbeddings:
    def encode(self, image, detections):
        vectors = np.array([[1., 0.] if d["bbox"][0] < 50 else [0., 1.]
                            for d in detections], dtype=np.float32) if detections else None
        return vectors, dict(reid_ms=0., reid_forward_ms=0., reid_crops=len(detections),
                             reid_calls=int(bool(detections)))


class TrackingInitializationTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_settings()
        self.cfg["reid_execution"]["mode"] = "hybrid"
        self.image = np.zeros((80, 112, 3), dtype=np.uint8)

    def following(self, seed=None):
        return Following(FixedEmbeddings(), self.cfg, "test", seed=seed)

    def process(self, following, index, *detections):
        frame = Frame(index, index / 10., self.image, 0., 0.)
        return following.process(frame, detection_result=(list(detections), {}))

    def assert_uninitialized(self, result):
        self.assertEqual(result["target_state"], "UNINITIALIZED")
        self.assertFalse(result["target_visible"])
        self.assertIsNone(result["track_id"])
        self.assertIsNone(result["candidate"])
        self.assertIsNone(result["last_seen"])

    def test_direct_seed_requires_association_and_never_becomes_recovery(self):
        later_track = dict(track_id=7, detection_index=0, bbox=OTHER["bbox"])
        for appearance in (False, True):
            for private in ({}, {0: None}):
                with self.subTest(appearance=appearance, private=private):
                    target = Target((0, 0), self.cfg["policy"], appearance)
                    vectors = ANCHOR if appearance else None
                    result = target.step(0, [PERSON], [], private, vectors)
                    self.assertEqual(result["state"], "UNINITIALIZED")
                    self.assertIsNone(result["target"])
                    self.assertIsNone(target.lock_id)
                    self.assertIsNone(target.anchor)
                    for index in (1, 2, 3):
                        result = target.step(index, [OTHER], [later_track], {0: 7}, vectors)
                        self.assertEqual(result["state"], "UNINITIALIZED")
                        self.assertIsNone(result["candidate"])

    def test_direct_seed_can_lock_private_id_zero_without_public_track(self):
        target = Target((0, 0), self.cfg["policy"], True)
        result = target.step(0, [PERSON], [], {0: 0}, ANCHOR)
        self.assertEqual(result["state"], "TRACKING")
        self.assertEqual(result["event"], "initialized")
        self.assertEqual(result["target"]["track_id"], 0)
        np.testing.assert_array_equal(target.anchor, ANCHOR[0])

    def test_direct_seed_frame_skipped_does_not_attempt_recovery(self):
        target = Target((0, 0), self.cfg["policy"], True)
        result = target.step(1, [OTHER], [], {}, ANCHOR)
        self.assertEqual(result["state"], "UNINITIALIZED")
        self.assertIsNone(result["candidate"])

    def test_stored_seed_match_without_track_stays_uninitialized(self):
        following = self.following(dict(frame=0, bbox=PERSON["bbox"]))
        # A fresh box below the existing new-track threshold receives no association.
        result = self.process(following, 0, dict(PERSON, confidence=.60))
        self.assertEqual(following.sample[4], {})
        self.assert_uninitialized(result)
        self.assertEqual(result["seed_status"], "matched_without_association")
        self.assertIn("initialization", result["reid"]["trigger_reasons"])
        for index in (1, 2, 3):
            result = self.process(following, index, OTHER)
            self.assertIn(0, following.sample[4])
            self.assert_uninitialized(result)
            self.assertEqual(result["seed_status"], "matched_without_association")
            self.assertEqual(result["reid"]["trigger_reasons"], [])
        # An explicit selection is available after the failed stored seed.
        selected = following.initialize(3, 0)
        self.assertEqual(selected["seed_status"], "manually_selected")
        self.assertEqual(selected["bbox"], OTHER["bbox"])

    def test_valid_stored_seed_triggers_hybrid_and_other_person_is_not_selected(self):
        following = self.following(dict(frame=0, bbox=PERSON["bbox"]))
        result = self.process(following, 0, PERSON)
        self.assertEqual(result["seed_status"], "matched_by_iou")
        self.assertEqual(result["event"], "initialized")
        self.assertEqual(result["track_id"], following.sample[4][0])
        self.assertIn("initialization", result["reid"]["trigger_reasons"])
        np.testing.assert_array_equal(following.target.anchor, ANCHOR[0])
        for index in (1, 2, 3):
            result = self.process(following, index, OTHER)
            self.assertEqual(result["target_state"], "LOST")
            self.assertFalse(result["target_visible"])
            self.assertIsNone(result["candidate"])

    def test_ambiguous_stored_seed_does_not_fall_back_to_associated_box(self):
        following = self.following(dict(frame=0, bbox=PERSON["bbox"]))
        result = self.process(following, 0, PERSON,
                              dict(PERSON, index=1, confidence=.6))
        self.assert_uninitialized(result)
        self.assertEqual(result["seed_status"], "unmatched_or_ambiguous")
        self.assertEqual(result["reid"]["trigger_reasons"], [])

    def test_manual_requires_association_and_reset_allows_new_choice(self):
        following = self.following()
        self.process(following, 0, dict(PERSON, confidence=.60),
                     dict(OTHER, index=1))
        self.assertNotIn(0, following.sample[4])
        with self.assertRaisesRegex(ValueError, "track association"):
            following.initialize(0, 0)
        self.assertIsNone(following.target.initial)
        self.assertEqual(following.reid_calls, 0)
        result = following.initialize(0, 1)
        self.assertEqual(result["seed_status"], "manually_selected")
        self.assertEqual(result["event"], "initialized")
        self.assertEqual(result["track_id"], following.sample[4][1])
        self.assertIn("initialization", result["reid"]["trigger_reasons"])
        with self.assertRaisesRegex(ValueError, "must be reset"):
            following.initialize(0, 1)
        following.reset_target()
        self.assertIsNone(following.target.initial)
        self.assertIsNone(following.target.anchor)
        with self.assertRaisesRegex(ValueError, "Frame expired"):
            following.initialize(0, 1)
        result = self.process(following, 1, OTHER)
        self.assert_uninitialized(result)
        self.assertEqual(result["seed_status"], "manual_pending")
        self.assertEqual(following.initialize(1, 0)["event"], "initialized")
