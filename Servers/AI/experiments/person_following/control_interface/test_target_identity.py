"""PF-14: the followed target keeps its logical ID when Re-ID recovers it under a new tracker ID.

Run from a prepared runtime: python -B -m unittest discover -s experiments/person_following/control_interface \
-p test_target_identity.py
"""
from time import monotonic_ns, time_ns
from types import SimpleNamespace
import unittest

import numpy as np

from person_following.robot_control.controller import FollowController, Settings
from person_following.robot_control.robot_node import STOP_LATCH
from person_following.sensor_fusion.vision_safety import VisionSafety
from person_following.settings import PACKAGE, read_yaml  # also puts experiments/reid/target_tracking on the path
from pipeline import Target

POLICY = dict(retention_threshold=0.5, anchor_floor=0.3, update_threshold=0.9, similarity_margin=0.1,
              update_interval=1000, confirmation_frames=3, update_confidence=0.9, recovery_threshold=0.6,
              inference_interval=1, adaptive_size=4)
SAFETY = read_yaml(PACKAGE / "control.yaml")["spatial"]["vision_safety"]
WORKER = np.array([1., 0., 0.])
OTHER = np.array([0., 1., 0.])


def frame(person=None, track_id=None):
    """One frame with at most one detection (index 0) associated to track_id."""
    if person is None:
        return [], [], {}, np.zeros((0, 3))
    detections = [dict(index=0, bbox=[10, 10, 50, 120], confidence=0.9)]
    tracks = [dict(track_id=track_id, detection_index=0, bbox=[10, 10, 50, 120])]
    return detections, tracks, {0: track_id}, person[None, :]


class LogicalTargetTests(unittest.TestCase):
    def locked(self):
        target = Target((0, 0), POLICY, appearance=True)
        result = target.step(0, *frame(WORKER, 14))
        self.assertEqual((result["event"], target.lock_id, target.target_id), ("initialized", 14, 14))
        target.step(1, *frame())
        self.assertEqual(target.state, "LOST")
        return target

    def test_verified_recovery_keeps_the_logical_target(self):
        target = self.locked()
        states = [target.step(n, *frame(WORKER, 15))["state"] for n in range(2, 2 + POLICY["confirmation_frames"])]
        self.assertEqual(states, ["RECOVERY_CANDIDATE"] * (POLICY["confirmation_frames"] - 1) + ["TRACKING"])
        self.assertEqual((target.lock_id, target.target_id), (15, 14))

    def test_unverified_person_never_becomes_the_target(self):
        target = self.locked()
        for n in range(2, 12):
            target.step(n, *frame(OTHER, 15))
        self.assertEqual(target.state, "LOST")
        self.assertEqual((target.lock_id, target.target_id), (14, 14))

    def test_recovery_needs_every_confirmation_frame(self):
        target = self.locked()
        for n in range(2, 1 + POLICY["confirmation_frames"]):
            target.step(n, *frame(WORKER, 15))
        self.assertEqual(target.state, "RECOVERY_CANDIDATE")
        target.step(10, *frame())
        self.assertEqual(target.state, "LOST")
        self.assertEqual(target.lock_id, 14)


class Buffer:
    def recent_scan(self, now):
        return None

    def ages(self, stamp, now):
        return 0., 40.


def vision():
    video = SimpleNamespace(fusion=SimpleNamespace(cfg=dict(max_scan_age_ms=300, same_robot_clock=True,
                                                            max_camera_age_ms=300)),
                            buffer=Buffer())
    return VisionSafety(video, SAFETY)


def tracked(tracker_id, state="TRACKING", target_id=14):
    return dict(locked_track_id=tracker_id, locked_target_id=target_id, track_id=tracker_id if state == "TRACKING"
                else None, target_state=state, target_visible=state == "TRACKING", bbox=[10, 10, 50, 120],
                camera_capture_ns=str(time_ns()), camera_clock_domain="unix_realtime_ns")


class VisionSafetyIdentityTests(unittest.TestCase):
    def snapshot(self, data):
        now = monotonic_ns() / 1e9
        return vision().snapshot(data, now, now - 0.01, running=True, camera_ended=False)

    def test_follow_input_carries_the_logical_target_and_the_current_tracker(self):
        out = self.snapshot(tracked(15))
        self.assertEqual((out["track_id"], out["tracker_track_id"]), (14, 15))
        self.assertTrue(out["target_visible"])

    def test_visibility_still_requires_the_current_tracker_association(self):
        data = dict(tracked(15), track_id=16)  # the selected box belongs to another tracker ID
        out = self.snapshot(data)
        self.assertFalse(out["target_visible"])
        self.assertEqual((out["following_intent"], out["decision_reason"]), ("STOP", "target_lost"))

    def test_unlocked_session_has_no_target(self):
        out = self.snapshot(dict(tracked(None), locked_target_id=None))
        self.assertEqual((out["target_locked"], out["track_id"]), (False, None))

    def test_without_a_logical_id_the_tracker_id_is_used(self):
        data = tracked(15)
        del data["locked_target_id"]
        self.assertEqual(self.snapshot(data)["track_id"], 15)


def observation(track_id, state, generation=0):
    return dict(robot_id="mate1", source_id="mate1-fusion", source_mode="mjpeg_lidar", target_locked=True,
                track_id=track_id, tracker_track_id=15, lock_generation=generation, playing=True,
                camera_valid=True, camera_capture_ns=str(time_ns()), camera_clock_domain="unix_realtime_ns",
                camera_observation_age_ms=20., camera_receive_age_ms=20., target_state=state,
                target_visible=state == "TRACKING")


class RobotDecisionTests(unittest.TestCase):
    """The deployed controller is unchanged; only the ID it receives is now the logical one."""

    def decide(self, data):
        controller = FollowController(Settings(14, 0, "mate1", "mate1-fusion"), SAFETY)
        tick = monotonic_ns()
        controller.receive(data, tick - 1_000_000, tick)
        return controller.decide(monotonic_ns(), time_ns()).reason

    def test_recovered_target_passes_the_lock_check(self):
        # The next check, local LiDAR (no scan here), is reached: the lock and target checks passed.
        self.assertEqual(self.decide(observation(14, "TRACKING")), "local_scan_unavailable")

    def test_recovery_in_progress_is_a_target_loss(self):
        self.assertEqual(self.decide(dict(observation(14, "RECOVERY_CANDIDATE"), target_visible=False)),
                         "target_lost")

    def test_a_new_lock_is_still_a_mismatch(self):
        self.assertEqual(self.decide(observation(14, "TRACKING", generation=1)), "target_lock_mismatch")
        self.assertEqual(self.decide(observation(16, "TRACKING")), "target_lock_mismatch")

    def test_loss_still_disarms_so_resuming_needs_a_new_operator_start(self):
        self.assertIn("target_lost", STOP_LATCH)
        self.assertIn("target_lock_mismatch", STOP_LATCH)


if __name__ == "__main__":
    unittest.main()
