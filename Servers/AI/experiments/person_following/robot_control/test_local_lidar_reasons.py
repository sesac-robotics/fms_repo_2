"""The robot's local LiDAR STOP is reported by cause; every cause still stops (and latches) as before.

Run from a prepared runtime: python -B -m unittest discover -s experiments/person_following/robot_control \
-p test_local_lidar_reasons.py
"""
from dataclasses import replace
from math import pi
from time import monotonic_ns, time_ns
import unittest

import numpy as np

from person_following.robot_control.controller import FollowController, Settings
from person_following.robot_control.robot_node import STOP_LATCH
from person_following.sensor_fusion.scan import Scan
from person_following.settings import PACKAGE, read_yaml

SAFETY = read_yaml(PACKAGE / "control.yaml")["spatial"]["vision_safety"]
BINS = 720
ANGLES = -pi + np.arange(BINS) * 2 * pi / BINS
LOCAL = {"local_scan_unavailable", "local_scan_stale", "local_scan_invalid", "local_tf_unavailable",
         "local_path_unobserved"}


def scan(front=3.0, gap_deg=None, age_ms=50., **changes):
    ranges = np.full(BINS, 3.0)
    ranges[np.abs(ANGLES) < np.radians(3)] = front
    if gap_deg is not None:
        ranges[(ANGLES > np.radians(15)) & (ANGLES < np.radians(15 + gap_deg))] = np.inf
    now = time_ns()
    base = Scan(now - round(age_ms * 1e6), "rplidar_link", -pi, 2 * pi / BINS, 0.05, 40.0, 0.1, 0.0,
                tuple(ranges), now, monotonic_ns() / 1e9, base_from_scan=np.eye(4))
    return replace(base, **changes)


def observation():
    return dict(robot_id="mate1", source_id="mate1-fusion", source_mode="mjpeg_lidar", target_locked=True,
                track_id=14, lock_generation=0, playing=True, camera_valid=True,
                camera_capture_ns=str(time_ns()), camera_clock_domain="unix_realtime_ns",
                camera_observation_age_ms=20., camera_receive_age_ms=20., target_state="TRACKING",
                target_visible=True, bearing_valid=True, target_bearing_deg=0., following_intent="FORWARD")


class LocalLidarReasonTests(unittest.TestCase):
    def setUp(self):
        self.controller = FollowController(Settings(14, 0, "mate1", "mate1-fusion"), SAFETY)

    def decide(self, *scans, fault=None, later_ms=0.):
        tick = monotonic_ns()
        for item in scans:
            self.controller.receive_scan(item, tick, fault)
        self.controller.receive(observation(), monotonic_ns() - 1_000_000, monotonic_ns())
        shift = round(later_ms * 1e6)
        return self.controller.decide(monotonic_ns() + shift, time_ns() + shift)

    def test_no_scan_yet(self):
        self.assertEqual(self.decide().reason, "local_scan_unavailable")

    def test_transform_lookup_failure_is_named(self):
        self.assertEqual(self.decide(None, fault="local_tf_unavailable").reason, "local_tf_unavailable")
        self.assertEqual(self.decide(scan(base_from_scan=None)).reason, "local_tf_unavailable")

    def test_malformed_scan(self):
        self.assertEqual(self.decide(scan(angle_increment=0.)).reason, "local_scan_invalid")

    def test_scan_too_short_ranged_or_with_impossible_returns(self):
        self.assertEqual(self.decide(scan(range_max=1.0)).reason, "local_scan_invalid")
        self.assertEqual(self.decide(scan(front=0.01)).reason, "local_scan_invalid")

    def test_stale_on_arrival_and_stale_by_decision_time(self):
        self.assertEqual(self.decide(scan(age_ms=350.)).reason, "local_scan_stale")
        self.assertEqual(self.decide(scan(age_ms=260.), later_ms=60.).reason, "local_scan_stale")

    def test_unobserved_forward_sector(self):
        self.assertEqual(self.decide(scan(gap_deg=8.)).reason, "local_path_unobserved")
        self.assertIsNone(self.decide(scan(gap_deg=4.)).reason)

    def test_obstacle_then_hysteresis_then_clear(self):
        self.assertEqual(self.decide(scan(front=0.8)).reason, "local_obstacle_detected")
        self.assertEqual(self.decide(scan(front=1.05)).reason, "local_forward_hysteresis")
        decision = self.decide(scan(front=1.2))
        self.assertEqual((decision.reason, decision.linear_x), (None, 0.05))

    def test_every_local_fault_blocks_until_the_resume_distance(self):
        self.assertIsNone(self.decide(scan(front=1.2)).reason)
        self.assertEqual(self.decide(scan(gap_deg=8.)).reason, "local_path_unobserved")
        self.assertEqual(self.decide(scan(front=1.05)).reason, "local_forward_hysteresis")

    def test_supply_and_coverage_faults_latch_like_the_former_local_lidar_invalid(self):
        self.assertLessEqual(LOCAL, STOP_LATCH)
        self.assertNotIn("local_lidar_invalid", STOP_LATCH)
        self.assertFalse({"local_obstacle_detected", "local_forward_hysteresis"} & STOP_LATCH)


if __name__ == "__main__":
    unittest.main()
