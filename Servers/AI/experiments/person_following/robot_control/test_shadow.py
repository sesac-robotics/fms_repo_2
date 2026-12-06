"""Shadow comparison (B, C, E controllers and simulated authorities) on the same inputs as the deployed A.

Run from a prepared runtime: python -B -m unittest discover -s experiments/person_following/robot_control \
-p test_shadow.py
"""
from dataclasses import replace
from math import pi
from time import monotonic_ns, time_ns
import unittest

import numpy as np

from person_following.robot_control.controller import FollowController, Settings
from person_following.robot_control.robot_node import STOP_LATCH
from person_following.robot_control.shadow import Shadow
from person_following.sensor_fusion.scan import Scan
from person_following.settings import PACKAGE, read_yaml

SAFETY = read_yaml(PACKAGE / "control.yaml")["spatial"]["vision_safety"]
BINS = 720
ANGLES = -pi + np.arange(BINS) * 2 * pi / BINS
MATE1 = np.array([[-1., 0, 0, -0.017], [0, -1, 0, 0], [0, 0, 1, 0.097], [0, 0, 0, 1]])
SETTINGS = Settings(14, 0, "mate1", "mate1-fusion")


def field_scan(front=2.0, wedge=True):
    """mate1-like room: everything at 2 m, the +15..+22 degree no-return wedge seen in the field."""
    rays = np.column_stack((np.cos(ANGLES), np.sin(ANGLES))) @ MATE1[:2, :2].T
    az = np.degrees(np.arctan2(rays[:, 1], rays[:, 0]))
    ranges = np.full(BINS, 2.0)
    ranges[np.abs(az) < 3] = front
    if wedge:
        ranges[(az > 15) & (az < 22)] = np.inf
    now = time_ns()
    return Scan(now - 50_000_000, "rplidar_link", -pi, 2 * pi / BINS, 0.05, 40.0, 0.1, 0.0, tuple(ranges), now,
                monotonic_ns() / 1e9, base_from_scan=MATE1)


def observation(intent="STOP", reason="stale_lidar", vision="FORWARD", bearing=0.):
    return dict(robot_id="mate1", source_id="mate1-fusion", source_mode="mjpeg_lidar", target_locked=True,
                track_id=14, lock_generation=0, playing=True, camera_valid=True,
                camera_capture_ns=str(time_ns()), camera_clock_domain="unix_realtime_ns",
                camera_observation_age_ms=20., camera_receive_age_ms=20., target_state="TRACKING",
                target_visible=True, bearing_valid=True, target_bearing_deg=bearing, following_intent=intent,
                decision_reason=reason, vision_following_intent=vision, vision_decision_reason=None)


class ShadowTests(unittest.TestCase):
    def run_tick(self, scan, data, shadow=None, deployed=None):
        deployed = deployed or FollowController(SETTINGS, SAFETY)
        shadow = shadow or Shadow(SETTINGS, SAFETY)
        tick = monotonic_ns()
        for target in (deployed, shadow):
            target.receive_scan(scan, tick)
            target.receive(data, tick - 1_000_000, tick)
        proposed = deployed.decide(monotonic_ns(), time_ns())
        return shadow.step(proposed, deployed, monotonic_ns(), time_ns(), True, STOP_LATCH), shadow, deployed

    def test_each_variant_sees_its_own_inputs(self):
        record, _, _ = self.run_tick(field_scan(), observation())
        reasons = {k: v[0] for k, v in record["candidates"].items()}
        self.assertEqual(reasons, {"A": "local_path_unobserved", "B": "local_path_unobserved",
                                   "C": "stale_lidar", "E": None})
        self.assertEqual(record["candidates"]["E"][1], 0.05)
        self.assertTrue(record["path"]["coverage"])
        self.assertTrue(record["simulated_operator"])

    def test_path_variants_still_stop_for_an_obstacle_and_a_missing_vision_intent(self):
        record, _, _ = self.run_tick(field_scan(front=0.8), observation(intent="FORWARD", reason=None))
        self.assertEqual({k: v[0] for k, v in record["candidates"].items()},
                         {"A": "local_path_unobserved", "B": "local_path_unobserved",
                          "C": "local_obstacle_detected", "E": "local_obstacle_detected"})
        data = observation(intent="FORWARD", reason=None)
        del data["vision_following_intent"]                     # an AI without the shadow field
        record, _, _ = self.run_tick(field_scan(wedge=False), data)
        self.assertIsNone(record["candidates"]["C"][0])
        self.assertEqual(record["candidates"]["E"][0], "inconsistent_intent")

    def test_simulated_authorities(self):
        record, shadow, deployed = self.run_tick(field_scan(wedge=False), observation(intent="FORWARD", reason=None))
        self.assertTrue(all(a["state"] == "FOLLOW" for a in record["authority"].values()))
        record, _, _ = self.run_tick(field_scan(wedge=False), observation(intent="HOLD", reason=None, vision="HOLD",
                                                                          bearing=7.), shadow, deployed)
        states = {k: (a["state"], a["armed"], a["releases"]) for k, a in record["authority"].items()}
        self.assertEqual(states, {"A": ("DISARMED", False, 1), "D": ("HOLD", True, 0), "E": ("HOLD", True, 0),
                                  "F": ("HOLD", True, 0)})

    def test_space_behind_a_wall_in_the_stop_resume_band_is_occluded_not_unobserved(self):
        record, _, _ = self.run_tick(field_scan(front=1.05, wedge=False), observation(intent="FORWARD", reason=None))
        self.assertTrue(record["path"]["coverage"])
        self.assertEqual(record["path"]["rule"], "occlusion")
        self.assertGreater(record["path"]["cells"]["occluded"], 0)
        self.assertGreater(record["path"]["with_occluded_m"], record["path"]["unobserved_m"])

    def test_a_near_return_on_one_side_does_not_exempt_unknown_space_elsewhere(self):
        scan = field_scan(wedge=False)
        rays = np.column_stack((np.cos(ANGLES), np.sin(ANGLES))) @ MATE1[:2, :2].T
        az = np.degrees(np.arctan2(rays[:, 1], rays[:, 0]))
        ranges = np.array(scan.ranges)
        ranges[(az > 15) & (az < 25)] = 0.5                  # in the corridor, left, 0.5 m
        ranges[(az > -10) & (az < -2)] = np.inf              # no return ahead-right
        scan = replace(scan, ranges=tuple(ranges))
        record, shadow, _ = self.run_tick(scan, observation(intent="FORWARD", reason=None))
        self.assertFalse(record["path"]["coverage"])                       # the former cut at 0.47 m passed
        self.assertGreater(record["path"]["unobserved_m"], 0.10)
        self.assertEqual(shadow.controllers["E"][0].scan_fault, "local_path_unobserved")

    def rotation_tick(self, scan, bearing, vision):
        shadow = Shadow(SETTINGS, SAFETY, rotation_radius_m=0.10)
        record, _, _ = self.run_tick(scan, observation(intent="STOP", reason="stale_lidar", vision=vision,
                                                       bearing=bearing), shadow)
        return record

    def test_rotation_variant_proposes_turns_only_with_an_observed_clear_circle(self):
        self.assertNotIn("R", self.run_tick(field_scan(wedge=False), observation())[0]["candidates"])
        left = self.rotation_tick(field_scan(wedge=False), 15., "ROTATE_LEFT")
        self.assertIsNone(left["candidates"]["R"][0])
        self.assertGreater(left["candidates"]["R"][2], 0)
        self.assertEqual(left["candidates"]["E"][0], "rotation_disabled")
        self.assertTrue(left["rotation"]["clear"])
        right = self.rotation_tick(field_scan(wedge=False), -15., "ROTATE_RIGHT")
        self.assertLess(right["candidates"]["R"][2], 0)
        ahead = self.rotation_tick(field_scan(wedge=False), 0., "FORWARD")
        self.assertEqual(ahead["candidates"]["R"][1], 0.05)
        # A return inside the rotation circle, or an unobserved sector, stops the turn.
        scan = field_scan(wedge=False)
        rays = np.column_stack((np.cos(ANGLES), np.sin(ANGLES))) @ MATE1[:2, :2].T
        az = np.degrees(np.arctan2(rays[:, 1], rays[:, 0]))
        near = np.array(scan.ranges)
        near[(az > 85) & (az < 95)] = 0.06                  # beside the left wheel
        blocked = self.rotation_tick(replace(scan, ranges=tuple(near)), 15., "ROTATE_LEFT")
        self.assertEqual(blocked["candidates"]["R"][0], "rotation_clearance_unavailable")
        gap = np.array(scan.ranges)
        gap[(az > 120) & (az < 135)] = np.inf               # 15 degrees unobserved behind-left
        unseen = self.rotation_tick(replace(scan, ranges=tuple(gap)), 15., "ROTATE_LEFT")
        self.assertEqual(unseen["candidates"]["R"][0], "rotation_clearance_unavailable")

    def sector(self, lo, hi, value):
        scan = field_scan(wedge=False)
        rays = np.column_stack((np.cos(ANGLES), np.sin(ANGLES))) @ MATE1[:2, :2].T
        az = np.degrees(np.arctan2(rays[:, 1], rays[:, 0]))
        ranges = np.array(scan.ranges)
        ranges[(az > lo) & (az < hi)] = value
        return replace(scan, ranges=tuple(ranges))

    def test_observed_circle_rotation_candidate_replaces_only_the_gap_condition(self):
        # A 7.5-degree no-return sector at 2 m (the field gaps were 6-10 degrees): the existing rule refuses,
        # the swept circle of 0.10 m is still observed (unobserved arc about 1.3 cm <= 3 cm).
        small = self.rotation_tick(self.sector(120, 127.5, np.inf), 15., "ROTATE_LEFT")
        self.assertEqual(small["candidates"]["R"][0], "rotation_clearance_unavailable")
        self.assertIsNone(small["candidates"]["RO"][0])
        self.assertGreater(small["candidates"]["RO"][2], 0)
        self.assertGreater(small["rotation"]["gap_deg"], 6)
        self.assertLess(small["rotation"]["occlusion"]["unobserved_m"], 0.03)
        self.assertTrue(small["rotation"]["occlusion"]["clear"])
        # Newly allowed by the candidate, and recorded as such: a 15-degree sector leaves about 2.6 cm of the
        # circle unobserved, within the 3 cm body-band limit.
        wide15 = self.rotation_tick(self.sector(120, 135, np.inf), -15., "ROTATE_RIGHT")
        self.assertIsNone(wide15["candidates"]["RO"][0])
        self.assertLess(wide15["candidates"]["RO"][2], 0)
        # Still refused: a wider unobserved sector, a return inside the circle, no returns at all, and a
        # return below range_min; forward stops still come first.
        for scan in (self.sector(120, 145, np.inf), self.sector(85, 95, 0.06), self.sector(-181, 181, np.inf),
                     self.sector(85, 95, 0.02)):
            record = self.rotation_tick(scan, 15., "ROTATE_LEFT")
            self.assertIn(record["candidates"]["RO"][0], ("rotation_clearance_unavailable", "local_path_unobserved",
                                                          "local_scan_invalid"))
            self.assertEqual(record["candidates"]["RO"][1:], [0.0, 0.0])
        blocked = self.rotation_tick(field_scan(front=0.8, wedge=False), 15., "ROTATE_LEFT")
        self.assertEqual(blocked["candidates"]["RO"][0], "local_obstacle_detected")
        # Losing the target stops the candidate.
        shadow = Shadow(SETTINGS, SAFETY, rotation_radius_m=0.10)
        lost = observation(intent="STOP", reason="target_lost", vision="STOP", bearing=15.)
        lost["target_state"], lost["target_visible"] = "LOST", False
        record, _, _ = self.run_tick(self.sector(120, 127.5, np.inf), lost, shadow)
        self.assertEqual(record["candidates"]["RO"][0], "target_lost")

    def test_the_rotation_observation_candidate_cannot_own_motor_output(self):
        with self.assertRaises(ValueError):
            FollowController(Settings(14, 0, "mate1", "mate1-fusion", enable_motion=True, enable_rotation=True,
                                      rotation_clearance_radius_m=0.10), SAFETY, b"k" * 32,
                             rotation_rule="occlusion")

    def test_the_path_candidate_owns_motor_output_only_when_selected_explicitly(self):
        moving = Settings(14, 0, "mate1", "mate1-fusion", enable_motion=True)
        with self.assertRaises(ValueError):
            FollowController(moving, SAFETY, b"k" * 32, coverage_rule="path")
        self.assertEqual(FollowController(moving, SAFETY, b"k" * 32, coverage_rule="path",
                                          path_motion=True).coverage_rule, "path")


if __name__ == "__main__":
    unittest.main()
