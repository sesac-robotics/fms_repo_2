"""Path-aware coverage candidate (shadow only): unobserved width inside the forward path, never +inf as free.

Run from a prepared runtime: python -B -m unittest discover -s experiments/person_following/robot_control \
-p test_path_observation.py
"""
from math import pi
import unittest

import numpy as np

from person_following.sensor_fusion.path_safety import path_geometry, path_observation, rotation_observation
from person_following.sensor_fusion.scan import Scan
from person_following.settings import PACKAGE, read_yaml

SAFETY = read_yaml(PACKAGE / "control.yaml")["spatial"]["vision_safety"]
BINS = 720
ANGLES = -pi + np.arange(BINS) * 2 * pi / BINS
# mate1 base_link <- rplidar_link: yaw 180 degrees, 17 mm behind and 97 mm above base_link
MATE1 = np.array([[-1., 0, 0, -0.017], [0, -1, 0, 0], [0, 0, 1, 0.097], [0, 0, 0, 1]])


def scan(ranges, base=MATE1):
    return Scan(1, "rplidar_link", -pi, 2 * pi / BINS, 0.05, 40.0, 0.1, 0.0, tuple(ranges), 1, 0., base_from_scan=base)


def base_azimuth(base=MATE1):
    rays = np.column_stack((np.cos(ANGLES), np.sin(ANGLES))) @ base[:2, :2].T
    return np.degrees(np.arctan2(rays[:, 1], rays[:, 0]))


def room(*wedges, distance=2.0):
    ranges = np.full(BINS, distance)
    az = base_azimuth()
    for lo, hi in wedges:
        ranges[(az > lo) & (az < hi)] = np.inf
    return ranges


def observe(ranges):
    return path_observation(scan(ranges), SAFETY["corridor_half_width_m"], SAFETY["forward_resume_distance_m"],
                            body_half_width_m=0.055)


class PathObservationTests(unittest.TestCase):
    def test_open_room_is_fully_observed(self):
        out = observe(room())
        self.assertLess(out["max_unobserved_m"], 0.02)

    def test_the_mate1_gap_is_about_seven_centimetres_at_the_corridor_edge(self):
        # Field case: no return between +15 and +22 degrees; the deployed 6-degree rule fails it.
        ranges = room((15., 22.))
        self.assertFalse(path_geometry(scan(ranges), SAFETY)[1])
        out = observe(ranges)
        self.assertGreater(out["max_unobserved_m"], 0.05)
        self.assertLess(out["max_unobserved_m"], 0.08)
        self.assertLess(out["body_max_unobserved_m"], 0.03)

    def test_infinity_is_never_free_space(self):
        self.assertAlmostEqual(observe(np.full(BINS, np.inf))["max_unobserved_m"], 0.40)
        self.assertGreater(observe(room((-10., 10.)))["max_unobserved_m"], 0.15)

    def test_returns_below_the_minimum_or_above_the_maximum_observe_nothing(self):
        self.assertAlmostEqual(observe(np.full(BINS, 0.01))["max_unobserved_m"], 0.40)
        self.assertAlmostEqual(observe(np.full(BINS, 50.))["max_unobserved_m"], 0.40)

    def test_space_behind_a_return_stays_unobserved(self):
        ranges = room()
        az = base_azimuth()
        ranges[np.abs(az) < 8] = 0.5          # something 0.5 m ahead hides what is behind it
        self.assertGreater(observe(ranges)["max_unobserved_m"], 0.10)

    def test_a_wide_side_wedge_only_matters_next_to_the_robot(self):
        # 40-60 degrees leaves the 0.20 m corridor by x = 0.24 m and never crosses the 0.055 m body band
        # beyond x = 0.05 m; the corridor rectangle still counts its near-field part.
        out = observe(room((40., 60.)))
        self.assertLess(out["at_x_m"], 0.25)
        self.assertLess(out["body_max_unobserved_m"], 0.04)
        self.assertLess(observe(room((70., 89.)))["body_max_unobserved_m"], 0.04)


class RotationObservationTests(unittest.TestCase):
    def test_open_room_and_a_small_gap(self):
        self.assertLess(rotation_observation(scan(room()), 0.10)["max_unobserved_arc_m"], 0.005)
        arc = rotation_observation(scan(room((15., 22.))), 0.10)["max_unobserved_arc_m"]
        self.assertGreater(arc, 0.008)
        self.assertLess(arc, 0.02)

    def test_no_returns_leaves_the_whole_circle_unobserved(self):
        out = rotation_observation(scan(np.full(BINS, np.inf)), 0.10)
        self.assertAlmostEqual(out["max_unobserved_arc_m"], 2 * pi * 0.10)


if __name__ == "__main__":
    unittest.main()
