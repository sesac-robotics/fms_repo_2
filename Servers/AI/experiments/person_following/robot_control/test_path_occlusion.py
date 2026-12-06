"""Occlusion-aware path coverage candidate (shadow only): each beam's own shadow, never +inf as free.

Run from a prepared runtime: python -B -m unittest discover -s experiments/person_following/robot_control \
-p test_path_occlusion.py
"""
import unittest

import numpy as np

from person_following.sensor_fusion.path_safety import path_observation, path_occlusion_observation
from test_path_observation import BINS, SAFETY, base_azimuth, room, scan

WIDTH, LENGTH = SAFETY["corridor_half_width_m"], SAFETY["forward_resume_distance_m"]


def occl(ranges):
    return path_occlusion_observation(scan(ranges), WIDTH, LENGTH, body_half_width_m=0.055)


def clipped(ranges, front):
    return path_observation(scan(ranges), WIDTH, min(front, LENGTH), body_half_width_m=0.055)


def front_wall(ranges, x):
    """A wall across the corridor at base_link x (returns where it is nearer than the room)."""
    az = np.radians(base_azimuth())
    out = ranges.copy()
    ahead = np.cos(az) > 0.05
    d = (x + 0.017) / np.cos(az[ahead])
    out[ahead] = np.minimum(out[ahead], d)
    return out


class PathOcclusionTests(unittest.TestCase):
    def test_open_room_is_fully_observed_and_nothing_is_occluded(self):
        out = occl(room())
        self.assertLess(out["max_unobserved_m"], 0.02)
        self.assertEqual(out["cells"]["occluded"], 0)

    def test_without_occluders_it_equals_the_path_measure(self):
        ranges = room((15., 22.))
        out = occl(ranges)
        self.assertAlmostEqual(out["max_unobserved_m"], out["max_unobserved_with_occluded_m"])
        ref = path_observation(scan(ranges), WIDTH, LENGTH, body_half_width_m=0.055)
        self.assertAlmostEqual(out["max_unobserved_m"], ref["max_unobserved_m"], places=6)

    def test_space_behind_a_wall_in_the_stop_resume_band_is_occluded_not_free(self):
        out = occl(front_wall(room(), 1.003))
        self.assertLess(out["max_unobserved_m"], 0.02)
        self.assertGreater(out["max_unobserved_with_occluded_m"], 0.39)   # path_observation: all unobserved
        self.assertGreater(out["cells"]["occluded"], 60)                   # about 4 slices x 20 cells
        self.assertGreater(out["cells"]["occupied"], 0)

    def test_a_near_object_on_one_side_does_not_excuse_unknown_space_elsewhere(self):
        ranges = room()
        az = base_azimuth()
        ranges[(az > 15) & (az < 25)] = 0.5            # in the corridor, left, 0.5 m
        ranges[(az > -10) & (az < -2)] = np.inf        # no return ahead-right
        out = occl(ranges)
        self.assertGreater(out["max_unobserved_m"], 0.10)
        # Cutting the whole rectangle at the nearest return (about 0.47 m) hides most of it.
        self.assertLess(clipped(ranges, 0.47)["max_unobserved_m"], out["max_unobserved_m"])

    def test_infinity_is_never_free_or_occluded(self):
        out = occl(np.full(BINS, np.inf))
        self.assertAlmostEqual(out["max_unobserved_m"], 0.40)
        self.assertEqual(out["cells"]["free"] + out["cells"]["occluded"] + out["cells"]["occupied"], 0)

    def test_returns_outside_the_rectangle_cast_no_shadow_into_it(self):
        ranges = room()
        az = base_azimuth()
        ranges[(az > 30) & (az < 40)] = 0.5            # y about 0.29 m: outside the corridor
        out = occl(ranges)
        self.assertEqual(out["cells"]["occluded"], 0)
        self.assertGreater(out["returns_outside_path"], 0)

    def test_a_dark_object_behind_a_partial_occluder_still_counts(self):
        ranges = room()
        az = base_azimuth()
        ranges[(az > 3) & (az < 13)] = 1.05            # visible box, left part of the corridor, in the band
        ranges[(az > -8) & (az < 0)] = np.inf          # dark object beside it
        self.assertGreater(occl(ranges)["max_unobserved_m"], 0.10)


if __name__ == "__main__":
    unittest.main()
