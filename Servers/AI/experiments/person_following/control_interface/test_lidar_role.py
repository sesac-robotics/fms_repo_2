"""AI LiDAR role: "gate" (original dual check) versus "diagnostic" (robot LiDAR is the only path gate).

Run from a prepared runtime: python -B -m unittest discover -s experiments/person_following/control_interface \
-p test_lidar_role.py
"""
from math import pi
from time import monotonic_ns, time_ns
from types import SimpleNamespace
import unittest

import numpy as np

from person_following.robot_control.controller import FollowController, Settings
from person_following.sensor_fusion.scan import Scan
from person_following.sensor_fusion.vision_safety import VisionSafety
from person_following.settings import PACKAGE, read_yaml

SAFETY = read_yaml(PACKAGE / "control.yaml")["spatial"]["vision_safety"]
BINS = 720


def scan(front=3.0, transforms=True):
    ranges = np.full(BINS, 3.0)
    angles = -pi + np.arange(BINS) * 2 * pi / BINS
    ranges[np.abs(angles) < np.radians(3)] = front
    eye = np.eye(4)
    return Scan(time_ns(), "rplidar_link", -pi, 2 * pi / BINS, 0.05, 40.0, 0.1, 0.0, tuple(ranges), time_ns(),
                monotonic_ns() / 1e9, camera_from_scan=eye if transforms else None,
                base_from_scan=eye if transforms else None)


class Buffer:
    def __init__(self):
        self.scan, self.lidar_age, self.camera_age = None, 40., 40.

    def recent_scan(self, now):
        return self.scan

    def ages(self, stamp, now):
        return 0., self.lidar_age if self.scan is not None and stamp == self.scan.stamp_ns else self.camera_age


def vision(role):
    buffer = Buffer()
    calibration = SimpleNamespace(k=np.array([[500., 0, 320], [0, 500., 240], [0, 0, 1]]), d=np.zeros(5))
    video = SimpleNamespace(fusion=SimpleNamespace(cfg=dict(max_scan_age_ms=300, same_robot_clock=True,
                                                            max_camera_age_ms=300), calibration=calibration),
                            buffer=buffer)
    return VisionSafety(video, dict(SAFETY, lidar_role=role)), buffer


def tracked(state="TRACKING"):
    return dict(locked_track_id=15, locked_target_id=14, track_id=15 if state == "TRACKING" else None,
                target_state=state, target_visible=state == "TRACKING", bbox=[300, 100, 340, 400],
                camera_capture_ns=str(time_ns()), camera_clock_domain="unix_realtime_ns")


def snap(safety, data=None):
    now = monotonic_ns() / 1e9
    return safety.snapshot(data or tracked(), now, now - 0.01, running=True, camera_ended=False)


class LidarRoleTests(unittest.TestCase):
    def test_default_configuration_keeps_the_original_gate(self):
        self.assertEqual(SAFETY.get("lidar_role", "gate"), "gate")
        self.assertEqual(VisionSafety(None, {k: v for k, v in SAFETY.items() if k != "lidar_role"}).lidar_role,
                         "gate")

    def test_unknown_role_is_rejected(self):
        with self.assertRaises(ValueError):
            VisionSafety(None, dict(SAFETY, lidar_role="off"))

    def test_both_roles_agree_when_the_ai_lidar_is_valid_and_clear(self):
        for role in ("gate", "diagnostic"):
            safety, buffer = vision(role)
            buffer.scan = scan()
            out = snap(safety)
            self.assertEqual((out["following_intent"], out["lidar_valid"], out["lidar_role"]),
                             ("FORWARD", True, role))
            self.assertAlmostEqual(out["target_bearing_deg"], 0., places=6)

    def test_gate_stops_on_stale_ai_lidar(self):
        safety, buffer = vision("gate")
        buffer.scan = scan()
        snap(safety)
        buffer.lidar_age = 400.
        out = snap(safety)
        self.assertEqual((out["following_intent"], out["decision_reason"], out["watchdog_status"]),
                         ("STOP", "stale_lidar", "STOP"))

    def test_diagnostic_reports_stale_ai_lidar_without_stopping(self):
        safety, buffer = vision("diagnostic")
        buffer.scan, buffer.lidar_age = scan(), 400.
        out = snap(safety)
        self.assertEqual((out["following_intent"], out["decision_reason"]), ("FORWARD", None))
        self.assertEqual((out["lidar_valid"], out["safety_reason"], out["lidar_gates_intent"]),
                         (False, "stale_lidar", False))
        self.assertEqual(out["safety_state"], "UNKNOWN")

    def test_diagnostic_reports_an_ai_obstacle_without_stopping(self):
        safety, buffer = vision("diagnostic")
        buffer.scan = scan(front=0.5)
        out = snap(safety)
        self.assertEqual(out["following_intent"], "FORWARD")
        self.assertEqual((out["obstacle_detected"], out["forward_blocked"], out["safety_reason"]),
                         (True, True, "obstacle_in_forward_path"))

    def test_diagnostic_never_invents_a_camera_transform(self):
        safety, buffer = vision("diagnostic")
        buffer.scan = scan(transforms=False)
        out = snap(safety)
        self.assertEqual((out["following_intent"], out["decision_reason"], out["bearing_valid"]),
                         ("STOP", "camera_bearing_unavailable", False))

    def test_diagnostic_still_stops_on_camera_and_target_loss(self):
        safety, buffer = vision("diagnostic")
        buffer.scan = scan()
        buffer.camera_age = 400.
        self.assertEqual(snap(safety)["decision_reason"], "camera_unavailable")
        buffer.camera_age = 40.
        out = snap(safety, tracked("LOST"))
        self.assertEqual((out["following_intent"], out["decision_reason"]), ("STOP", "target_lost"))

    def test_gate_also_reports_the_lidar_free_intent_for_the_shadow_comparison(self):
        safety, buffer = vision("gate")
        buffer.scan = scan()
        snap(safety)
        buffer.lidar_age = 400.
        out = snap(safety)
        self.assertEqual((out["following_intent"], out["decision_reason"]), ("STOP", "stale_lidar"))
        self.assertEqual((out["vision_following_intent"], out["vision_decision_reason"]), ("FORWARD", None))
        buffer.lidar_age, buffer.scan = 40., scan(front=0.5)
        out = snap(safety)
        self.assertEqual((out["following_intent"], out["vision_following_intent"]), ("STOP", "FORWARD"))
        buffer.camera_age = 400.
        out = snap(safety)
        self.assertEqual((out["vision_following_intent"], out["vision_decision_reason"]),
                         ("STOP", "camera_unavailable"))
        buffer.camera_age = 40.
        out = snap(safety, tracked("LOST"))
        self.assertEqual((out["vision_following_intent"], out["vision_decision_reason"]), ("STOP", "target_lost"))


class RobotStillGatesTests(unittest.TestCase):
    def test_a_diagnostic_forward_intent_without_a_local_scan_is_stopped_by_the_robot(self):
        data = dict(robot_id="mate1", source_id="mate1-fusion", source_mode="mjpeg_lidar", target_locked=True,
                    track_id=14, lock_generation=0, playing=True, camera_valid=True,
                    camera_capture_ns=str(time_ns()), camera_clock_domain="unix_realtime_ns",
                    camera_observation_age_ms=20., camera_receive_age_ms=20., target_state="TRACKING",
                    target_visible=True, bearing_valid=True, target_bearing_deg=0., following_intent="FORWARD",
                    lidar_valid=False, lidar_gates_intent=False)
        controller = FollowController(Settings(14, 0, "mate1", "mate1-fusion"), SAFETY)
        tick = monotonic_ns()
        controller.receive(data, tick - 1_000_000, tick)
        self.assertEqual(controller.decide(monotonic_ns(), time_ns()).reason, "local_scan_unavailable")


if __name__ == "__main__":
    unittest.main()
