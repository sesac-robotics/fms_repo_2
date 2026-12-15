"""Robot-side follow decisions and independently evaluated LaserScan safety."""
from dataclasses import dataclass
from hmac import compare_digest
from math import isfinite, radians

import numpy as np

from ..sensor_fusion.path_safety import path_geometry, path_occlusion_observation, rotation_observation
from .camera_origin import capture_signature

TIMEOUT_NS = 300_000_000
PERIOD_S = 0.05
# Path-aware coverage CANDIDATE (unverified values; shadow controllers, or the motor path only when robot_node is
# started with the explicit --control-path E option, path_motion=True):
# unobserved width <= 0.10 m in the forward corridor and <= 0.03 m inside the body band |y| <= 0.055 m
# (half the 110 mm product width; footprint not yet surveyed). Occlusion-aware since unified-ai d055212.
PATH_CANDIDATE = dict(max_unobserved_m=0.10, body_half_width_m=0.055, body_max_unobserved_m=0.03)
_path_cache = [None, None]


def path_coverage(scan, safety):
    """Shared per scan between shadow controllers (the same scan object is passed to each; every controller
    still checks freshness itself). The whole rectangle up to the resume distance is examined with each
    beam's own shadow: space behind a corridor return on that beam is occluded (never free, reported
    separately) and unknown space anywhere else still counts, so a near return on one side no longer
    exempts the rest of the path as the former cut at the nearest return did."""
    if _path_cache[0] is not scan:
        _path_cache[:] = scan, path_occlusion_observation(
            scan, safety["corridor_half_width_m"], safety["forward_resume_distance_m"],
            body_half_width_m=PATH_CANDIDATE["body_half_width_m"])
    return _path_cache[1]


@dataclass(frozen=True)
class Settings:
    track_id: int
    lock_generation: int
    robot_id: str
    source_id: str
    enable_motion: bool = False
    enable_rotation: bool = False
    linear_mps: float = 0.05
    max_linear_mps: float = 0.10
    angular_radps: float = 0.15
    max_angular_radps: float = 0.25
    rotation_clearance_radius_m: float | None = None
    angular_kp: float = 0.86
    rotation_exit_deg: float = 3.0

    def __post_init__(self):
        if not (type(self.track_id) is int and self.track_id >= 0
                and type(self.lock_generation) is int and self.lock_generation >= 0
                and 0 < self.linear_mps <= self.max_linear_mps <= 0.10
                and 0 < self.angular_radps <= self.max_angular_radps <= 0.25):
            raise ValueError("Invalid target or speed settings")
        radius = self.rotation_clearance_radius_m
        if self.enable_rotation and not (radius is not None and isfinite(radius) and radius > 0):
            raise ValueError("Rotation requires a surveyed clearance radius")
        if not (isfinite(self.angular_kp) and self.angular_kp > 0
                and isfinite(self.rotation_exit_deg) and self.rotation_exit_deg > 0):
            raise ValueError("Invalid rotation gain or exit angle")


@dataclass(frozen=True)
class Decision:
    reason: str | None
    linear_x: float = 0.0
    angular_z: float = 0.0


def fresh(stamp, now):
    return type(stamp) is int and 0 <= now - stamp < TIMEOUT_NS


def age_to_ns(age_ms):
    if type(age_ms) in (int, float) and 0 <= age_ms < 300:
        return round(age_ms * 1_000_000)
    raise ValueError("Missing or expired camera age")


class FollowController:
    def __init__(self, settings, safety, origin_key=None, *, coverage_rule="angular", rotation_rule="angular",
                 path_motion=False):
        if coverage_rule not in ("angular", "path") or (coverage_rule == "path" and settings.enable_motion
                                                         and not path_motion):
            raise ValueError("The path coverage candidate drives the motor only when selected explicitly")
        if rotation_rule not in ("angular", "occlusion") or (rotation_rule == "occlusion" and settings.enable_motion):
            raise ValueError("The rotation observation candidate is for shadow controllers without motor output")
        self.coverage_rule, self.rotation_rule = coverage_rule, rotation_rule
        self.path = self.rotation_gap_deg = self.rotation_unobserved_m = None
        if settings.enable_motion and origin_key is None:
            raise ValueError("Motor output requires authentication of robot camera timestamps")
        self.settings, self.safety = settings, safety
        self.origin_key = origin_key
        self.observation = {}
        self.link_failed = False
        self.command_ns = self.camera_ns = self.camera_tick_ns = None
        self.scan = None
        self.scan_tick_ns = None
        self.scan_fault = None
        self.front = self.left = self.right = self.rotation_clearance = None
        self.coverage = self.rotation_clear = False
        self.blocked = True
        self.rotating = False
        if settings.rotation_exit_deg >= safety["bearing_deadband_deg"]:
            raise ValueError("Rotation exit must be inside the forward deadband")

    def receive(self, observation, started_ns, received_ns):
        self.observation = observation or {}
        self.link_failed = observation is None
        self.command_ns = started_ns if observation is not None else None
        self.camera_ns = self.camera_tick_ns = None
        observation = self.observation
        stamp = observation.get("camera_capture_ns")
        try:
            if (not isinstance(stamp, str) or not stamp.isascii() or not stamp.isdecimal()
                    or len(stamp) > 20 or observation.get("camera_clock_domain") != "unix_realtime_ns"):
                return
            signature = observation.get("camera_capture_signature")
            if self.origin_key is not None and (
                not isinstance(signature, str) or not signature.isascii() or
                not compare_digest(signature, capture_signature(self.origin_key, self.settings.robot_id, int(stamp)))
            ):
                return
            source_age = max(age_to_ns(observation.get("camera_observation_age_ms")),
                             age_to_ns(observation.get("camera_receive_age_ms")))
            # The snapshot was computed after the request began. Using the start
            # as its time of evaluation includes the entire round trip.
            self.camera_ns = int(stamp)
            self.camera_tick_ns = started_ns - source_age
            if not fresh(started_ns, received_ns):
                self.command_ns = None
        except ValueError:
            return

    def receive_scan(self, scan, tick_ns, fault=None):
        """fault names why the caller could not build a scan (for example the TF lookup failed)."""
        self.scan = self.scan_tick_ns = self.path = self.rotation_gap_deg = self.rotation_unobserved_m = None
        self.front = self.left = self.right = self.rotation_clearance = None
        self.coverage = self.rotation_clear = False
        self.scan_fault = (fault or "local_scan_unavailable" if scan is None else
                           "local_scan_invalid" if not scan.valid() else
                           "local_tf_unavailable" if scan.base_from_scan is None else
                           "local_scan_stale" if not fresh(scan.stamp_ns, scan.receive_ns) else None)
        if self.scan_fault:
            self.blocked = True
            return
        self.scan = scan
        self.scan_tick_ns = tick_ns - (scan.receive_ns - scan.stamp_ns)
        distances, self.coverage, _, (azimuths, good, ranges, clearances, supply, _) = path_geometry(
            scan, self.safety)
        if self.coverage_rule == "path":
            self.path = path_coverage(scan, self.safety)
            self.coverage = bool(supply and self.path["max_unobserved_m"] <= PATH_CANDIDATE["max_unobserved_m"]
                                 and self.path["body_max_unobserved_m"] <= PATH_CANDIDATE["body_max_unobserved_m"])
        if not self.coverage:
            self.scan_fault = "local_path_unobserved" if supply else "local_scan_invalid"
        self.front, self.left, self.right = distances
        if not self.coverage or (self.front is not None and self.front <= self.safety["forward_stop_distance_m"]):
            self.blocked = True
        elif self.front is None or self.front >= self.safety["forward_resume_distance_m"]:
            self.blocked = False
        radius = self.settings.rotation_clearance_radius_m
        if radius is not None and good.any():
            bearings = np.sort(azimuths[good])
            gap = np.diff(np.r_[bearings, bearings[0] + 360]).max()
            offset = np.linalg.norm(scan.base_from_scan[:2, 3])
            self.rotation_clearance = float(clearances.min())
            self.rotation_gap_deg = float(gap)
            if self.rotation_rule == "occlusion":
                # Shadow candidate: instead of any 360-degree beam gap, the circles the turn sweeps (up to the
                # radius) must be observed. A beam observes up to its return; +inf observes nothing. The
                # widest unobserved arc must stay within the body-band limit already used for the path.
                self.rotation_unobserved_m = rotation_observation(scan, radius)["max_unobserved_arc_m"]
                observed = self.rotation_unobserved_m <= PATH_CANDIDATE["body_max_unobserved_m"]
            else:
                observed = gap <= self.safety["max_forward_gap_deg"]
            self.rotation_clear = bool(
                observed
                and scan.range_max >= radius + offset
                and not np.any(np.isfinite(ranges) & (ranges < scan.range_min))
                and self.rotation_clearance > radius
            )

    def lidar_fault(self, tick_ns, wall_ns):
        """None when the local scan may gate forward motion, else the first failing condition."""
        fault = (self.scan_fault or "local_scan_unavailable" if self.scan is None else
                 "local_scan_stale" if not (fresh(self.scan.stamp_ns, wall_ns) and fresh(self.scan_tick_ns, tick_ns))
                 else None if self.coverage else self.scan_fault)
        if fault:
            self.blocked = True
        return fault

    def lidar_valid(self, tick_ns, wall_ns):
        return self.lidar_fault(tick_ns, wall_ns) is None

    def camera_valid(self, tick_ns, wall_ns):
        return (self.observation.get("camera_valid") is True
                and fresh(self.camera_ns, wall_ns) and fresh(self.camera_tick_ns, tick_ns))

    def decide(self, tick_ns, wall_ns):
        result = self._decide(tick_ns, wall_ns)
        if result.reason not in (None, "hold"):
            self.rotating = False
        return result

    def _decide(self, tick_ns, wall_ns):
        data, cfg = self.observation, self.settings
        local_lidar_fault = self.lidar_fault(tick_ns, wall_ns)
        if self.link_failed:
            return Decision("communication_unavailable")
        if not fresh(self.command_ns, tick_ns):
            return Decision("command_timeout")
        if (data.get("robot_id"), data.get("source_id"), data.get("source_mode")) != (
                cfg.robot_id, cfg.source_id, "mjpeg_lidar"):
            return Decision("unexpected_source")
        if data.get("target_locked") is not True:
            return Decision("target_unlocked")
        if (type(data.get("track_id")) is not int or type(data.get("lock_generation")) is not int
                or (data["track_id"], data["lock_generation"]) != (cfg.track_id, cfg.lock_generation)):
            return Decision("target_lock_mismatch")
        if data.get("playing") is not True:
            return Decision("session_not_running")
        if not self.camera_valid(tick_ns, wall_ns):
            return Decision("camera_stale_or_invalid")
        if data.get("target_visible") is not True or data.get("target_state") != "TRACKING":
            return Decision("target_lost")
        if local_lidar_fault:
            return Decision(local_lidar_fault)
        if self.blocked:
            stop = self.front is not None and self.front <= self.safety["forward_stop_distance_m"]
            return Decision("local_obstacle_detected" if stop else "local_forward_hysteresis")
        bearing = data.get("target_bearing_deg")
        if (data.get("bearing_valid") is not True or type(bearing) not in (float, int)
                or not -90 < bearing < 90):
            return Decision("bearing_invalid")
        intent = data.get("following_intent")
        if intent == "STOP":
            reason = data.get("decision_reason")
            return Decision(reason if isinstance(reason, str) and reason else "upstream_stop")
        expected = ("FORWARD" if abs(bearing) <= self.safety["bearing_deadband_deg"] else
                    "HOLD" if abs(bearing) < self.safety["rotate_threshold_deg"] else
                    "ROTATE_LEFT" if bearing > 0 else "ROTATE_RIGHT")
        if intent != expected:
            return Decision("inconsistent_intent")
        if cfg.enable_rotation:
            if abs(bearing) > self.safety["bearing_deadband_deg"]:
                self.rotating = True
            elif abs(bearing) <= cfg.rotation_exit_deg:
                self.rotating = False
            if self.rotating:
                if not self.rotation_clear:
                    return Decision("rotation_clearance_unavailable")
                limit = min(cfg.angular_radps, cfg.max_angular_radps)
                angular = max(-limit, min(limit, cfg.angular_kp * radians(bearing)))
                return Decision(None, angular_z=angular)
        if intent == "HOLD":
            return Decision("hold")
        if intent == "FORWARD" and abs(bearing) <= self.safety["bearing_deadband_deg"]:
            return Decision(None, linear_x=cfg.linear_mps)
        direction = 1 if bearing > 0 else -1
        if (intent == ("ROTATE_LEFT" if direction > 0 else "ROTATE_RIGHT")
                and abs(bearing) >= self.safety["rotate_threshold_deg"]):
            if not cfg.enable_rotation:
                return Decision("rotation_disabled")
            if not self.rotation_clear:
                return Decision("rotation_clearance_unavailable")
            return Decision(None, angular_z=direction * cfg.angular_radps)
        return Decision("inconsistent_intent")
