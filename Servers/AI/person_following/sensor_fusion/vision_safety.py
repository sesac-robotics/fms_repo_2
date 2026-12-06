"""Independent camera bearing and LiDAR path diagnostics. No actuator interface."""
from math import atan2, degrees, isfinite

import cv2
import numpy as np


from .path_safety import path_geometry
from .scan import OPTICAL_FROM_CAMERA


# "gate": AI LiDAR validity and path blocking turn the follow intent into STOP (the original dual check).
# "diagnostic": AI LiDAR is still evaluated and reported, but the intent depends only on camera, lock and
# bearing; the robot's own LiDAR check remains the path gate. Kept selectable for comparison and rollback.
LIDAR_ROLES = ("gate", "diagnostic")


class VisionSafety:
    def __init__(self, video, settings):
        settings = dict(settings)
        self.lidar_role = settings.pop("lidar_role", "gate")
        if self.lidar_role not in LIDAR_ROLES:
            raise ValueError("Invalid vision safety LiDAR role")
        self.video, self.settings = video, settings
        stop, resume = (settings[k] for k in ("forward_stop_distance_m","forward_resume_distance_m"))
        if not (all(isfinite(settings[k]) and settings[k]>0 for k in settings)
                and stop<resume and settings["bearing_deadband_deg"]<settings["rotate_threshold_deg"]
                and settings["lidar_timeout_ms"] <= 300):
            raise ValueError("Invalid vision safety settings")
        self.rotation = None
        self.blocked = True
        self.last_bearing = None
        self.locked_id = None
        self.scan_key = None
        self.geometry = None

    def scan_geometry(self, scan):
        if scan.base_from_scan is None:
            return None
        base = scan.base_from_scan
        if scan.camera_from_scan is not None:
            self.rotation = (base @ np.linalg.inv(OPTICAL_FROM_CAMERA @ scan.camera_from_scan))[:3,:3]
        distances, coverage, points, _ = path_geometry(scan, self.settings)
        return distances, coverage, points

    def snapshot(self, data, now, arrival, *, running, camera_ended):
        cfg = self.video.fusion.cfg
        buffer = self.video.buffer
        settings = self.settings
        age_limit = min(cfg["max_scan_age_ms"],settings["lidar_timeout_ms"])
        stop = settings["forward_stop_distance_m"]
        resume = settings["forward_resume_distance_m"]
        scan = buffer.recent_scan(now)
        scan_age = buffer.ages(scan.stamp_ns,now) if scan else None
        scan_receive_age = (now-scan.received)*1000 if scan else None
        fresh_scan = bool(scan_age and 0 <= scan_age[1] <= age_limit and 0 <= scan_receive_age <= age_limit
                          and (cfg.get("same_robot_clock") is True or cfg.get("system_clocks_verified") is True))
        front = left = right = None
        points = []
        valid = obstacle = False
        safety_reason = "lidar_unavailable" if scan is None else "stale_lidar"
        if fresh_scan:
            if self.scan_key is not scan:
                self.geometry = self.scan_geometry(scan)
                self.scan_key = scan
            if self.geometry is None:
                safety_reason = "base_transform_unavailable"
            else:
                (front,left,right), valid, points = self.geometry
                obstacle = front is not None and front <= stop
                if obstacle or not valid:
                    self.blocked = True
                elif front is None or front >= resume:
                    self.blocked = False
                safety_reason = ("obstacle_in_forward_path" if obstacle else
                                 "insufficient_lidar_coverage" if not valid else
                                 "forward_hysteresis" if self.blocked else None)
        if not valid:
            self.blocked = True
        gates = self.lidar_role == "gate"
        if (not gates and scan is not None and scan.camera_from_scan is not None
                and scan.base_from_scan is not None):
            # The camera-to-base rotation comes from the robot's own static TF, carried with each scan and
            # checked as a rigid transform. Its age does not matter, so a stale scan may still supply it;
            # without any received transform the bearing stays unavailable (never a default mount).
            self.rotation = (scan.base_from_scan
                             @ np.linalg.inv(OPTICAL_FROM_CAMERA @ scan.camera_from_scan))[:3,:3]

        capture = data.get("camera_capture_ns")
        age = buffer.ages(int(capture),now) if capture is not None else None
        received_age = (now-arrival)*1000 if arrival is not None else None
        camera_valid = bool(age and 0 <= age[1] <= cfg["max_camera_age_ms"] and received_age is not None
                            and 0 <= received_age <= cfg["max_camera_age_ms"] and not camera_ended
                            and data.get("camera_clock_domain")=="unix_realtime_ns"
                            and (cfg.get("same_robot_clock") is True or cfg.get("system_clocks_verified") is True))
        lock = data.get("locked_track_id")
        if lock != self.locked_id:
            self.last_bearing = None
            self.locked_id = lock
        # The robot binds to the logical target, which survives a verified Re-ID recovery under a
        # new tracker ID (PF-14). Visibility still requires the current tracker association.
        target = data.get("locked_target_id", lock) if lock is not None else None
        visible = bool(lock is not None and camera_valid and data.get("target_visible")
                       and data.get("track_id")==lock and data.get("target_state")=="TRACKING")
        bearing = None
        if visible and self.rotation is not None and data.get("bbox"):
            a,b,c,d = data["bbox"]
            cal = self.video.fusion.calibration
            xy = cv2.undistortPoints(np.array([[[(a+c)/2,(b+d)/2]]],dtype=float),cal.k,cal.d)[0,0]
            ray = self.rotation@np.r_[xy,1.]
            if np.isfinite(ray).all() and ray[0]>0:
                bearing = degrees(atan2(ray[1],ray[0]))
                self.last_bearing = bearing
        def decide(use_lidar):
            if lock is None:
                return "IDLE", None
            if not running or not camera_valid:
                return "STOP", "camera_unavailable" if not camera_valid else "session_paused_or_waiting"
            if not visible:
                return "STOP", "target_lost"
            if bearing is None:
                return "STOP", "camera_bearing_unavailable"
            if use_lidar and (not valid or self.blocked):
                return "STOP", safety_reason
            if abs(bearing) >= settings["rotate_threshold_deg"]:
                return ("ROTATE_LEFT" if bearing>0 else "ROTATE_RIGHT"), "rotation_clearance_unverified"
            if abs(bearing) <= settings["bearing_deadband_deg"]:
                return "FORWARD", None
            return "HOLD", None

        intent, reason = decide(gates)
        # Shadow comparison: the intent the diagnostic role would send (no AI LiDAR), from the same inputs.
        vision_intent, vision_reason = decide(False)
        return dict(following_mode="vision_lidar_safety", diagnostic_only=True, target_locked=lock is not None,
                    target_visible=visible, target_state=data.get("target_state"), track_id=target,
                    tracker_track_id=lock,
                    target_bbox=data.get("bbox") if visible else None,
                    detection_confidence=data.get("target_detection_confidence") if visible else None,
                    target_bearing_deg=bearing, bearing_valid=bearing is not None,
                    bearing_reference="camera_ray_robot_orientation", last_seen_bearing_deg=self.last_bearing,
                    lost_direction=data.get("lost_direction"), camera_valid=camera_valid,
                    camera_observation_age_ms=age[1] if age else None,camera_receive_age_ms=received_age,
                    lidar_valid=valid,lidar_observation_age_ms=scan_age[1] if scan_age else None,
                    lidar_receive_age_ms=scan_receive_age,scan_header_ns=str(scan.stamp_ns) if scan else None,
                    inference_queue_delay_ms=data.get("inference_queue_delay_ms"),
                    front_clearance_m=front,left_clearance_m=left,right_clearance_m=right,
                    corridor_half_width_m=settings["corridor_half_width_m"],forward_stop_distance_m=stop,forward_resume_distance_m=resume,forward_blocked=self.blocked,
                    forward_allowed=intent=="FORWARD", lidar_forward_allowed=valid and not self.blocked,
                    obstacle_detected=obstacle,rotation_allowed=False,
                    lidar_role=self.lidar_role,lidar_gates_intent=gates,
                    watchdog_status="FRESH" if running and camera_valid and (valid or not gates) else "STOP",
                    safety_state="UNKNOWN" if not valid else "BLOCKED" if self.blocked else "CLEAR",
                    safety_reason=safety_reason,decision_reason=reason,following_intent=intent,
                    vision_following_intent=vision_intent,vision_decision_reason=vision_reason,
                    forward_obstacle_points=points,target_distance_m=None,target_distance_valid=False)
