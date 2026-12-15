"""Target observations, controller readiness, and camera-relative loss evidence."""
from collections import deque
from statistics import median


CURRENT = ("track_id","bbox","center_x","center_y","normalized_center_error","bearing_deg","image_region",
           "distance_m","distance_method","distance_invalid_reason","movement_direction","image_velocity",
           "distance_rate_m_s","range_trend")


def controls(settings, observation, *, visible, source_mode, data_age_ms, stale=False):
    desired = settings["desired_distance_m"]
    distance = observation.get("distance_m") if visible and not stale else None
    bearing = observation.get("bearing_deg") if visible and not stale else None
    range_error = distance - desired if distance is not None else None
    aligned = abs(bearing) <= settings["alignment_deadband_deg"] if bearing is not None else (
        observation.get("image_region") == "CENTER" if visible and not stale else None
    )
    if stale:
        reason = "stale_data"
    elif not visible:
        reason = "target_unavailable"
    elif source_mode == "offline":
        reason = "offline_observations"
    elif source_mode not in {"ros", "mjpeg_lidar"}:
        reason = "ros_sensor_input_required"
    elif data_age_ms is None or data_age_ms > settings["max_data_age_s"] * 1000:
        reason = "stale_data"
    elif source_mode == "mjpeg_lidar" and not observation.get("sensor_sync_valid"):
        reason = observation.get("fusion_reason") or "sensor_sync_unavailable"
    elif source_mode == "mjpeg_lidar" and not observation.get("distance_valid"):
        reason = observation.get("fusion_reason") or "measured_distance_unavailable"
    elif bearing is None:
        reason = "bearing_unavailable"
    elif distance is None or observation.get("distance_method") != "camera_lidar_fusion":
        reason = "measured_distance_unavailable"
    else:
        reason = None
    intent = "STOP"
    if reason is None:
        if not aligned:
            intent = "ALIGN"
        elif range_error > settings["distance_deadband_m"]:
            intent = "REDUCE_DISTANCE"
        else:
            intent = "HOLD"
    return dict(desired_distance_m=desired, distance_error_m=range_error,
                bearing_valid=bearing is not None, alignment_needed=None if aligned is None else not aligned,
                distance_reduction_needed=None if range_error is None else range_error > settings["distance_deadband_m"],
                control_input_valid=reason is None, control_status=intent, control_stop_reason=reason,
                data_age_ms=data_age_ms, source_mode=source_mode,
                bearing_reference=("robot_base_left_positive" if source_mode == "mjpeg_lidar"
                                   else "camera_optical_right_positive"),
                **({"control_state": "FOLLOW_READY" if reason is None else "STOP"}
                   if source_mode == "mjpeg_lidar" else {}))


class LossAnalyzer:
    def __init__(self, settings, edge_settings):
        self.settings = settings
        self.edge = edge_settings
        self.history = deque()

    def observe(self, observed):
        now = observed["timestamp"]
        if self.history and now <= self.history[-1]["timestamp"]:
            self.history.clear()
        self.history.append(observed)
        while now - self.history[0]["timestamp"] > self.settings["loss_history_s"]:
            self.history.popleft()

    def lost(self, width, timestamp, max_gap):
        recent = list(self.history)
        if len(recent) < self.settings["loss_min_samples"] or timestamp - recent[-1]["timestamp"] > max_gap:
            return "UNKNOWN", "INSUFFICIENT_VISUAL_EVIDENCE", "too_few_recent_observations"
        margin = width * self.edge["edge_fraction"]
        left, _, right, _ = recent[-1]["bbox"]
        velocities = [(b["center_x"]-a["center_x"])/(b["timestamp"]-a["timestamp"])
                      for a, b in zip(recent, recent[1:]) if 0 < b["timestamp"]-a["timestamp"] <= max_gap]
        if len(velocities) < self.settings["loss_min_samples"] - 1:
            return "UNKNOWN", "INSUFFICIENT_VISUAL_EVIDENCE", "observation_gap"
        threshold = self.edge["min_outward_px_s"]
        for direction, at_edge, sign in (("LEFT", left<=margin, -1), ("RIGHT", right>=width-margin, 1)):
            outward = [sign*velocity for velocity in velocities]
            if (at_edge and median(outward) > threshold and
                    sum(speed > threshold for speed in outward)/len(outward) >= self.settings["loss_direction_consistency"]):
                return direction, "POSSIBLE_OUT_OF_VIEW", "consistent_motion_toward_image_edge"
        return "UNKNOWN", "INSUFFICIENT_VISUAL_EVIDENCE", "interior_or_inconsistent_motion"
