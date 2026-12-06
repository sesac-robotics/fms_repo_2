"""Example observation consumer. Returns a readiness state and publishes no commands."""
from datetime import datetime
from math import isfinite


class ObservationWatchdog:
    def __init__(self, robot_id, max_age_s=.5, max_range_age_s=.25):
        self.robot_id = robot_id
        self.max_age_s = max_age_s
        self.max_range_age_s = max_range_age_s
        self.last_frame = -1
        self.received_at = None
        self.remaining_s = 0.
        self.status = "STOP"

    def receive(self, observation, monotonic_now, utc_now):
        frame = observation.get("frame_index")
        if observation.get("robot_id") != self.robot_id or type(frame) is not int or frame < self.last_frame:
            self.disconnect()
            return
        if frame == self.last_frame:
            if not observation.get("control_input_valid"):
                self.disconnect()
            return
        self.last_frame = frame
        self.disconnect()
        if (observation.get("source_mode") != "ros" or observation.get("target_state") != "TRACKING"
                or observation.get("target_visible") is not True or observation.get("stale") is not False
                or observation.get("control_input_valid") is not True or observation.get("bearing_valid") is not True
                or observation.get("distance_valid") is not True or observation.get("distance_method") != "camera_lidar_fusion"
                or observation.get("control_status") not in {"ALIGN", "REDUCE_DISTANCE", "HOLD"}):
            return
        numbers = [observation.get(key) for key in ("data_age_ms", "distance_age_ms", "bearing_deg", "distance_m")]
        if any(type(value) not in (int,float) or not isfinite(value) for value in numbers):
            return
        image_age, range_age, _, distance = numbers
        if image_age < 0 or range_age < 0 or distance <= 0:
            return
        try:
            capture_age = (utc_now-datetime.fromisoformat(observation["capture_utc"])).total_seconds()
        except (KeyError, TypeError, ValueError):
            return
        if capture_age < 0:
            return
        transport_age = max(0., capture_age-image_age/1000)
        remaining = min(self.max_age_s-max(capture_age,image_age/1000),
                        self.max_range_age_s-(range_age/1000+transport_age))
        if remaining > 0:
            self.received_at, self.remaining_s = monotonic_now, remaining
            self.status = observation["control_status"]

    def disconnect(self):
        self.received_at = None
        self.status = "STOP"

    def current(self, monotonic_now):
        if self.received_at is None or not 0 <= monotonic_now-self.received_at < self.remaining_s:
            return "STOP"
        return self.status
