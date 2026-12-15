"""Bind the on-device box policy to independent local safety and a zero-only sink."""
from collections import deque
from hashlib import sha256
from pathlib import Path
import sys
import time

from person_following.robot_control.actuation import load_profile, stamp_ns
from person_following.sensor_fusion.scan import RosScans, Scan, matrix

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "controller"))
from controller import Controller, NoMotionSink
from local_follow import LocalFollow
from policy import BboxPolicy


class LocalSafetyScans(RosScans):
    """Read existing local scan and TF topics without camera transforms."""

    def receive(self, message):
        from rclpy.time import Time
        from tf2_ros import TransformException

        wall_ns, tick_ns = time.time_ns(), time.monotonic_ns()
        stamp = stamp_ns(message.header.stamp)
        frame = message.header.frame_id
        if frame != self.cfg["scan_frame"]:
            self.target.append((None, tick_ns, "scan_frame_mismatch"))
            return
        try:
            transform = self.buffer.lookup_transform(
                self.cfg["base_frame"], frame,
                Time(nanoseconds=stamp, clock_type=self.node.get_clock().clock_type),
            )
            scan = Scan(stamp, frame, message.angle_min, message.angle_increment,
                        message.range_min, message.range_max, message.scan_time,
                        message.time_increment, tuple(message.ranges), wall_ns,
                        tick_ns / 1e9, base_from_scan=matrix(transform.transform))
        except (ValueError, TransformException):
            self.target.append((None, tick_ns, "local_tf_unavailable"))
        else:
            self.target.append((scan, tick_ns, None))


class LocalController(Controller):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.core = None
        self.policy = BboxPolicy()
        self.request = (0., 0.)
        self.policy_result = None
        self.scan_source = None
        self.pending_scans = deque(maxlen=1)
        self.scan_updates = 0
        self.live_profile = False

    def configure(self, binding, settings, safety):
        observation = dict(clock_id=self.clock_id, max_age_ns=300_000_000,
                           max_safety_age_ns=300_000_000, stand_off_m=0.,
                           forward_gain=0., max_forward=0., max_turn=0.)
        self.core = LocalFollow(observation, settings, safety)
        identity = (binding["source"], binding["epoch"], binding["target_id"], binding["generation"])
        self.core.select(*identity)
        self.policy.lock(*identity)
        self.core.attach_policy(lambda packet: self.request)

    def start_live_scan(self, profile_path, expected_hash):
        path = Path(profile_path)
        if sha256(path.read_bytes()).hexdigest() != expected_hash:
            raise ValueError("Local profile provenance mismatch")
        self.scan_source = LocalSafetyScans(load_profile(path), self.pending_scans)
        self.live_profile = True

    def receive_context(self, item, now, quality=None):
        if self.core is None:
            self.disconnect()
            return False
        ingress = now
        if self.live_profile:
            if item.get("capture_clock_id") != "producer-local-ingress-only-not-sensor":
                self.disconnect()
                return False
            ingress = item["capture_time_ns"]
        self.policy_result = self.policy.step(item, now_ns=now, received_ns=ingress, quality=quality or {})
        fraction = self.policy_result["forward_fraction"]
        error = self.policy_result.get("center_error")
        # Existing no-motion policy only has an approved forward scale.
        self.request = (fraction * self.core.lidar.settings.linear_mps, 0.) if error == 0 else (0., 0.)
        accepted = self.core.receive_local(item, now, ingress, same_host_verified=True)
        self.latest = self.core.observation.latest
        return accepted

    def receive(self, item, now):
        return self.receive_context(item, now)

    def intent(self, now_ns, *, safety=None):
        if self.core is None:
            return (0., 0.)
        try:
            scan, tick_ns, fault = self.pending_scans.popleft()
        except IndexError:
            pass
        else:
            self.scan_updates += 1
            self.core.scan(scan, tick_ns, fault)
        return self.core.proposal(now_ns, time.time_ns())

    def diagnostics(self, now):
        intent = self.intent(now)
        lidar = self.core.lidar if self.core else None
        return dict(policy=self.policy_result, internal_intent=intent,
                    published=NoMotionSink().emit(intent), live_scan_updates=self.scan_updates,
                    lidar_fault=lidar.scan_fault if lidar else None,
                    lidar_blocked=lidar.blocked if lidar else None,
                    quality_authority="caller-supplied-never-from-box")

    def disconnect(self):
        super().disconnect()
        if self.core is not None:
            self.core.stop()
        if self.scan_source is not None:
            self.scan_source.close()
            self.scan_source = None
