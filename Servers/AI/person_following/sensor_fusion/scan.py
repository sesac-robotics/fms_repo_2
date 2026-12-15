"""ROS LaserScan transport, clock validation and bounded timestamp matching."""
from collections import deque
from dataclasses import dataclass, replace
import json
from math import isfinite
from pathlib import Path
from threading import Condition, Event, Thread
from time import monotonic, time_ns
from http.client import HTTPConnection, HTTPException, RemoteDisconnected
from urllib.parse import urlsplit
from uuid import uuid4

import numpy as np

from ..ros_source import matrix
from ..settings import read_yaml
from .mjpeg import CLOCK

OPTICAL_FROM_CAMERA = np.array([[0., -1, 0, 0], [0, 0, -1, 0], [1, 0, 0, 0], [0, 0, 0, 1]])


def load_source(source, config_path):
    cfg = dict(source)
    if not all(isinstance(cfg.get(k), str) and cfg[k] for k in (
        "robot_id", "robot_host", "camera_path", "scan_topic", "tf_topic",
        "tf_static_topic", "scan_frame", "camera_frame", "base_frame"
    )):
        raise ValueError("Missing camera, robot, topic or frame configuration")
    for key, maximum in (("ros_domain_id", 232), ("camera_port", 65535), ("scan_buffer_size", 256),
                         ("max_sync_difference_ms", 1000), ("max_camera_age_ms", 2000),
                         ("max_scan_age_ms", 2000), ("sync_wait_ms", 1000)):
        value = cfg.get(key)
        if type(value) is not int or not int(key != "ros_domain_id" and key != "sync_wait_ms") <= value <= maximum:
            raise ValueError(f"Invalid fusion value for {key}")
    cfg["camera_url"] = f"http://{cfg['robot_host']}:{cfg['camera_port']}{cfg['camera_path']}"
    if (urlsplit(cfg["camera_url"]).hostname != cfg["robot_host"] or
        not cfg["camera_path"].startswith("/") or cfg["camera_path"].startswith("//")):
        raise ValueError("Invalid camera host or path")
    if cfg.get("scan_bridge_url"):
        bridge = urlsplit(cfg["scan_bridge_url"])
        if bridge.scheme not in {"http", "https"} or not bridge.hostname:
            raise ValueError("Invalid scan bridge URL")
    if cfg.get("same_robot_clock") is True and not cfg.get("scan_bridge_url"):
        raise ValueError("Same-robot clock validation requires the robot's scan bridge")
    cfg["calibration_yaml"] = Path(config_path).resolve().parent / cfg["calibration_yaml"]
    return cfg


def checked_transform(values):
    m = np.asarray(values, dtype=float)
    if (m.shape != (4, 4) or not np.isfinite(m).all() or not np.allclose(m[3], [0, 0, 0, 1])
        or not np.allclose(m[:3, :3].T @ m[:3, :3], np.eye(3), atol=1e-5)
        or not np.isclose(np.linalg.det(m[:3, :3]), 1)):
        raise ValueError("Invalid rigid extrinsic matrix")
    return m


@dataclass(frozen=True)
class Scan:
    stamp_ns: int
    frame_id: str
    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float
    scan_time: float
    time_increment: float
    ranges: tuple
    receive_ns: int
    received: float
    camera_from_scan: object = None
    base_from_scan: object = None
    publisher_receive_ns: int | None = None

    @property
    def representative_ns(self):
        duration = (len(self.ranges)-1)*self.time_increment if self.time_increment > 0 else self.scan_time
        return self.stamp_ns + round(duration*5e8)

    def valid(self):
        return (type(self.stamp_ns) is int and self.stamp_ns > 0 and 0 < len(self.ranges) <= 32768
                and all(isfinite(x) for x in (self.angle_min, self.angle_increment, self.range_min,
                                             self.range_max, self.scan_time, self.time_increment))
                and self.angle_increment != 0 and 0 <= self.range_min < self.range_max
                and 0 <= self.scan_time <= 1 and 0 <= self.time_increment*(len(self.ranges)-1) <= 1
                and 0 <= self.time_increment and (self.time_increment > 0 or self.scan_time > 0))


class ScanBuffer:
    def __init__(self, cfg):
        self.cfg = cfg
        self.scans = deque(maxlen=cfg["scan_buffer_size"])
        self.condition = Condition()
        self.frequency = None
        self.error = None
        self.clock_samples = deque(maxlen=8)

    def observe_clock(self, stamp_ns, started, received):
        # A wide request interval can still yield a valid upper age bound.
        if type(stamp_ns) is int and stamp_ns > 0 and 0 <= received-started <= self.cfg["max_scan_age_ms"]/1000:
            with self.condition:
                self.clock_samples.append((stamp_ns, started, received))
                self.condition.notify_all()

    def clock_sample(self, now):
        with self.condition:
            cutoff = self.cfg["max_scan_age_ms"]/1000
            recent = [sample for sample in self.clock_samples if 0 <= now-sample[2] <= cutoff]
        if not recent:
            return None
        newest_stamp, newest_started, newest_received = recent[-1]
        # Only use a previous tight bound when it remains consistent with the
        # newest response. The admission and measurement age limits are separate.
        consistent = (sample for sample in recent if
                      (sample[0]-newest_stamp)/1e9 >= sample[1]-newest_received-.001 and
                      (sample[0]-newest_stamp)/1e9 <= sample[2]-newest_started+.001)
        return min(consistent, key=lambda sample: (sample[0]-newest_stamp)/1e9-(sample[1]-newest_started))

    def clock_diagnostics(self, now):
        sample = self.clock_sample(now)
        return ((now-sample[2])*1000, (sample[2]-sample[1])*1000) if sample else (None, None)

    def ages(self, stamp_ns, now=None):
        """Return the lower and conservative upper capture-age bounds in milliseconds."""
        if stamp_ns is None:
            return None
        if self.cfg.get("same_robot_clock") is not True:
            age = (time_ns()-stamp_ns)/1e6
            return age, age
        now = monotonic() if now is None else now
        sample = self.clock_sample(now)
        if sample is None:
            return None
        stamp, started, received = sample
        return ((stamp-stamp_ns)/1e6 + (now-received)*1000,
                (stamp-stamp_ns)/1e6 + (now-started)*1000 + 1.)

    def recent_scan(self, now=None):
        now = monotonic() if now is None else now
        with self.condition:
            return next((scan for scan in reversed(self.scans)
                         if 0 <= now-scan.received <= self.cfg["max_scan_age_ms"]/1000), None)

    def add(self, scan):
        if not scan.valid() or scan.frame_id != self.cfg["scan_frame"]:
            return
        with self.condition:
            if self.scans:
                previous = self.scans[-1]
                if scan.stamp_ns <= previous.stamp_ns:
                    return
                delta = (scan.stamp_ns - previous.stamp_ns)/1e9
                rate = 1/delta
                self.frequency = rate if self.frequency is None else .2*rate+.8*self.frequency
            self.scans.append(scan)
            self.error = None
            self.condition.notify_all()

    def match(self, metadata, arrival, now_ns=None):
        capture = metadata.get("capture_ns")
        if not capture or metadata.get("clock_domain") != CLOCK:
            return None, None, "camera_capture_timestamp_unavailable"
        source_clock = self.cfg.get("same_robot_clock") is True
        if not source_clock and self.cfg.get("system_clocks_verified") is not True:
            return None, None, "system_clock_unverified"
        now = time_ns if now_ns is None else lambda: now_ns
        with self.condition:
            deadline = arrival + self.cfg["sync_wait_ms"]/1000
            while True:
                wall = now()
                local = monotonic()
                if source_clock:
                    age = self.ages(capture, local)
                    if age is None:
                        remaining = deadline-local
                        if remaining <= 0:
                            return None, None, "robot_clock_sample_unavailable"
                        self.condition.wait(timeout=remaining)
                        continue
                    fresh_camera = 0 <= age[1] <= self.cfg["max_camera_age_ms"]
                else:
                    fresh_camera = 0 <= wall-capture <= self.cfg["max_camera_age_ms"]*1e6
                if not fresh_camera or not 0 <= local-arrival <= self.cfg["max_camera_age_ms"]/1000:
                    return None, None, "stale_camera"
                if source_clock:
                    options = [scan for scan in self.scans
                               if 0 <= local-scan.received <= self.cfg["max_scan_age_ms"]/1000
                               and (age := self.ages(scan.stamp_ns, local)) is not None
                               and 0 <= age[1] <= self.cfg["max_scan_age_ms"]]
                else:
                    options = [scan for scan in self.scans
                               if 0 <= wall-scan.stamp_ns <= self.cfg["max_scan_age_ms"]*1e6
                               and abs(wall-scan.receive_ns) <= self.cfg["max_scan_age_ms"]*1e6]
                scan = min(options, key=lambda s: abs(capture-s.representative_ns), default=None)
                difference = (capture-scan.representative_ns)/1e6 if scan else None
                if difference is not None and abs(difference) <= self.cfg["max_sync_difference_ms"]:
                    return scan, difference, None
                remaining = deadline-local
                if remaining <= 0 or (self.scans and self.scans[-1].representative_ns >= capture):
                    if difference is not None:
                        return None, difference, "sensor_timestamp_mismatch"
                    return None, None, self.error or ("stale_lidar" if self.scans else "lidar_unavailable")
                # Wait briefly only if no scan already meets the safety window.
                self.condition.wait(timeout=remaining)



class RosScans:
    def __init__(self, cfg, target):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import LaserScan
        from tf2_msgs.msg import TFMessage
        from tf2_ros import Buffer

        self.cfg, self.target = cfg, target
        self.context = Context()
        rclpy.init(context=self.context, domain_id=cfg["ros_domain_id"],
                   signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node("fusion_readonly_"+uuid4().hex[:8], context=self.context)
        self.buffer = Buffer(node=self.node)
        self.subscriptions = (
            self.node.create_subscription(LaserScan, cfg["scan_topic"], self.receive, qos_profile_sensor_data),
            self.node.create_subscription(TFMessage, cfg["tf_topic"], self.dynamic, QoSProfile(depth=100)),
            self.node.create_subscription(TFMessage, cfg["tf_static_topic"], self.static,
                                          QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
        )
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.thread = Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def dynamic(self, msg):
        for transform in msg.transforms:
            self.buffer.set_transform(transform, "namespaced_tf")

    def static(self, msg):
        for transform in msg.transforms:
            self.buffer.set_transform_static(transform, "namespaced_tf_static")

    def receive(self, msg):
        from rclpy.time import Time
        from tf2_ros import TransformException

        now, arrival = time_ns(), monotonic()
        stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        scan = Scan(stamp, msg.header.frame_id, msg.angle_min, msg.angle_increment, msg.range_min,
                    msg.range_max, msg.scan_time, msg.time_increment, tuple(msg.ranges), now, arrival)
        if not scan.valid():
            return
        if scan.frame_id != self.cfg["scan_frame"]:
            with self.target.condition:
                self.target.error = "scan_frame_mismatch"
            return
        try:
            moment = Time(nanoseconds=scan.representative_ns, clock_type=self.node.get_clock().clock_type)
            camera = matrix(self.buffer.lookup_transform(self.cfg["camera_frame"], scan.frame_id, moment).transform)
            base = matrix(self.buffer.lookup_transform(self.cfg["base_frame"], scan.frame_id, moment).transform)
        except (ValueError, TransformException):
            camera = base = None
        self.target.add(replace(scan, camera_from_scan=camera, base_from_scan=base))

    def close(self):
        self.executor.shutdown()
        self.thread.join()
        self.node.destroy_node()
        self.context.shutdown()


def bridge_payload(scan, robot_id):
    if scan is None:
        return dict(robot_id=robot_id, scan=None)
    return dict(robot_id=robot_id, scan=dict(
        stamp_ns=scan.stamp_ns, frame_id=scan.frame_id, angle_min=scan.angle_min,
        angle_increment=scan.angle_increment, range_min=scan.range_min, range_max=scan.range_max,
        scan_time=scan.scan_time, time_increment=scan.time_increment, receive_ns=scan.receive_ns,
        ranges=[v if isfinite(v) else str(v) for v in scan.ranges],
        camera_from_scan=scan.camera_from_scan.tolist() if scan.camera_from_scan is not None else None,
        base_from_scan=scan.base_from_scan.tolist() if scan.base_from_scan is not None else None))


class BridgeScans:
    def __init__(self, cfg, target):
        self.cfg, self.target = cfg, target
        self.stop = Event()
        self.thread = Thread(target=self.poll, daemon=True)
        self.thread.start()

    def poll(self):
        url = urlsplit(self.cfg["scan_bridge_url"])
        if url.scheme != "http" or not url.hostname:
            with self.target.condition:
                self.target.error = "lidar_bridge_unavailable"
            return
        path = (url.path or "/") + (f"?{url.query}" if url.query else "")
        connection = None
        while not self.stop.is_set():
            try:
                started = monotonic()
                # One connection is reused while the bridge keeps it open (HTTP/1.1). Opening a new one
                # per poll costs a tunnel channel and a Docker proxy connect each time (PF-16). An HTTP/1.0
                # bridge still closes it after every response and http.client then reconnects. The 1 s
                # request timeout and the clock-sample interval (started..received) are unchanged.
                # A kept connection closed by the bridge before it replied (its idle timeout) is
                # retried once on a new connection; the clock interval still starts at `started`.
                for attempt in (0, 1):
                    reused = connection is not None
                    if connection is None:
                        connection = HTTPConnection(url.hostname, url.port or 80, timeout=1)
                    try:
                        connection.request("GET", path, headers={"Cache-Control": "no-store"})
                        response = connection.getresponse()
                        break
                    except (RemoteDisconnected, ConnectionResetError, BrokenPipeError, ConnectionAbortedError):
                        connection.close()
                        connection = None
                        if attempt or not reused:
                            raise
                payload = response.read(2_000_001)
                if response.status != 200 or not response.isclosed():
                    raise ValueError("Scan bridge returned an error")
                if response.will_close:
                    connection.close()
                    connection = None
                body = json.loads(payload)
                received = monotonic()
                if body["robot_id"] != self.cfg["robot_id"]:
                    raise ValueError("Scan bridge robot ID differs from the configured robot")
                if body.get("robot_clock_domain") == CLOCK:
                    self.target.observe_clock(body.get("robot_clock_ns"), started, received)
                if (wire := body["scan"]) is not None:
                    transforms = {k: checked_transform(wire[k]) if wire[k] is not None else None
                                  for k in ("camera_from_scan", "base_from_scan")}
                    scan = Scan(wire["stamp_ns"], wire["frame_id"], wire["angle_min"], wire["angle_increment"],
                                wire["range_min"], wire["range_max"], wire["scan_time"], wire["time_increment"],
                                tuple(float(x) for x in wire["ranges"]),
                                time_ns(), received, **transforms, publisher_receive_ns=wire["receive_ns"])
                    self.target.add(scan)
            except (OSError, HTTPException, ValueError, KeyError, TypeError):
                if connection is not None:
                    connection.close()
                    connection = None
                with self.target.condition:
                    self.target.error = "lidar_bridge_unavailable"
            self.stop.wait(.035)
        if connection is not None:
            connection.close()

    def close(self):
        self.stop.set()
        self.thread.join(timeout=2)
