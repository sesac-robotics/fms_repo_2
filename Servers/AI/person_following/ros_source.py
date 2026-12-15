"""Optional read-only ROS Jazzy camera, LaserScan and TF input."""
from collections import deque
from datetime import datetime, timezone
from math import isfinite
from threading import Condition, Thread
from time import monotonic
from uuid import uuid4

import numpy as np

from .geometry import Camera
from .lidar import LidarSample
from .video import Frame


def seconds(stamp):
    return stamp.sec + stamp.nanosec/1e9


def matrix(transform):
    q, t = transform.rotation, transform.translation
    xyz = np.array([q.x,q.y,q.z])
    length = np.linalg.norm(np.r_[xyz,q.w])
    if not np.isfinite(length) or abs(length-1) > .01:
        raise ValueError("invalid TF quaternion")
    x,y,z = xyz/length
    w = q.w/length
    output = np.eye(4)
    output[:3,:3] = [[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                     [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                     [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]]
    output[:3,3] = [t.x,t.y,t.z]
    if not np.isfinite(output).all():
        raise ValueError("invalid TF translation")
    return output


def camera_from_info(info):
    # The configured Image must be the raw monocular image corresponding to this CameraInfo.
    model = info.distortion_model
    if (model not in {"plumb_bob", "rational_polynomial", "equidistant"} or info.binning_x > 1 or
            info.binning_y > 1 or info.roi.width or info.roi.height):
        raise ValueError("unsupported camera calibration model or crop")
    allowed = {"plumb_bob": {5}, "rational_polynomial": {8}, "equidistant": {4}}
    if len(info.d) not in allowed[model] or not all(isfinite(v) for v in (*info.k, *info.d)):
        raise ValueError("uncalibrated camera")
    return Camera(dict(size=[info.width,info.height], fx=info.k[0], fy=info.k[4],
                       cx=info.k[2], cy=info.k[5], distortion=list(info.d), distortion_model=model))


class RosVideo:
    def __init__(self, source, settings):
        import rclpy
        from cv_bridge import CvBridge, CvBridgeError
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import CameraInfo, Image, LaserScan
        from tf2_ros import Buffer, TransformListener

        self.cfg, self.sync = source, settings
        self.context = Context()
        rclpy.init(context=self.context, signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node("person_following_"+uuid4().hex[:8], context=self.context)
        self.buffer = Buffer(node=self.node)
        self.listener = TransformListener(self.buffer, self.node)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.converter = CvBridge()
        self.bridge_error = CvBridgeError
        self.scans = deque(maxlen=20)
        self.images = deque(maxlen=12)
        self.info = None
        self.info_camera = None
        self.slot = None
        self.condition = Condition()
        self.last_image_stamp = -1.
        self.index = 0
        self.closed = False
        self.subscriptions = (
            self.node.create_subscription(CameraInfo, source["camera_info_topic"], self.receive_info, qos_profile_sensor_data),
            self.node.create_subscription(LaserScan, source["scan_topic"], self.receive_scan, qos_profile_sensor_data),
            self.node.create_subscription(Image, source["image_topic"], self.receive_image, qos_profile_sensor_data),
        )
        self.timer = self.node.create_timer(settings["max_sync_s"]/2, self.pair)
        self.thread = Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def receive_info(self, info):
        self.info = info
        try:
            self.info_camera = camera_from_info(info)
        except ValueError:
            self.info_camera = None

    def receive_scan(self, scan):
        self.scans.append(scan)
        self.pair()

    def receive_image(self, image):
        self.images.append((image, monotonic()))
        self.pair()

    def pair(self):
        now_mono = monotonic()
        now = self.node.get_clock().now().nanoseconds/1e9
        sync = self.sync["max_sync_s"]
        max_age = self.sync["max_sensor_age_s"]
        while self.images:
            image, arrival = self.images[0]
            stamp = seconds(image.header.stamp)
            if stamp <= self.last_image_stamp or not 0 <= now-stamp <= max_age or stamp <= 0:
                self.images.popleft()
                continue
            def time_bounds(scan):
                start = seconds(scan.header.stamp)
                last = start + max(0, len(scan.ranges)-1)*scan.time_increment
                return start, last
            options = [(max(abs(stamp-start),abs(stamp-last)), scan, start, last) for scan in self.scans
                       for start,last in (time_bounds(scan),) if 0 <= now-last and now-start <= max_age and
                       start > 0 and scan.time_increment > 0 and scan.header.frame_id == self.cfg["scan_frame"]]
            choice = min(options, key=lambda entry:entry[0], default=None)
            if (choice is None or choice[0] > sync) and monotonic()-arrival < sync:
                return
            self.images.popleft()
            sample = None
            camera = self.info_camera if (self.info and self.info.header.frame_id == image.header.frame_id and
                                           image.header.frame_id == self.cfg["optical_frame"]) else None
            if choice is not None and choice[0] <= sync and camera is not None:
                sample = self.measurement(camera, stamp, *choice[1:])
            try:
                pixels = self.converter.imgmsg_to_cv2(image, desired_encoding="bgr8")
            except (ValueError, RuntimeError, self.bridge_error):
                continue
            utc = datetime.fromtimestamp(stamp, timezone.utc).isoformat()
            frame = Frame(self.index, stamp, pixels, 0., now_mono-(now-stamp),
                          utc, (camera, sample))
            self.last_image_stamp = stamp
            self.index += 1
            with self.condition:
                self.slot = frame
                self.condition.notify()

    def measurement(self, camera, stamp, scan, start, last):
        from rclpy.time import Time
        from tf2_ros import TransformException
        try:
            # Measured rigid extrinsics. Frame names and same-clock semantics come from deployment config.
            moment = Time(nanoseconds=round((start+last)*.5e9), clock_type=self.node.get_clock().clock_type)
            camera_tf = self.buffer.lookup_transform(self.cfg["optical_frame"], scan.header.frame_id, moment)
            base_tf = self.buffer.lookup_transform(self.cfg["base_frame"], scan.header.frame_id, moment)
            return LidarSample(camera, tuple(scan.ranges), scan.angle_min, scan.angle_increment, scan.range_min,
                               scan.range_max, start, last, stamp, matrix(camera_tf.transform), matrix(base_tf.transform))
        except (TransformException, ValueError):
            return None

    def read(self):
        with self.condition:
            self.condition.wait_for(lambda: self.slot is not None or self.closed, timeout=.25)
            frame, self.slot = self.slot, None
            return frame

    def close(self):
        with self.condition:
            self.closed = True
            self.condition.notify_all()
        self.executor.shutdown()
        self.thread.join()
        self.listener.unregister()
        self.node.destroy_node()
        self.context.shutdown()
