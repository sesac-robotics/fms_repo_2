
import time
import threading
from pathlib import Path

import cv2
import numpy as np
import yaml
import rclpy

from flask import Flask, Response
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


# ==================================================
# Configuration
# ==================================================

STREAM_URL = "http://127.0.0.1:5000/video_feed"

CALIBRATION_PATH = (
    Path(__file__).parent / "camera_calibration.yaml"
)

PORT = 5001
SCAN_TOPIC = "/scan"

# Stationary projection test only
MAX_SCAN_AGE = 0.3

app = Flask(__name__)

scan_lock = threading.Lock()
latest_scan = None
latest_scan_time = None


# ==================================================
# Camera Calibration
# ==================================================

with open(CALIBRATION_PATH, "r") as f:
    calibration = yaml.safe_load(f)

K = np.array(
    calibration["camera_matrix"]["data"],
    dtype=np.float64
).reshape(3, 3)

D = np.array(
    calibration["distortion_coefficients"]["data"],
    dtype=np.float64
).reshape(-1, 1)

WIDTH = calibration["image_width"]
HEIGHT = calibration["image_height"]

print("Camera Matrix:")
print(K)

print("Distortion Coefficients:")
print(D)


# ==================================================
# Camera - LiDAR Extrinsic
# ==================================================

# rplidar_link -> front_camera_link
# Measured from tf2_echo

R_LIDAR_TO_CAMERA = np.array([
    [-1.0,  0.0, 0.0],
    [ 0.0, -1.0, 0.0],
    [ 0.0,  0.0, 1.0]
], dtype=np.float64)

T_LIDAR_TO_CAMERA = np.array([
    -0.052,
     0.000,
     0.060
], dtype=np.float64)

# Camera link:
# X forward, Y left, Z up
#
# Optical frame:
# X right, Y down, Z forward

R_CAMERA_TO_OPTICAL = np.array([
    [0.0, -1.0,  0.0],
    [0.0,  0.0, -1.0],
    [1.0,  0.0,  0.0]
], dtype=np.float64)


# ==================================================
# ROS2 LiDAR Subscriber
# ==================================================

class LidarSubscriber(Node):

    def __init__(self):

        super().__init__("lidar_camera_projection")

        self.subscription = self.create_subscription(
            LaserScan,
            SCAN_TOPIC,
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.get_logger().info(
            f"Subscribed to {SCAN_TOPIC}"
        )

    def scan_callback(self, msg):

        global latest_scan
        global latest_scan_time

        if msg.header.frame_id != "rplidar_link":
            return

        with scan_lock:
            latest_scan = msg
            latest_scan_time = time.monotonic()


# ==================================================
# LaserScan Projection
# ==================================================

def project_scan(scan):

    ranges = np.asarray(
        scan.ranges,
        dtype=np.float64
    )

    angles = (
        scan.angle_min
        + np.arange(len(ranges))
        * scan.angle_increment
    )

    # Remove invalid LiDAR measurements
    valid = (
        np.isfinite(ranges)
        & (ranges >= scan.range_min)
        & (ranges <= scan.range_max)
    )

    ranges = ranges[valid]
    angles = angles[valid]

    # Polar coordinates -> LiDAR XYZ
    lidar_points = np.column_stack([
        ranges * np.cos(angles),
        ranges * np.sin(angles),
        np.zeros_like(ranges)
    ])

    # LiDAR -> Camera link
    camera_points = (
        lidar_points @ R_LIDAR_TO_CAMERA.T
        + T_LIDAR_TO_CAMERA
    )

    # Camera link -> Optical frame
    optical_points = (
        camera_points @ R_CAMERA_TO_OPTICAL.T
    )

    # Keep points in front of camera
    # Ignore very close points for visualization
    valid_depth = optical_points[:, 2] > 0.15

    optical_points = optical_points[valid_depth]
    ranges = ranges[valid_depth]

    if len(optical_points) == 0:
        return [], []

    # Limit rays to the camera's approximate FOV
    # Avoid extrapolating distortion far outside image

    ray_x = optical_points[:, 0] / optical_points[:, 2]
    ray_y = optical_points[:, 1] / optical_points[:, 2]

    valid_ray = (
        (np.abs(ray_x) < 0.75)
        & (np.abs(ray_y) < 0.60)
    )

    optical_points = optical_points[valid_ray]
    ranges = ranges[valid_ray]

    if len(optical_points) == 0:
        return [], []

    # Project onto original distorted image
    image_points, _ = cv2.projectPoints(
        optical_points,
        np.zeros((3, 1)),
        np.zeros((3, 1)),
        K,
        D
    )

    image_points = image_points.reshape(-1, 2)

    u = image_points[:, 0]
    v = image_points[:, 1]

    in_image = (
        np.isfinite(u)
        & np.isfinite(v)
        & (u >= 0)
        & (u < WIDTH)
        & (v >= 0)
        & (v < HEIGHT)
    )

    return image_points[in_image], ranges[in_image]


# ==================================================
# Visualization
# ==================================================

def get_color(distance):

    # OpenCV BGR
    if distance < 0.5:
        return (0, 0, 255)

    if distance < 1.0:
        return (0, 165, 255)

    if distance < 2.0:
        return (0, 255, 0)

    if distance < 3.0:
        return (255, 255, 0)

    return (255, 0, 0)


def draw_projection(frame, points, distances):

    for i, (point, distance) in enumerate(
        zip(points, distances)
    ):

        u, v = point.astype(int)

        color = get_color(distance)

        cv2.circle(
            frame,
            (u, v),
            3,
            color,
            -1
        )

        # Display distance every 12 projected points
        if i % 12 == 0:

            cv2.putText(
                frame,
                f"{distance:.2f}m",
                (u, max(12, v - 7)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.35,
                color,
                1
            )

    return frame


# ==================================================
# Flask MJPEG Stream
# ==================================================

def generate_frames():

    cap = cv2.VideoCapture(STREAM_URL)

    if not cap.isOpened():
        print("Failed to open camera stream")
        return

    try:

        while rclpy.ok():

            ret, frame = cap.read()

            if not ret:
                print("Failed to receive frame")
                break

            if frame.shape[:2] != (HEIGHT, WIDTH):

                print(
                    "Calibration resolution mismatch:",
                    frame.shape
                )
                break

            with scan_lock:
                scan = latest_scan
                scan_time = latest_scan_time

            status = "Waiting for LiDAR"
            point_count = 0

            if scan is not None:

                age = time.monotonic() - scan_time

                if age <= MAX_SCAN_AGE:

                    points, distances = project_scan(scan)

                    frame = draw_projection(
                        frame,
                        points,
                        distances
                    )

                    point_count = len(points)

                    status = (
                        f"LiDAR OK | "
                        f"Scan age: {age * 1000:.0f}ms"
                    )

                else:
                    status = "LiDAR data stale"

            # Camera principal point
            cx = int(round(K[0, 2]))
            cy = int(round(K[1, 2]))

            cv2.drawMarker(
                frame,
                (cx, cy),
                (255, 255, 255),
                cv2.MARKER_CROSS,
                16,
                1
            )

            cv2.rectangle(
                frame,
                (0, 0),
                (WIDTH, 75),
                (25, 25, 25),
                -1
            )

            cv2.putText(
                frame,
                "Camera-LiDAR Projection",
                (10, 22),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (255, 255, 255),
                2
            )

            cv2.putText(
                frame,
                status,
                (10, 45),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 255, 0)
                if status.startswith("LiDAR OK")
                else (0, 0, 255),
                1
            )

            cv2.putText(
                frame,
                f"Projected points: {point_count}",
                (10, 65),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                (255, 255, 255),
                1
            )

            ret, buffer = cv2.imencode(
                ".jpg",
                frame,
                [cv2.IMWRITE_JPEG_QUALITY, 85]
            )

            if not ret:
                continue

            yield (
                b"--frame\r\n"
                b"Content-Type: image/jpeg\r\n\r\n"
                + buffer.tobytes()
                + b"\r\n"
            )

    finally:
        cap.release()


@app.route("/")
def index():

    return """
    <html>
    <head>
        <title>Camera-LiDAR Projection</title>
    </head>
    <body style="background:#111;color:white;text-align:center;">
        <h2>Mate1 Camera-LiDAR Projection</h2>
        <img src="/video_feed"
             style="width:960px;max-width:100%;">
        <p>Stationary sensor projection test</p>
    </body>
    </html>
    """


@app.route("/video_feed")
def video_feed():

    return Response(
        generate_frames(),
        mimetype=(
            "multipart/x-mixed-replace; boundary=frame"
        )
    )


# ==================================================
# Main
# ==================================================

def main():

    rclpy.init()

    node = LidarSubscriber()

    ros_thread = threading.Thread(
        target=rclpy.spin,
        args=(node,),
        daemon=True
    )

    ros_thread.start()

    try:

        app.run(
            host="0.0.0.0",
            port=PORT,
            debug=False,
            threaded=True,
            use_reloader=False
        )

    finally:

        if rclpy.ok():
            rclpy.shutdown()

        ros_thread.join(timeout=2.0)
        node.destroy_node()


if __name__ == "__main__":
    main()
