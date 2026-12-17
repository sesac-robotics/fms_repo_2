#!/usr/bin/env python3
"""Publish frames from the existing MJPEG stream as a ROS 2 camera topic."""

import argparse
import signal
import time
from threading import Event

import cv2
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image
from std_msgs.msg import Header


def image_message(frame, stamp):
    height, width = frame.shape[:2]
    return Image(header=Header(stamp=stamp), height=height, width=width,
                 encoding='bgr8', step=width * 3, data=frame.tobytes())


def stream_frames(source, stopping, logger):
    reconnect = source.startswith(('http://', 'https://'))
    failures = 0
    while not stopping.is_set():
        logger.info(f'Opening camera stream: {source}')
        capture = cv2.VideoCapture(source, cv2.CAP_FFMPEG, [
            cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, 10000,
            cv2.CAP_PROP_READ_TIMEOUT_MSEC, 3000,
        ])
        received_frame = False
        last_frame = float('-inf')
        try:
            while capture.isOpened() and not stopping.is_set():
                ok, frame = capture.read()
                if not ok or stopping.is_set():
                    break
                if not received_frame:
                    logger.info(f'Camera frames received from {source}')
                    received_frame = True
                    failures = 0
                now = time.monotonic()
                if now - last_frame < 0.1:
                    continue
                last_frame = now
                height, width = frame.shape[:2]
                if width > 640:
                    frame = cv2.resize(frame, (640, round(height * 640 / width)), interpolation=cv2.INTER_AREA)
                yield frame
        finally:
            capture.release()
        if stopping.is_set():
            break
        failures += 1
        if not reconnect or failures >= 3:
            raise RuntimeError(f'Could not read camera stream: {source}')
        logger.warn(f'Camera stream unavailable ({failures}/3), retrying in 1 s')
        stopping.wait(1)


def run(source, topic, stopping):
    node = rclpy.create_node('mate3_camera_bridge')
    try:
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        publisher = node.create_publisher(Image, topic, qos)
        for frame in stream_frames(source, stopping, node.get_logger()):
            publisher.publish(image_message(frame, node.get_clock().now().to_msg()))
    finally:
        node.destroy_node()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', nargs='?', default='http://192.168.14.11:5003/video_feed')
    parser.add_argument('--topic', default='/mate3/camera/image_raw')
    args = parser.parse_args()
    stopping = Event()
    signal.signal(signal.SIGTERM, lambda *_: stopping.set())
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        run(args.source, args.topic, stopping)
    except KeyboardInterrupt:
        pass
    except RuntimeError as error:
        raise SystemExit(str(error)) from error
    finally:
        rclpy.try_shutdown()
