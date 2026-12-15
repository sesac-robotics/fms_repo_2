import rclpy
import numpy as np

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import Image, CameraInfo
from picamera2 import Picamera2


class CameraPublisher(Node):

    def __init__(self):
        super().__init__('following_camera_publisher')

        self.declare_parameter('width', 320)
        self.declare_parameter('height', 240)
        self.declare_parameter('fps', 15)
        self.declare_parameter('rotate_180', False)

        self.width = self.get_parameter('width').value
        self.height = self.get_parameter('height').value
        self.fps = self.get_parameter('fps').value
        self.rotate_180 = self.get_parameter('rotate_180').value

        self.frame_id = 'front_camera_optical_frame'

        qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE
        )

        self.image_pub = self.create_publisher(
            Image,
            '/camera/image_raw',
            qos
        )

        self.info_pub = self.create_publisher(
            CameraInfo,
            '/camera/camera_info',
            qos
        )

        self.camera = Picamera2()

        config = self.camera.create_video_configuration(
            main={
                'size': (self.width, self.height),
                'format': 'RGB888'
            },
            controls={
                'FrameRate': float(self.fps)
            }
        )

        self.camera.configure(config)
        self.camera.start()

        self.timer = self.create_timer(
            1.0 / self.fps,
            self.publish_frame
        )

        self.get_logger().info(
            f'Camera started: '
            f'{self.width}x{self.height}, {self.fps} FPS'
        )

    def publish_frame(self):

        frame = self.camera.capture_array()
        stamp = self.get_clock().now().to_msg()

        if self.rotate_180:
            frame = frame[::-1, ::-1]

        frame = np.ascontiguousarray(frame)

        height, width = frame.shape[:2]

        # Image message
        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id

        msg.height = height
        msg.width = width
        msg.encoding = 'bgr8'
        msg.is_bigendian = 0
        msg.step = width * 3
        msg.data = frame.tobytes()

        # CameraInfo message
        info = CameraInfo()
        info.header = msg.header
        info.width = width
        info.height = height

        # Calibration has not been performed.
        info.k = [0.0] * 9

        self.image_pub.publish(msg)
        self.info_pub.publish(info)

    def close(self):
        self.camera.stop()
        self.camera.close()


def main(args=None):

    rclpy.init(args=args)
    node = CameraPublisher()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.close()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
