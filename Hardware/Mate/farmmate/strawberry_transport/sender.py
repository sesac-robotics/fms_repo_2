"""ROS 2 USB camera sender; SetBool service controls camera activation."""
import argparse
import json
from collections import deque
import socket
import time
import uuid

from .protocol import packetize


def main():
    import cv2
    import rclpy
    from rclpy.node import Node
    from rclpy.utilities import remove_ros_args
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from farmmate_msgs.msg import RobotPose
    from std_srvs.srv import SetBool

    p=argparse.ArgumentParser();p.add_argument('--robot-id', type=int, required=True);p.add_argument('--camera-id', default='side');p.add_argument('--device', default='/dev/video0');p.add_argument('--host', required=True);p.add_argument('--port', type=int, default=5100);p.add_argument('--fps', type=float, default=15);p.add_argument('--width', type=int, default=640);p.add_argument('--height', type=int, default=480);p.add_argument('--quality', type=int, default=85);p.add_argument('--pose-max-age', type=float, default=.6);p.add_argument('--packet-interval-us',type=float,default=0);p.add_argument('--frame-log');p.add_argument('--active', action='store_true')
    p.add_argument('--camera-side', choices=('left', 'right'), default='right')
    a=p.parse_args(remove_ros_args()[1:])
    if a.fps <= 0 or a.pose_max_age <= 0 or a.packet_interval_us < 0 or not 1 <= a.quality <= 100: p.error('invalid fps, pose age or quality')
    class Sender(Node):
        def __init__(self):
            super().__init__('strawberry_udp_sender');self.pose=None;self.enabled=a.active;self.cap=None;self.sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);self.stream=str(uuid.uuid4());self.frame=0;self.sent=0;self.bytes=0;self.captured=0;self.encode_ms=deque(maxlen=1800);self.log=open(a.frame_log,'a',buffering=1) if a.frame_log else None;self.start=time.monotonic()
            qos=QoSProfile(history=HistoryPolicy.KEEP_LAST,depth=5,reliability=ReliabilityPolicy.BEST_EFFORT)
            self.create_subscription(RobotPose,f'/mate{a.robot_id}/robot_pose',self.on_pose,qos)
            self.create_service(SetBool,'~/enable',self.enable);self.capture_timer=self.create_timer(1/a.fps,self.tick);self.create_timer(10,self.report)
            if not self.enabled:self.capture_timer.cancel()
        def on_pose(self,msg):
            if msg.robot_id == a.robot_id:self.pose=msg
        def enable(self,req,res):
            changed = self.enabled != req.data
            self.enabled=req.data
            if not self.enabled and self.cap is not None:self.cap.release();self.cap=None
            if changed:
                if self.enabled:
                    self.stream=str(uuid.uuid4());self.frame=0;self.capture_timer.reset()
                else:self.capture_timer.cancel()
            res.success=True;res.message='enabled' if self.enabled else 'disabled';return res
        def tick(self):
            if not self.enabled:return
            if self.cap is None:
                self.cap=cv2.VideoCapture(a.device)
                if not self.cap.isOpened():self.cap.release();self.cap=None;self.get_logger().error('camera open failed');return
                self.cap.set(cv2.CAP_PROP_FRAME_WIDTH,a.width);self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT,a.height);self.cap.set(cv2.CAP_PROP_FPS,a.fps)
            ok,img=self.cap.read();capture=self.get_clock().now().nanoseconds / 1e9
            if not ok:self.get_logger().error('camera capture failed');return
            self.captured+=1;encode_start=time.monotonic()
            ok,jpeg=cv2.imencode('.jpg',img,[cv2.IMWRITE_JPEG_QUALITY,a.quality])
            self.encode_ms.append((time.monotonic()-encode_start)*1000)
            if not ok:return
            pose=self.pose;stamp=(pose.stamp.sec+pose.stamp.nanosec/1e9) if pose else None;age=(capture-stamp)*1000 if stamp is not None else None
            valid=bool(pose and pose.localized and age is not None and 0<=age<=a.pose_max_age*1000)
            meta={'version':1,'robot_id':a.robot_id,'camera_id':a.camera_id,'camera_side':a.camera_side,'stream_id':self.stream,'frame_id':self.frame,'capture_timestamp':capture,'pose_timestamp':stamp,'pose_age_ms':age,'pose_valid':valid,'coordinate_frame':'map','x':float(pose.x) if valid else None,'y':float(pose.y) if valid else None,'yaw':float(pose.yaw) if valid else None,'speed':float(pose.speed) if valid else None,'pose_source':'robot_pose_message_stamp'}
            try:
                for packet in packetize(jpeg.tobytes(),meta):
                    self.sock.sendto(packet,(a.host,a.port));self.bytes+=len(packet)
                    if a.packet_interval_us:time.sleep(a.packet_interval_us/1_000_000)
                self.sent+=1
                if self.log:self.log.write(json.dumps({'stream_id':self.stream,'frame_id':self.frame,'capture_timestamp':capture,'pose_timestamp':stamp,'pose_age_ms':age,'pose_valid':valid,'bytes':len(jpeg),'sent_timestamp':time.time()})+'\n')
                self.frame+=1
            except (OSError,ValueError) as exc:self.get_logger().error(str(exc))
        def report(self):
            values=sorted(self.encode_ms);mean=sum(values)/len(values) if values else 0.;p95=values[int(.95*(len(values)-1))] if values else 0.
            self.get_logger().info(f'active={self.enabled} captured={self.captured} frames={self.sent} bytes={self.bytes} encode_mean_ms={mean:.2f} encode_p95_ms={p95:.2f} elapsed={time.monotonic()-self.start:.1f}')
        def destroy_node(self):
            if self.cap is not None:self.cap.release()
            self.sock.close()
            if self.log:self.log.close()
            return super().destroy_node()
    rclpy.init();node=Sender()
    try:rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):pass
    finally:
        if rclpy.ok():node.report()
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
