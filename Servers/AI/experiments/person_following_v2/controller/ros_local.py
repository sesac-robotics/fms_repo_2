"""Executable local ROS observer; diagnostics only, never publishes motor commands."""
import argparse
import hashlib
import json
from pathlib import Path
import time
import threading
import queue
import sys


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config',required=True)
    p.add_argument('--log',required=True)
    p.add_argument('--source-module',help='Trusted local module: run(offer, closed, stop_event); owns no second camera')
    p.add_argument('--stdin-v1',action='store_true',help='Direct local producer JSONL; no ROS observation publisher needed')
    p.add_argument('--seconds',required=True,type=float)
    args=p.parse_args()
    if not 0 < args.seconds <= 30: raise ValueError('Bounded diagnostic window required')
    log=Path(args.log).open('x')
    deadline=time.monotonic()+args.seconds
    from target_hook import TargetHook
    hook=TargetHook()
    producer_stop=threading.Event()
    inbox=queue.Queue(maxsize=1)
    input_ended=threading.Event()
    def read_local():
        try:
            for line in sys.stdin:
                if len(line)>8192: raise ValueError('Oversized observation')
                item=json.loads(line)
                try: inbox.get_nowait()
                except queue.Empty: pass
                inbox.put_nowait(item)
        finally: input_ended.set()
    if args.stdin_v1: threading.Thread(target=read_local,daemon=True).start()
    if args.source_module:
        import importlib
        source=importlib.import_module(args.source_module)
        def run_source():
            try: source.run(hook.offer,hook.close,producer_stop)
            finally: hook.close()
        threading.Thread(target=run_source,daemon=True).start()
    cfg=json.loads(Path(args.config).read_text())
    control=Path(cfg['control_yaml'])
    if hashlib.sha256(control.read_bytes()).hexdigest()!=cfg['control_sha256']:
        raise ValueError('Configuration provenance mismatch')
    # Deferred ROS imports; no motor_node/vendor/serial module import.
    import rclpy
    from rclpy.node import Node
    from rclpy.time import Time
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan,JointState
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer, TransformException
    from person_following.settings import read_yaml
    from person_following.sensor_fusion.scan import Scan,matrix
    from person_following.robot_control.actuation import load_profile,stamp_ns
    from local_follow import LocalFollow
    profile_path=Path(cfg['profile'])
    if hashlib.sha256(profile_path.read_bytes()).hexdigest()!=cfg['profile_sha256']:
        raise ValueError('Profile provenance mismatch')
    profile=load_profile(profile_path)
    safety=read_yaml(control)['spatial']['vision_safety']
    core=LocalFollow(cfg['controller'],cfg['settings'],safety)
    if cfg.get('selection') is not None:
        core.select(**cfg['selection'])
    class Observer(Node):
        def __init__(self):
            super().__init__('pfv2_local_no_motion')
            self.buffer=Buffer()
            self.last_scan=-1
            self.odom=None
            self.joints=None
            self.observation_count=0
            self.scan_count=0
            self.scan_diagnostic=None
            self.tf_count=0
            self.create_subscription(Odometry,profile['odom_topic'],self.odometry,qos_profile_sensor_data)
            self.create_subscription(JointState,cfg['joint_state_topic'],self.joint_state,qos_profile_sensor_data)
            self.create_subscription(TFMessage,profile['tf_topic'],self.dynamic,50)
            from rclpy.qos import QoSProfile,DurabilityPolicy
            self.create_subscription(TFMessage,profile['tf_static_topic'],self.static,
                                     QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.create_subscription(LaserScan,profile['scan_topic'],self.scan,qos_profile_sensor_data)
            self.create_subscription(String,cfg['observation_topic'],self.observation,1)
            self.create_subscription(String,cfg['operator_stop_topic'],lambda _:core.stop(),1)
            self.publisher=self.create_publisher(String,cfg['diagnostic_topic'],1)
            from rclpy.clock import Clock,ClockType
            self.create_timer(.005,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))
        def odometry(self,msg):
            self.odom=dict(received_ns=time.monotonic_ns(),stamp_ns=stamp_ns(msg.header.stamp),frame=msg.header.frame_id,linear_x=msg.twist.twist.linear.x,angular_z=msg.twist.twist.angular.z)
        def joint_state(self,msg):
            self.joints=dict(received_ns=time.monotonic_ns(),stamp_ns=stamp_ns(msg.header.stamp),names=list(msg.name),velocity_radps=list(msg.velocity))
            # Existing JointState has no watchdog/torque registers: never fabricate them.
        def dynamic(self,msg):
            self.tf_count+=len(msg.transforms)
            for t in msg.transforms:self.buffer.set_transform(t,'local_tf')
        def static(self,msg):
            self.tf_count+=len(msg.transforms)
            for t in msg.transforms:self.buffer.set_transform_static(t,'local_tf_static')
        def observation(self,msg):
            self.observation_count+=1
            try:core.receive(json.loads(msg.data),time.monotonic_ns())
            except (ValueError,TypeError,KeyError):core.stop()
        def scan(self,msg):
            self.scan_count+=1
            wall,tick=time.time_ns(),time.monotonic_ns()
            stamp=stamp_ns(msg.header.stamp)
            data=None
            try:
                if stamp<=self.last_scan or msg.header.frame_id!=profile['scan_frame']:
                    raise ValueError('unordered/frame mismatch')
                tf=self.buffer.lookup_transform(profile['base_frame'],msg.header.frame_id,Time(nanoseconds=stamp))
                data=Scan(stamp,msg.header.frame_id,msg.angle_min,msg.angle_increment,msg.range_min,msg.range_max,
                          msg.scan_time,msg.time_increment,tuple(msg.ranges),wall,tick/1e9,base_from_scan=matrix(tf.transform))
                self.last_scan=stamp
            except (ValueError,TransformException):pass
            core.scan(data,tick,'local_scan_or_tf_unavailable' if data is None else None)
            if data is not None and core.lidar.scan is not None:
                from person_following.sensor_fusion.path_safety import path_geometry
                distances,coverage,_,details=path_geometry(data,safety)
                az,good,ranges,clearance,supply,gap=details
                self.scan_diagnostic=dict(stamp_ns=stamp,receive_ns=wall,stamp_age_ns=wall-stamp,frame=msg.header.frame_id,base_from_scan=data.base_from_scan.tolist(),good_beams=int(good.sum()),total_beams=len(ranges),supply=bool(supply),largest_forward_gap_deg=float(gap),max_forward_gap_deg=safety['max_forward_gap_deg'],coverage=bool(coverage),distances=distances)
            else:
                self.scan_diagnostic=dict(stamp_ns=stamp,receive_ns=wall,frame=msg.header.frame_id,fault=core.lidar.scan_fault)
        def tick(self):
            if args.source_module: hook.drain(core)
            if args.stdin_v1:
                try:
                    item=inbox.get_nowait()
                    self.observation_count+=1
                    core.receive(item,time.monotonic_ns())
                except queue.Empty: pass
                except (ValueError,TypeError,KeyError): core.stop()
                if input_ended.is_set(): core.stop()
            if time.monotonic()>=deadline:
                core.stop()
                raise SystemExit(0)
            out=core.output(time.monotonic_ns(),time.time_ns())
            msg=String();msg.data=json.dumps(dict(linear_mps=out[0],angular_radps=out[1],ready=False))
            self.publisher.publish(msg)
            log.write(json.dumps(dict(tick_ns=time.monotonic_ns(),output=json.loads(msg.data),scan_count=self.scan_count,scan_diagnostic=self.scan_diagnostic,tf_count=self.tf_count,observation_count=self.observation_count,odom=self.odom,joints=self.joints,lidar_fault=core.lidar.scan_fault,blocked=core.lidar.blocked,stopped=core.stopped,motor_fault=core.fault,watchdog_evidence='unavailable'))+'\n')
            log.flush()
    rclpy.init()
    node=Observer()
    try:rclpy.spin(node)
    finally:
        producer_stop.set();hook.close();core.stop();node.destroy_node();rclpy.shutdown();log.close()


if __name__=='__main__':main()
