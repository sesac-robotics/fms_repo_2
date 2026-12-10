"""W1 injected Controller module: common controller plus local ROS snapshots."""
import importlib.util
import json
import os
from pathlib import Path
import threading
import time
from controller import Controller as BaseController,NoMotionSink


class Controller(BaseController):
    def __init__(self,**kwargs):
        super().__init__(**kwargs)
        self.lock=threading.RLock()
        self.stop_event=threading.Event()
        self.snapshots={}
        self.thread=threading.Thread(target=self.observe,daemon=True)
        self.thread.start()

    def observe(self):
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy
        from sensor_msgs.msg import LaserScan,JointState
        from nav_msgs.msg import Odometry
        from tf2_msgs.msg import TFMessage
        from tf2_ros import Buffer,TransformException
        from rclpy.time import Time
        from person_following.sensor_fusion.scan import Scan,matrix
        from person_following.sensor_fusion.path_safety import path_geometry
        from person_following.settings import read_yaml
        import hashlib
        cfg=json.loads(Path(os.environ['PFV2_LOCAL_CONFIG']).read_text())
        for key in ('profile','control'):
            assert hashlib.sha256(Path(cfg[key]).read_bytes()).hexdigest()==cfg[key+'_sha256']
        from person_following.robot_control.actuation import load_profile,stamp_ns
        profile=load_profile(Path(cfg['profile']))
        safety=read_yaml(Path(cfg['control']))['spatial']['vision_safety']
        rclpy.init(domain_id=profile['ros_domain_id']);node=Node('pfv2_simultaneous_no_motion');buf=Buffer()
        def tf(msg,static=False):
            for t in msg.transforms:
                (buf.set_transform_static if static else buf.set_transform)(t,'local')
        def scan(msg):
            received=time.time_ns();tick=time.monotonic_ns()
            snapshot=dict(received_ns=tick,stamp_ns=stamp_ns(msg.header.stamp),frame=msg.header.frame_id,valid=False)
            try:
                assert msg.header.frame_id==profile['scan_frame']
                tr=buf.lookup_transform(profile['base_frame'],msg.header.frame_id,Time(nanoseconds=snapshot['stamp_ns']))
                data=Scan(snapshot['stamp_ns'],msg.header.frame_id,msg.angle_min,msg.angle_increment,msg.range_min,msg.range_max,msg.scan_time,msg.time_increment,tuple(msg.ranges),received,tick/1e9,base_from_scan=matrix(tr.transform))
                if data.valid():
                    distances,coverage,_,details=path_geometry(data,safety)
                    snapshot.update(valid=0<=received-data.stamp_ns<300000000,coverage=bool(coverage),gap_deg=float(details[-1]),supply=bool(details[-2]),distances=distances,base_from_scan=data.base_from_scan.tolist())
            except (AssertionError,ValueError,TransformException):pass
            with self.lock:self.snapshots['scan']=snapshot
        def telemetry(key,msg):
            snapshot=dict(received_ns=time.monotonic_ns(),stamp_ns=stamp_ns(msg.header.stamp))
            if key=='odom':snapshot.update(linear_x=msg.twist.twist.linear.x,angular_z=msg.twist.twist.angular.z)
            else:snapshot.update(names=list(msg.name),velocity=list(msg.velocity))
            with self.lock:self.snapshots[key]=snapshot
        node.create_subscription(TFMessage,profile['tf_topic'],tf,50)
        node.create_subscription(TFMessage,profile['tf_static_topic'],lambda m:tf(m,True),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_subscription(LaserScan,profile['scan_topic'],scan,qos_profile_sensor_data)
        node.create_subscription(Odometry,profile['odom_topic'],lambda m:telemetry('odom',m),qos_profile_sensor_data)
        node.create_subscription(JointState,cfg['joint_topic'],lambda m:telemetry('joints',m),qos_profile_sensor_data)
        try:
            while not self.stop_event.is_set():rclpy.spin_once(node,timeout_sec=.05)
        finally:node.destroy_node();rclpy.shutdown()

    def receive(self,item,receive_ns):
        with self.lock:
            accepted=super().receive(item,receive_ns)
            now=time.monotonic_ns()
            snapshots=json.loads(json.dumps(self.snapshots))
            for value in snapshots.values():value['age_ns']=now-value['received_ns']
            with Path(os.environ['PFV2_SIMULTANEOUS_LOG']).open('a') as log:
                log.write(json.dumps(dict(received_ns=receive_ns,target=item,accepted=accepted,local=snapshots,output=[0.,0.],ready=False))+'\n')
            return accepted

    def disconnect(self):
        with self.lock:super().disconnect()
        # EOF retires ROS observer too; new app epoch creates new instance.
        self.stop_event.set()
        if threading.current_thread() is not self.thread:
            self.thread.join(timeout=2.)
