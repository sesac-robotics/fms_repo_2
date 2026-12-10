"""Task-owned local stdin v1 -> ROS String bridge; no inference/camera access."""
import argparse
import json
import sys


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--topic',required=True)
    args=p.parse_args()
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
    rclpy.init();node=Node('pfv2_local_observation_bridge')
    pub=node.create_publisher(String,args.topic,1)
    last=None
    try:
        for line in sys.stdin:
            item=json.loads(line)
            required=('schema_version','source','source_epoch','sequence','frame_sequence','capture_clock_id','capture_time_ns','publish_time_ns','target_id','lock_generation','status','bbox_xyxy','confidence')
            if any(k not in item for k in required) or item['schema_version']!=1:raise ValueError('v1 required')
            # Preserve W1 unknown range/clock: never assign target or convert time.
            msg=String();msg.data=json.dumps(item,allow_nan=False);pub.publish(msg)
            rclpy.spin_once(node,timeout_sec=0)
            last=item
    finally:
        if last is not None:
            item=dict(last,status='invalid',bbox_xyxy=None,confidence=0.,range_m=None,bearing_rad=None)
            item['sequence']+=1;item['frame_sequence']+=1
            msg=String();msg.data=json.dumps(item,allow_nan=False);pub.publish(msg)
            rclpy.spin_once(node,timeout_sec=0)
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
