"""DDS software peer only. Run on isolated ROS_DOMAIN_ID=87; no motor hardware."""
import os
assert os.environ.get('ROS_DOMAIN_ID') == '87'
import sys
sys.path.append('/usr/lib/python3/dist-packages')
import threading
import time
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import UInt32, Int32MultiArray
from cctv_ros_transport import RosPanTilt
ctx=Context(); rclpy.init(context=ctx)
peer=rclpy.create_node('software_esp32_peer', context=ctx)
pub=peer.create_publisher(Int32MultiArray,'/cctv/pan_tilt/status',1)
state=[0,90,90,0,0]
commands=[]
def receive(msg):
    seq,key=msg.data>>8,chr(msg.data&255)
    commands.append(key); state[0]=seq
    if key=='c': state[1:]=[90,90,1,0]
    if key=='a': state[1]-=1
    if key=='x': state[3:]=[0,1]
    pub.publish(Int32MultiArray(data=state))
sub=peer.create_subscription(UInt32,'/cctv/pan_tilt/command',receive,1)
timer=peer.create_timer(.1,lambda:pub.publish(Int32MultiArray(data=state)))
ex=SingleThreadedExecutor(context=ctx); ex.add_node(peer)
t=threading.Thread(target=ex.spin); t.start()
try:
    client=RosPanTilt()
    try:
        assert client.send('c')==(90,90)
        assert client.send('a')==(89,90)
        client.check_health()
        client.send('x')
        try:
            client.check_health()
        except RuntimeError:
            pass
        else:
            raise AssertionError('Disabled MCU was accepted')
        client.send('c')
        timer.cancel()
        # Drain any already queued status, then verify freshness timeout.
        for _ in range(5):
            rclpy.spin_once(client.node, timeout_sec=0.02)
        time.sleep(0.7)
        try:
            client.check_health()
        except RuntimeError:
            pass
        else:
            raise AssertionError('Stale status was accepted')
    finally:
        client.close()
    assert commands[-1]=='x' and state[3]==0
    print('PASS: DDS discovery, sequenced ACK, right step, disabled/stale rejection and shutdown x (software peer only)')
finally:
    ex.shutdown(); t.join(); peer.destroy_node(); ctx.shutdown()
