#!/usr/bin/env python3
"""ROS integration fixture. No physical participants, no camera, no real planner or motor."""
import math
import os
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.task import Future
from farmmate_msgs.msg import FollowCommand as C
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.msg import Transition
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

from geometry_msgs.msg import Twist
from nav2_msgs.action import FollowPath, NavigateToPose
NS = '/pf1217_sim'
OUT, RAW = NS + '/filtered_probe', NS + '/nav_request'


class Fixture(Node):
    def __init__(self):
        super().__init__('test_fixture', namespace=NS, use_global_arguments=False)
        self.scan = self.create_publisher(LaserScan, 'scan', 1)
        self.odom = self.create_publisher(Odometry, 'odom', 1)
        self.fm = self.create_publisher(C, 'follow_cmd', 10)
        self.raw = self.create_publisher(Twist, RAW, 1)
        self.create_subscription(Twist, OUT, self.recv, 10)
        self.chg = self.create_client(ChangeState, 'collision_monitor/change_state')
        self.blocker, self.no_scan = None, False
        self.yaw, self.yaw_sim, self.scan_states, self.sim_time = 0., False, [], time.monotonic()
        from nav2_msgs.msg import CollisionMonitorState
        self.create_subscription(CollisionMonitorState, NS + '/monitor_state',
                                 lambda m: self.scan_states.append(m.polygon_name), 10)
        self.output, self.n, self.goals, self.cancel_requests = None, 0, [], 0
        self.test_goal, self.complete = None, None
        self.action = ActionServer(self, NavigateToPose, 'navigate_to_pose', self.execute,
                                   callback_group=ReentrantCallbackGroup(), cancel_callback=self.cancel)
        # 12-17: PURSUE now sends a straight path to the team controller (follow_path); same fake behaviour
        self.path_action = ActionServer(self, FollowPath, 'follow_path', self.execute,
                                        callback_group=ReentrantCallbackGroup(), cancel_callback=self.cancel)
        self.path_goals = []
        self.create_timer(.04, self.sense)

    def recv(self, m):
        self.output = (m.linear.x, m.angular.z)
        self.n += 1

    def sense(self):
        stamp = self.get_clock().now().to_msg()
        pose = Odometry()
        pose.header.stamp = stamp
        pose.header.frame_id, pose.child_frame_id = 'odom', 'base_footprint'
        if self.yaw_sim and self.output is not None:
            self.yaw += min(.10, time.monotonic() - self.sim_time) * self.output[1]
        self.sim_time = time.monotonic()
        pose.pose.pose.orientation.z = math.sin(self.yaw / 2.)
        pose.pose.pose.orientation.w = math.cos(self.yaw / 2.)
        self.odom.publish(pose)
        if not self.no_scan:
            scan = LaserScan()
            scan.header.stamp, scan.header.frame_id = stamp, 'base_footprint'
            scan.angle_min, scan.angle_max, scan.angle_increment = -math.pi, math.pi, math.pi / 180
            scan.range_min, scan.range_max = .01, 8.
            scan.ranges = [2.] * 361
            if self.blocker:
                index, radius = self.blocker
                scan.ranges[index] = radius
            self.scan.publish(scan)
        if self.test_goal is not None:
            # Deliberately keep sending during cancellation. The supervisor must refuse it.
            t = Twist()
            t.linear.x = .08
            t.angular.z = .1
            self.raw.publish(t)

    def send(self, action=C.UPDATE, reason=C.REASON_NONE, theta=0., d=.5, card='cardA'):
        m = C(robot_id=2, action=action, reason=reason, person_id=card,
              theta_deg=float(theta), distance_m=float(d), stamp=self.get_clock().now().to_msg())
        self.fm.publish(m)

    async def execute(self, handle):
        req = handle.request
        if hasattr(req, 'path'):                   # FollowPath: the last pose is the goal
            self.path_goals.append(req)
            self.goals.append(req.path.poses[-1])
        else:
            self.goals.append(req.pose)
        self.test_goal, self.complete = handle, Future()
        result = await self.complete
        if result == 'cancel':
            handle.canceled()
        elif result == 'success':
            handle.succeed()
        else:
            handle.abort()
        self.test_goal = None
        return FollowPath.Result() if hasattr(handle.request, 'path') else NavigateToPose.Result()

    def cancel(self, handle):
        self.cancel_requests += 1
        return CancelResponse.ACCEPT


import subprocess
import signal
if os.getenv('RMW_IMPLEMENTATION') != 'rmw_cyclonedds_cpp' or os.getenv('ROS_DOMAIN_ID') != '217' or os.getenv('ROS_LOCALHOST_ONLY') != '1':
    raise SystemExit('Use isolated CycloneDDS domain 217 and localhost only')

rclpy.init(args=[])
f=Fixture(); e=SingleThreadedExecutor(); e.add_node(f)
pub=f.create_publisher(C, '/mate2/follow_cmd', 10)
commands=[]; requests=[]; filtered=[]
f.create_subscription(Twist,'cmd_vel',lambda m: commands.append((time.monotonic(),m.linear.x,m.angular.z)),10)
f.create_subscription(Twist,'follow_velocity_request',lambda m: requests.append((time.monotonic(),m.linear.x,m.angular.z)),10)
f.create_subscription(Twist,'follow_velocity_filtered',lambda m: filtered.append((time.monotonic(),m.linear.x,m.angular.z)),10)
repo=str(Path(__file__).resolve().parents[1])
log=open('/tmp/pinky-existing-main.log','w')
proc=subprocess.Popen(['bash', repo+'/run.sh','--fms','2','--ns','/pf1217_sim','--team-nav2','1'],cwd=repo,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
def send(action=C.UPDATE,reason=C.REASON_NONE,theta=0.,d=.5):
 pub.publish(C(robot_id=2,action=action,reason=reason,person_id='cardA',theta_deg=theta,distance_m=d,stamp=f.get_clock().now().to_msg()))
def run(seconds,refresh=None):
 end=time.monotonic()+seconds; due=0
 while time.monotonic()<end:
  if proc.poll() is not None:raise RuntimeError('main exited '+str(proc.returncode))
  if refresh and time.monotonic()>=due:refresh();due=time.monotonic()+.15
  e.spin_once(timeout_sec=.01)
try:
 run(4.)
 send(C.START,theta=20.)
 run(2.,lambda:send(theta=20.))
 assert any(abs(x[2])>.02 for x in commands),('no pivot',commands[-5:])
 assert requests and filtered, ('no monitor pipeline',len(requests),len(filtered))
 print('PASS existing main FM -> direct FOLLOW -> collision monitor -> simulated cmd_vel',flush=True)
 f.blocker=(270,.11)
 run(1.,lambda:send(theta=20.))
 assert commands and abs(commands[-1][2])<.001,('wall not stopped',commands[-5:])
 print('PASS existing main FOLLOW stops at virtual side wall',flush=True)
 f.blocker=None
 run(.8,lambda:send(theta=0.))
 goal_count=len(f.goals)
 run(1.)
 assert len(f.goals)==goal_count, 'missing FM updates must not start PURSUE'
 assert commands and commands[-1][1:]==(0.,0.), ('stale FM did not stop',commands[-5:])
 print('PASS missing FM updates stop without PURSUE',flush=True)
 send(C.START,theta=0.)
 run(.8,lambda:send(theta=0.))
 send(C.PAUSE,reason=C.REASON_PAUSED)
 run(.6)
 assert commands and commands[-1][1:]==(0.,0.), ('pause did not stop',commands[-5:])
 print('PASS FM PAUSE stops direct FOLLOW',flush=True)
 send(C.START,reason=C.REASON_RESUMED,theta=0.)
 run(.8,lambda:send(theta=0.))
 run(2.,lambda:send(reason=C.REASON_LOST,d=0.))
 assert f.goals, ('PURSUE no goal',commands[-5:])
 # 12-17: PURSUE = straight path to the controller (FollowPath), not NavigateToPose
 pg=f.path_goals[-1] if f.path_goals else None
 assert pg is not None and pg.controller_id=='FollowPath' and pg.goal_checker_id=='general_goal_checker', 'PURSUE not a FollowPath line'
 ps=pg.path.poses
 assert len(ps)>=2 and ps[0].header.frame_id=='odom' and all(math.dist((a.pose.position.x,a.pose.position.y),(b.pose.position.x,b.pose.position.y))<=.021 for a,b in zip(ps,ps[1:])), 'line poses'
 print('PASS existing main sends PURSUE straight line to simulated FollowPath',flush=True)
 send(reason=C.REASON_LOST,d=0.)
 run(.38)
 assert f.cancel_requests == 0, 'LOST 지연 0.38초에 활성 Nav2 목표가 취소됨'
 send(reason=C.REASON_LOST,d=0.)
 run(.1)
 assert f.cancel_requests == 0, '새 LOST를 받았는데 활성 Nav2 목표가 취소됨'
 print('통과: 0.3초가 넘는 짧은 LOST 지연에도 PURSUE 유지',flush=True)
 run(.8)
 assert f.cancel_requests == 1 and f.complete is not None, 'FM 명령이 끊겨도 Nav2를 취소하지 않음'
 f.complete.set_result('cancel')
 run(.3)
 print('통과: FM 연결이 끊기면 PURSUE 목표 취소',flush=True)
 send(C.START,theta=0.)
 run(.8,lambda:send(theta=0.))
 run(2.,lambda:send(reason=C.REASON_LOST,d=0.))
 assert len(f.goals)>=2 and f.complete is not None, '새 PURSUE 목표가 없음'
 cancel_before=f.cancel_requests
 run(.8,lambda:send(theta=10.))
 assert f.cancel_requests>cancel_before and f.complete is not None, 'cancel missing'
 snap=time.monotonic()
 run(.5,lambda:send(theta=10.))
 assert not any(abs(v)>.001 or abs(w)>.001 for t,v,w in commands if t>snap), ('movement before nav terminal',commands[-8:])
 print('PASS no direct command before cancel terminal result',flush=True)
 f.complete.set_result('cancel')
 run(1.,lambda:send(theta=10.))
 assert any(v>.001 or abs(w)>.001 for _,v,w in commands[-15:]),('no reacquire movement',commands[-10:])
 print('PASS existing main resumes after Nav2 terminal',flush=True)
 goal_before=len(f.goals)
 run(2.,lambda:send(reason=C.REASON_LOST,d=0.))
 assert len(f.goals)>goal_before and f.complete is not None, 'second PURSUE missing'
 f.complete.set_result('success')
 run(1.,lambda:send(reason=C.REASON_LOST,d=0.))
 assert any(abs(w)>.01 and abs(v)<.001 for _,v,w in commands[-15:]), ('SEARCH did not pivot',commands[-15:])
 print('PASS existing main PURSUE terminal -> SEARCH pivot',flush=True)
 f.blocker=(270,.11)
 run(.8,lambda:send(reason=C.REASON_LOST,d=0.))
 # 12-17 user trial: SEARCH turns skip the collision monitor, so a side wall no longer stops the pivot.
 # assert commands and abs(commands[-1][2])<.001, ('SEARCH wall not stopped',commands[-8:])   # before 12-17
 assert commands and abs(commands[-1][2])>.01, ('SEARCH pivot should bypass the monitor (12-17)',commands[-8:])
 print('PASS existing main SEARCH keeps pivoting at virtual side wall (monitor bypass, 12-17)',flush=True)
 f.blocker=None
 run(.8,lambda:send(theta=0.))
 f.no_scan=True
 run(1.,lambda:send(theta=0.))
 assert commands and commands[-1][1:]==(0.,0.), ('scan loss did not stop',commands[-8:])
 print('PASS scan loss stops FOLLOW',flush=True)
 f.no_scan=False
 run(.8,lambda:send(theta=0.))
 children=Path(f'/proc/{proc.pid}/task/{proc.pid}/children').read_text().split()
 monitors=[int(pid) for pid in children if b'follow_collision_monitor' in Path(f'/proc/{pid}/cmdline').read_bytes()]
 assert len(monitors)==1, ('monitor process not found',children)
 os.kill(monitors[0],signal.SIGKILL)
 deadline=time.monotonic()+4
 while proc.poll() is None and time.monotonic()<deadline:
  send(theta=0.)
  e.spin_once(timeout_sec=.05)
 assert proc.poll() is not None, 'main did not stop when monitor died'
 spin_deadline=time.monotonic()+.2
 while time.monotonic()<spin_deadline:e.spin_once(timeout_sec=.01)
 assert commands and commands[-1][1:]==(0.,0.), ('monitor death did not publish zero',commands[-8:])
 print('PASS monitor death publishes zero and exits',flush=True)
finally:
 if proc.poll() is None:
  os.killpg(proc.pid, signal.SIGTERM)
 try:proc.wait(timeout=5)
 except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
 log.close();e.shutdown();f.destroy_node();rclpy.shutdown()
