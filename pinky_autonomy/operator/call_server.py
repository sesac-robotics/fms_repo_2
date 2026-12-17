"""Coordinate target endpoint; the operator constructs and executes FollowPath.

    /mateN/orch/coordinate uses farmmate_msgs/CoordinateMove.
    Graph commands and this endpoint share one actuator owner.
"""
import math
import threading
import time

import rclpy
from farmmate_msgs.action import CoordinateMove
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import qos_profile_sensor_data
from rclpy.task import Future

import call_path
import path_plan
import coordinate_plan
import json
from pathlib import Path
from rpp_replay import OccupancyMap1cm, DEFAULT_CARRIER_CFG


class LocalServer:
    def __init__(self, io, runner, cfg):
        self.io, self.runner = io, runner
        self.lock = threading.RLock()
        self.claimed = False
        self.stop_requested = False
        self.handle = self.future = self.run = None
        self.odom = None
        # Reuse 044's configured body polygon so call validation, graph planning,
        # and the scan monitor agree on the carried basket/body dimensions.
        footprint = cfg.get('footprint') or (0.055, -0.177, 0.055)
        self.fit = path_plan.load_map(cfg['map_path'], path_plan.body_corners(footprint))
        self.saved_fixtures = None
        map_yaml = Path(cfg['map_path'])
        self.occ = OccupancyMap1cm(map_yaml.with_suffix('.pgm'), map_yaml)
        profile_path = Path(__file__).with_name('call_profile.json')
        if not profile_path.is_file():
            from ament_index_python.packages import get_package_share_directory
            profile_path = Path(get_package_share_directory('farmmate_mission'))/'config'/'call_profile.json'
        self.profile = {**DEFAULT_CARRIER_CFG, **json.loads(profile_path.read_text())}
        self.profile['footprint'] = path_plan.body_corners(footprint)
        io.local_sample = self.sample
        io.local_watch = self.watch
        io.create_subscription(Odometry, f'{io.pre}/odom', self.on_odom, qos_profile_sensor_data)
        self.server = ActionServer(io, CoordinateMove, f'{io.pre}/orch/coordinate',
                                   execute_callback=self.execute, goal_callback=self.goal,
                                   cancel_callback=self.cancel, callback_group=ReentrantCallbackGroup())

    def on_odom(self, msg):
        v = msg.twist.twist
        speed = (math.hypot(v.linear.x, v.linear.y), abs(v.angular.z))
        if all(math.isfinite(x) for x in speed):
            self.odom = (time.monotonic(), msg.header.stamp, speed)

    def sample(self, now):
        odom = self.odom
        if odom is None or now-odom[0] > 0.4:
            return None
        try:
            tf = self.io.tf_buf.lookup_transform(self.io.map_frame, self.io.base_frame, rclpy.time.Time())
            clock_ns = self.io.get_clock().now().nanoseconds
            for stamp in (tf.header.stamp, odom[1]):
                if abs(clock_ns-(stamp.sec*1000000000+stamp.nanosec)) > 400000000:
                    return None
            tr, q = tf.transform.translation, tf.transform.rotation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            pose = (tr.x, tr.y, yaw)
            if not all(math.isfinite(v) for v in pose):
                return None
            return pose, odom[2][0] < 0.01 and odom[2][1] < 0.03
        except Exception:
            return None

    def decode(self, request):
        if request.frame_id != self.io.map_frame:
            raise ValueError('MAP_FRAME_MISMATCH')
        values = [*request.start, *request.target, *request.bounds, request.yaw, *request.edge]
        if not all(math.isfinite(v) for v in values):
            raise ValueError('NON_FINITE_COORDINATE')
        if request.bounds[0] >= request.bounds[2] or request.bounds[1] >= request.bounds[3]:
            raise ValueError('INVALID_RESERVATION')
        if math.dist(request.start[:2],request.target)>2.5 or (request.use_edge and math.dist(request.edge[:2],request.edge[2:])>5):
            raise ValueError('COORDINATE_RANGE_EXCEEDED')
        sample = self.sample(time.monotonic())
        if sample is None or not sample[1]:
            raise ValueError('FRESH_STATIONARY_POSE_REQUIRED')
        if math.dist(sample[0][:2], request.start[:2]) > 0.06 or abs(math.remainder(sample[0][2]-request.start[2], math.tau)) > math.radians(20):
            raise ValueError('START_POSE_CHANGED')
        return sample[0]

    def goal(self, request):
        with self.lock:
            with self.io.cmd_lock:
                pending = bool(self.io.cmd_queue)
            if self.claimed or self.runner.busy() or pending:
                return GoalResponse.REJECT
            with self.io.lock:
                if self.io.nav_state in ('PENDING', 'ACTIVE'):
                    return GoalResponse.REJECT
            if self.sample(time.monotonic()) is None:
                return GoalResponse.REJECT
            try:
                self.decode(request)
            except (ValueError, TypeError) as exc:
                self.io.log('local path rejected: '+str(exc))
                return GoalResponse.REJECT
            self.claimed = True
            return GoalResponse.ACCEPT

    async def execute(self, handle):
        with self.lock:
            self.handle = handle
            self.future = Future()
            future = self.future
        def prepare():
            try:
                request = handle.request
                start = self.decode(request)
                poses, reverse, info = coordinate_plan.plan(
                    start, tuple(request.target), tuple(request.edge) if request.use_edge else None,
                    request.bounds, self.fit, self.occ, self.profile,
                    yaw=request.yaw if request.use_yaw else None, allow_reverse=request.allow_reverse)
                call_path.validate(poses, call_path.REVERSE if reverse else call_path.FORWARD, call_path.CHECKER, self.fit.fits)
                self.io.log('coordinate plan: '+str(info))
                with self.lock:
                    self.run = call_path.LocalRun(poses, call_path.REVERSE if reverse else call_path.FORWARD, time.monotonic())
            except Exception as exc:
                result = CoordinateMove.Result()
                result.error_code, result.error_msg = 101, str(exc)
                self.io.log('coordinate planning failed: '+str(exc))
                if handle.is_cancel_requested: handle.canceled()
                else: handle.abort()
                with self.lock:
                    self.claimed = False
                    self.stop_requested = False
                    self.handle = self.run = self.future = None
                future.set_result(result)
        threading.Thread(target=prepare, daemon=True).start()
        return await future

    def cancel(self, handle):
        return CancelResponse.ACCEPT

    def watch(self, poses):
        # Full swept footprint follows body yaw even on a reverse path. Local
        # motion must not use graph-only rear charger fixture exemptions.
        with self.io.lock:
            monitor = getattr(self.io, 'mon', None)
            if monitor is not None and self.saved_fixtures is None:
                self.saved_fixtures = monitor.fixtures
                monitor.fixtures = []
        self.io.obstacle_watch(poses[-1], path=poses, reverse=False)

    def tick(self, now):
        if self.run is None:
            return
        if (self.handle.is_cancel_requested or self.stop_requested) and self.run.phase != 'stopping':
            self.run.cancel(self.io)
        pose = self.io.pose()
        if pose and not coordinate_plan.inside(pose, self.handle.request.bounds) and self.run.phase != 'stopping':
            self.run.cancel(self.io, 'OUTSIDE_RESERVATION', False)
        self.run.tick(self.io, now)
        feedback = CoordinateMove.Feedback()
        feedback.distance_to_goal = float(math.dist(self.io.pose()[:2], self.run.poses[-1][:2])) if self.io.pose() else 0.0
        self.handle.publish_feedback(feedback)
        if not self.run.finished:
            return
        self.io.obstacle_watch(None)
        with self.io.lock:
            monitor = getattr(self.io, 'mon', None)
            if monitor is not None and self.saved_fixtures is not None:
                monitor.fixtures = self.saved_fixtures
        self.saved_fixtures = None
        # Local points are not graph nodes. Let the next graph command locate
        # the actual merge node instead of retaining the departure node.
        self.runner.last_node = None
        result = CoordinateMove.Result()
        result.error_code = 0 if self.run.success else 100
        if hasattr(result, 'error_msg'):
            result.error_msg = self.run.reason
        if self.handle.is_cancel_requested:
            self.handle.canceled()
        elif self.run.success:
            self.handle.succeed()
        else:
            self.handle.abort()
        self.io.log('local path ended: '+self.run.reason)
        self.future.set_result(result)
        self.claimed = False
        self.stop_requested = False
        self.handle = self.run = self.future = None

    def stop(self):
        self.stop_requested = True
        if self.run is not None:
            self.run.cancel(self.io)
