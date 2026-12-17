"""045: execute a reserved local path without graph replanning (no ROS)."""
import math

FORWARD = 'FollowPathCall'
REVERSE = 'FollowPathReverse'
CHECKER = 'general_goal_checker'


def validate(poses, controller, checker, fits):
    if controller not in (FORWARD, REVERSE) or checker != CHECKER:
        raise ValueError('unsupported local controller/checker')
    if not 2 <= len(poses) <= 1200:
        raise ValueError('local path needs 2..1200 poses')
    if any(len(p) != 3 or not all(math.isfinite(v) for v in p) for p in poses):
        raise ValueError('non-finite local pose')
    length = 0.0
    sign = -1 if controller == REVERSE else 1
    for a, b in zip(poses, poses[1:]):
        distance = math.dist(a[:2], b[:2])
        turn = math.remainder(b[2] - a[2], math.tau)
        if distance > 0.04 or abs(turn) > math.radians(20):
            raise ValueError('sparse path or sharp turn')
        if distance > 1e-6:
            projection = ((b[0]-a[0])*math.cos(a[2]) + (b[1]-a[1])*math.sin(a[2])) * sign
            if projection / distance < math.cos(math.radians(80)):
                raise ValueError('path direction does not match controller')
        length += distance
        steps = max(1, math.ceil(distance / 0.005))
        for k in range(steps + 1):
            t = k / steps
            if not fits(a[0]+t*(b[0]-a[0]), a[1]+t*(b[1]-a[1]), a[2]+t*turn):
                raise ValueError('local path footprint intersects map')
    if not 0.005 <= length <= 2.5:
        raise ValueError('local path length outside 0.005..2.5 m')


class LocalRun:
    """Own the actuator until Nav2 termination AND fresh stationary odometry.

    An obstacle ends this attempt after stopping. The FMS keeps occupation and
    decides the next request. No autonomous detour outside its reservation.
    """
    def __init__(self, poses, controller, now):
        self.poses = [tuple(p) for p in poses]
        self.controller = controller
        self.started = now
        self.phase = 'ready'
        self.sent = False
        self.reason = ''
        self.success = False
        self.nav_succeeded = False
        self.canceled = False
        self.still_since = None
        self.finished = False

    def cancel(self, io, reason='canceled', canceled=True):
        if self.finished:
            return
        self.reason, self.success = reason, False
        self.nav_succeeded = False
        self.canceled = self.canceled or canceled
        if not self.sent:
            self.finished = True
            self.phase = 'done'
            return
        if self.sent and self.phase != 'stopping':
            io.local_cancel()
        io.cmd(0.0, 0.0)
        self.phase = 'stopping'

    def tick(self, io, now):
        if self.finished:
            return
        sample = io.local_sample(now)
        if self.phase == 'ready':
            if sample is None:
                self.cancel(io, 'fresh pose/odometry unavailable', False)
            else:
                pose, stationary = sample
                if (not stationary or math.dist(pose[:2], self.poses[0][:2]) > 0.06
                        or abs(math.remainder(pose[2]-self.poses[0][2], math.tau)) > math.radians(20)):
                    self.cancel(io, 'local start pose changed or robot moving', False)
                elif not io.path_ready():
                    self.cancel(io, 'FollowPath action unavailable', False)
                else:
                    io.local_watch(self.poses)
                    reason = io.obstacle_check(now)
                    if reason:
                        self.cancel(io, str(reason), False)
                    else:
                        io.path_send(self.poses, self.controller, CHECKER)
                        self.sent, self.phase = True, 'driving'
        if self.phase == 'driving':
            result = io.nav_result()
            reason = ('fresh pose/odometry unavailable' if sample is None else io.obstacle_check(now))
            if reason or now-self.started > 90:
                self.cancel(io, str(reason or 'local move timeout'), False)
            elif result is not None:
                self.nav_succeeded = result == 'SUCCEEDED'
                self.reason = 'Nav2 result: '+str(result)
                self.phase = 'stopping'
        if self.phase == 'stopping':
            io.cmd(0.0, 0.0)
            terminal = not self.sent or io.nav_result() is not None
            if terminal and sample is not None and sample[1]:
                if self.still_since is None:
                    self.still_since = now
                if now-self.still_since >= 0.4:
                    pose = sample[0]
                    self.success = (self.nav_succeeded and not self.canceled
                                    and math.dist(pose[:2], self.poses[-1][:2]) <= 0.06
                                    and abs(math.remainder(pose[2]-self.poses[-1][2], math.tau)) <= math.radians(12))
                    if self.success:
                        self.reason = 'arrived'
                    elif self.nav_succeeded:
                        self.reason = 'final pose mismatch after stopping'
                    self.finished = True
                    self.phase = 'done'
            else:
                self.still_since = None
