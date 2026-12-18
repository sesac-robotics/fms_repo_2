"""Nav2 actions for photo mode: NavigateToPose (goal in the odom frame) and Spin.
status: idle/sent/active/succeeded/failed/rejected/canceled, or dry (dry run: nothing is sent).
seq: replies to an older goal are ignored, so a new goal or cancel() makes them harmless."""
import math
from threading import Lock


class Nav:
    def __init__(self, node, live, prefix='', wait_terminal=False):
        from rclpy.action import ActionClient
        from nav2_msgs.action import NavigateToPose, Spin
        self.NTP, self.Spin, self.live, self.status, self.handle, self.seq = NavigateToPose, Spin, live, 'idle', None, 0
        self._lock = Lock()      # goal callbacks run on the executor; reset/send on the main loop
        self.wait_terminal, self.cancel_requested = wait_terminal, False
        p = prefix.rstrip('/') + '/' if prefix else ''         # '/mate2/' = team Nav2, '' = own nav_map.launch.py
        self.client = ActionClient(node, NavigateToPose, p + 'navigate_to_pose')
        self.spin_client = ActionClient(node, Spin, p + 'spin')
        # 12-17 user: PURSUE = straight line to the last-seen point, sent to the team controller (FollowPath),
        # no planner (the planner found no path to points next to the wall and the robot just stood).
        try:
            from nav2_msgs.action import FollowPath
            from nav_msgs.msg import Path
            from geometry_msgs.msg import PoseStamped
            self.FP, self.Path, self.PoseStamped = FollowPath, Path, PoseStamped
            self.path_client = ActionClient(node, FollowPath, p + 'follow_path')
        except ImportError:                       # test stubs without FollowPath
            self.path_client = None

    def go(self, x, y, yaw):
        g = self.NTP.Goal()
        g.pose.header.frame_id = 'odom'           # stamp 0 = latest transform
        g.pose.pose.position.x, g.pose.pose.position.y = float(x), float(y)
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.send(self.client, g)

    def line(self, x0, y0, x1, y1, step=0.02):
        """Straight path (odom) from (x0, y0) to (x1, y1), one pose per `step` m, all facing along the line.
        Team controller 'FollowPath' (RPP, its own collision check) + 'general_goal_checker' (xy tolerance
        from nav2_follow.yaml while following)."""
        dx, dy = x1 - x0, y1 - y0
        n, yaw = max(1, int(math.hypot(dx, dy) / step)), math.atan2(dy, dx)
        g = self.FP.Goal()
        g.path.header.frame_id = 'odom'           # stamp 0 = latest transform
        for i in range(n + 1):
            ps = self.PoseStamped()
            ps.header.frame_id = 'odom'
            ps.pose.position.x, ps.pose.position.y = float(x0 + dx * i / n), float(y0 + dy * i / n)
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            g.path.poses.append(ps)
        g.controller_id, g.goal_checker_id = 'FollowPath', 'general_goal_checker'
        self.send(self.path_client, g)

    def spin(self, yaw, seconds):
        g = self.Spin.Goal()
        g.target_yaw, g.time_allowance.sec = float(yaw), int(seconds)    # + left; Nav2 checks the costmap
        self.send(self.spin_client, g)

    def send(self, client, g):
        if self.wait_terminal:
            return self._send_wait_terminal(client, g)
        with self._lock:
            self.seq += 1
            seq, self.status, self.handle = self.seq, 'sent' if self.live else 'dry', None
        if not self.live:
            return

        def accepted(fut):
            h = fut.result()
            with self._lock:
                obsolete = seq != self.seq
                if not obsolete:
                    self.handle, self.status = (h, 'active') if h.accepted else (None, 'rejected')
            if obsolete:
                # PAUSE/STOP may have arrived before the action server's acceptance.
                # Cancel only this obsolete handle, never the replacement goal.
                if h.accepted:
                    h.cancel_goal_async()
                return
            if h.accepted:
                h.get_result_async().add_done_callback(done)

        def done(fut):                             # 4 succeeded, 5 canceled, 6 aborted
            with self._lock:
                if seq == self.seq:
                    st = fut.result().status
                    self.status = {4: 'succeeded', 5: 'canceled', 6: 'failed'}.get(st, f'status{st}')
        client.send_goal_async(g).add_done_callback(accepted)

    def driving(self):
        return self.status in ('sent', 'active', 'canceling', 'unknown')

    def cancel(self):
        if self.wait_terminal:
            with self._lock:
                if self.status not in ('sent', 'active', 'canceling', 'unknown'):
                    return
                if self.cancel_requested:
                    return
                self.cancel_requested = True
                handle = self.handle
                self.status = 'canceling'
            if handle is not None:
                try:
                    handle.cancel_goal_async()
                except Exception:
                    with self._lock:
                        self.status = 'unknown'
            return
        with self._lock:
            self.seq += 1
            handle = self.handle if self.status == 'active' else None
            self.handle, self.status = None, 'idle'
        if handle is not None:
            handle.cancel_goal_async()

    def _send_wait_terminal(self, client, goal):
        with self._lock:
            if self.status in ('sent', 'active', 'canceling', 'unknown'):
                return False
            if not self.live:
                self.status = 'dry'
                return True
            self.status, self.handle, self.cancel_requested = 'sent', None, False

        def done(future):
            try:
                status = future.result().status
            except Exception:
                status = None
            with self._lock:
                self.status = {4: 'succeeded', 5: 'canceled', 6: 'failed'}.get(status, 'unknown')
                if self.status != 'unknown':
                    self.handle = None

        def accepted(future):
            try:
                handle = future.result()
                with self._lock:
                    self.handle = handle if handle.accepted else None
                    cancel = self.cancel_requested
                    self.status = ('canceling' if cancel else 'active') if handle.accepted else 'rejected'
                if handle.accepted:
                    handle.get_result_async().add_done_callback(done)
                    if cancel:
                        handle.cancel_goal_async()
            except Exception:
                with self._lock:
                    self.status = 'unknown'

        try:
            client.send_goal_async(goal).add_done_callback(accepted)
        except Exception:
            with self._lock:
                self.status = 'unknown'
            return False
        return True
