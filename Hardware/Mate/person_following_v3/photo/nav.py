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

    def go(self, x, y, yaw):
        g = self.NTP.Goal()
        g.pose.header.frame_id = 'odom'           # stamp 0 = latest transform
        g.pose.pose.position.x, g.pose.pose.position.y = float(x), float(y)
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.send(self.client, g)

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
