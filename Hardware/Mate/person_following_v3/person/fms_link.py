"""FMS server link (--fms N, off by default). Interface: fms_repo_2 Shared/API/ros_interface.md + Docs/FMS_follow_proposal.md.
With --fms the robot does not look for the target itself: the FM AI server does, and its sighting
(theta_deg, distance_m) comes in follow_cmd. The robot decides how to move (FOLLOW / PURSUE / SEARCH) and reports.

Receive [MF] /mate{N}/follow_cmd  farmmate_msgs/FollowCommand  (FM -> robot, Reliable)
  START  (NONE = new target, FOUND/RESUMED = same target) + sighting -> follow
  UPDATE NONE  sighting (every 0.2 s)          UPDATE LOST  not found (proposal): keep PURSUE/SEARCH, alive
  PAUSE  PAUSED = operator, LOST = FM gave up (spec) -> stand still, keep the target
  STOP   stand still, forget the target
  none for UPDATE_TIMEOUT (0.6 s, spec) -> stand still (stale) until the next one
Send (proposal, to agree with the FMS owner): /mate{N}/follow_status  std_msgs/String JSON, on change:
  {"robot_id", "state", "wait", "reason", "bearing_deg", "distance_m", "x", "y", "yaw", "t"}   (odom pose, not map)
  wait (state WAIT only): idle / paused / lost_fm / stopped / stale / no_target / lost (= our SEARCH failed)
  (Photo-mode interlocks blocked / depth / yield are in the photo folder only.)"""
import json
import math
import time

UPDATE_TIMEOUT = 0.6     # spec: "0.6초 넘게 안 오면 선다"
GAVE_UP = ('search done', 'lost, no last-seen')      # fsm reasons when our own search ends without the target


class FmsLink:
    def __init__(self, node, rid, fsm):
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String
        try:
            from farmmate_msgs.msg import FollowCommand
        except ImportError:
            raise SystemExit('--fms needs farmmate_msgs (build fms_repo_2 Hardware/Mate/farmmate and source it)')
        self.C, self.String, self.rid, self.fsm = FollowCommand, String, rid, fsm
        self.mode, self.update_t, self.last_key, self.pending = 'idle', 0., None, []   # idle/follow/paused/lost_fm/stopped/stale
        self.obs, self.gave_up = None, False        # obs: newest sighting (bearing rad, distance m, time) not yet used
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(FollowCommand, f'/mate{rid}/follow_cmd', self.on_cmd, qos)
        self.pub = node.create_publisher(String, f'/mate{rid}/follow_status', qos)

    def on_cmd(self, m):        # ROS thread: only note it, the main loop applies it (no race with fsm.step)
        if m.robot_id == self.rid:
            self.pending.append((m.action, m.reason, math.radians(m.theta_deg), m.distance_m, time.monotonic()))

    def hold(self, now):
        """Apply received commands; -> reason to stand still instead of running the state machine, or None."""
        C, f = self.C, self.fsm
        while self.pending:
            act, why, th, d, t = self.pending.pop(0)
            if act == C.START:
                f.reset(keep_target=why in (C.REASON_FOUND, C.REASON_RESUMED))
                self.mode, self.update_t, self.gave_up, self.obs = 'follow', now, False, None
            elif act == C.UPDATE:
                self.update_t = now
                if self.mode == 'stale':
                    self.mode = 'follow'
            elif act in (C.PAUSE, C.STOP):
                f.reset(keep_target=act == C.PAUSE)
                self.mode = 'stopped' if act == C.STOP else 'lost_fm' if why == C.REASON_LOST else 'paused'
                self.obs = None
            if act in (C.START, C.UPDATE) and why != C.REASON_LOST and d > 0:
                self.obs = (th, d, t)
        if self.mode == 'follow' and now - self.update_t > UPDATE_TIMEOUT:
            f.reset(keep_target=True)                  # resumes with the next UPDATE
            self.mode, self.obs = 'stale', None
        if self.mode == 'stale':
            return f'fms: no UPDATE for {now - self.update_t:.1f}s'
        return None if self.mode == 'follow' else f'fms: {self.mode} (waiting for START)'

    def take(self):
        """The newest server sighting, once: (bearing rad, distance m, receive time) or None."""
        o, self.obs = self.obs, None
        return o

    def send(self, reason):
        f = self.fsm
        if f.state != 'WAIT':
            self.gave_up = False
        elif reason.startswith(GAVE_UP):
            self.gave_up = True
        wait = None if f.state != 'WAIT' else (self.mode if self.mode != 'follow' else 'lost' if self.gave_up else 'no_target')
        key = (f.state, wait, reason.split(' ')[0])
        if key == self.last_key:
            return
        self.last_key, p, tgt = key, f.sensors.pose, f.tgt if f.state == 'FOLLOW' else None
        d = dict(robot_id=self.rid, state=f.state, wait=wait, reason=reason,
                 bearing_deg=round(57.2958 * tgt[0], 1) if tgt else None, distance_m=round(tgt[1], 2) if tgt else None,
                 x=p and round(p[0], 3), y=p and round(p[1], 3), yaw=p and round(p[2], 3), t=round(time.time(), 2))
        self.pub.publish(self.String(data=json.dumps(d)))
