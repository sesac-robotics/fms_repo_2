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
  Optional photo interlocks: blocked / depth require the operator, yield requires the FM.
  Release is two-stage: a matching START, then a newer same-card UPDATE (not re-registration)."""
import json
import math
import time

UPDATE_TIMEOUT = 0.6     # spec: "0.6초 넘게 안 오면 선다"
GAVE_UP = ('search done', 'lost, no last-seen')      # fsm reasons when our own search ends without the target
OPERATOR = ('paused', 'blocked', 'depth')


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
        self.lost = False
        a = getattr(fsm, 'a', None)
        self.depth_reason = getattr(a, 'depth_reason', 0)
        self.yield_wait = getattr(a, 'yield_wait', 0)
        self.guarded = self.yield_wait or self.depth_reason or getattr(a, 'pursue_hold', 0)
        if self.guarded:
            self.clock = node.get_clock()
            self.yield_reason = getattr(FollowCommand, 'REASON_YIELD', 5)
            if self.yield_reason != 5 or (self.depth_reason and any(
                    name.startswith('REASON_') and getattr(FollowCommand, name, None) == self.depth_reason
                    for name in set(dir(FollowCommand)) | set(dir(type(FollowCommand))))):
                raise SystemExit('Unexpected YIELD or reserved --depth-reason: check FollowCommand.msg')
            self.card, self.last_stamp, self.armed, self.detail = '', 0, False, ''
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        started = getattr(a, 'fms_start', '')
        if started:
            # 12-17: the orchestrator launches this program after FM START, so that START is gone.
            # Start as 'stale' (= started, waiting for the next UPDATE): the next UPDATE of this card resumes following.
            self.mode, self.update_t = 'stale', time.monotonic()
            if self.guarded:
                self.card = '' if started == '-' else started
        node.create_subscription(FollowCommand, f'/mate{rid}/follow_cmd', self.on_cmd, qos)
        self.pub = node.create_publisher(String, f'/mate{rid}/follow_status', qos)

    def on_cmd(self, m):        # ROS thread: only note it, the main loop applies it (no race with fsm.step)
        if m.robot_id == self.rid:
            cmd = (m.action, m.reason, math.radians(m.theta_deg), m.distance_m, time.monotonic())
            if self.guarded:
                stamp = getattr(m, 'stamp', None)
                ns = stamp.sec * 1_000_000_000 + stamp.nanosec if stamp is not None else 0
                cmd += (getattr(m, 'person_id', ''), ns)
            self.pending.append(cmd)

    def _stop(self, mode, detail=''):
        """Flush the goal, commands and any pre-pause observation. STOP ends this session."""
        f = self.fsm
        f.reset(keep_target=mode != 'stopped')
        f.nav_cmd[:] = [0., 0., 0.]
        f.last_full = f.last_any = f.tgt = None
        f.goal_t = 0.
        self.mode, self.detail, self.armed, self.obs, self.lost = mode, detail, False, None, False
        if mode == 'stopped':
            self.card = ''

    def _collect_fault(self):
        if self.fsm.pursue_fault:
            self._stop('blocked', self.fsm.pursue_fault)
            self.fsm.pursue_fault = None
            # A RESUMED queued before local failure cannot authorize movement.
            self.last_stamp = max(self.last_stamp, self.clock.now().nanoseconds)

    def _guarded_cmd(self, now, act, why, th, d, received, card, stamp):
        """Strict mode uses the existing FM send timestamp, NOT camera capture time.
        STOP/PAUSE are fail-safe even without valid identity or a fresh stamp.
        """
        C = self.C
        ros_now = self.clock.now().nanoseconds
        if act in (C.STOP, C.PAUSE):
            self.last_stamp = max(self.last_stamp, stamp if 0 < stamp <= ros_now else ros_now)
            if act == C.STOP:
                self._stop('stopped')
            elif not self.card:
                return
            elif why == self.depth_reason and self.depth_reason:
                self._stop('depth')
            elif self.mode in ('blocked', 'depth'):
                self.armed = False
            elif why == C.REASON_PAUSED:
                self._stop('paused')
            elif self.mode in ('paused', 'yield'):
                self.armed = False
            elif why == self.yield_reason and self.yield_wait:
                self._stop('yield')
            else:
                self._stop('lost_fm' if why == C.REASON_LOST else 'paused')
            return

        if (act not in (C.START, C.UPDATE) or not card.strip() or stamp <= self.last_stamp
                or not 0 <= ros_now - stamp <= UPDATE_TIMEOUT * 1_000_000_000
                or now - received > UPDATE_TIMEOUT):
            return
        self.last_stamp = stamp
        valid = math.isfinite(th) and math.isfinite(d) and d > 0
        if self.mode in OPERATOR or self.mode == 'yield':
            # Each release is scoped to exactly one wait reason, never just any START.
            if card != self.card:
                return
            if act == C.START:
                expected = self.yield_reason if self.mode == 'yield' else C.REASON_RESUMED
                if why == expected:
                    self.armed = True
                return
            if not (self.armed and why == C.REASON_NONE and valid and now - received <= self.fsm.a.frame_timeout):
                return
            # The smoother can still have published a previous goal's command while stationary.
            self.fsm.nav_cmd[:] = [0., 0., 0.]
            self.armed, self.detail, self.mode = False, '', 'follow'
        elif act == C.START:
            if why == C.REASON_NONE and self.mode in ('idle', 'stopped'):
                self.card = card
            elif not (why == C.REASON_FOUND and card == self.card and self.mode in ('lost_fm', 'follow', 'stale')):
                return
            self.fsm.reset(keep_target=why == C.REASON_FOUND)
            self.fsm.nav_cmd[:] = [0., 0., 0.]
            self.mode, self.gave_up, self.obs = 'follow', False, None
        elif (card != self.card or self.mode not in ('follow', 'stale')
              or why not in (C.REASON_NONE, C.REASON_LOST)):
            return

        if why == C.REASON_LOST:
            self.obs = None
            self.lost = True
        elif valid:
            self.obs = (th, d, received)
            self.lost = False
        elif act == C.UPDATE:
            return
        self.mode, self.update_t = 'follow', received

    def _guarded_hold(self, now):
        self.fsm.check_pursue(now)
        self._collect_fault()
        while self.pending:
            self._guarded_cmd(now, *self.pending.pop(0))
        if self.mode == 'follow' and now - self.update_t > UPDATE_TIMEOUT:
            self._stop('stale')
        if self.mode == 'follow':
            return None
        if self.mode == 'stale':
            return f'fms: no UPDATE for {now - self.update_t:.1f}s'
        stage = 'waiting for same-card UPDATE' if self.armed else 'waiting for START'
        detail = f' {self.detail}' if self.detail else ''
        return f'fms: {self.mode}{detail} ({stage})'

    def hold(self, now):
        """Apply received commands; -> reason to stand still instead of running the state machine, or None."""
        if self.guarded:
            return self._guarded_hold(now)
        C, f = self.C, self.fsm
        while self.pending:
            act, why, th, d, t = self.pending.pop(0)
            if act == C.START:
                f.reset(keep_target=why in (C.REASON_FOUND, C.REASON_RESUMED))
                self.mode, self.update_t, self.gave_up, self.obs = 'follow', now, False, None
                self.lost = False
            elif act == C.UPDATE:
                self.update_t = now
                self.lost = why == C.REASON_LOST
                if self.mode == 'stale':
                    self.mode = 'follow'
            elif act in (C.PAUSE, C.STOP):
                f.reset(keep_target=act == C.PAUSE)
                self.mode = 'stopped' if act == C.STOP else 'lost_fm' if why == C.REASON_LOST else 'paused'
                self.obs = None
                self.lost = False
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
        if self.guarded:
            self._collect_fault()      # failure first seen inside fsm.step: publish on this frame
        if f.state != 'WAIT':
            self.gave_up = False
        elif reason.startswith(GAVE_UP):
            self.gave_up = True
        wait = None if f.state != 'WAIT' else (self.mode if self.mode != 'follow' else 'lost' if self.gave_up else 'no_target')
        key = (f.state, wait, reason.split(' ')[0], self.armed if self.guarded else False)
        if key == self.last_key:
            return
        self.last_key, p, tgt = key, f.sensors.pose, f.tgt if f.state == 'FOLLOW' else None
        d = dict(robot_id=self.rid, state=f.state, wait=wait, reason=reason,
                 bearing_deg=round(57.2958 * tgt[0], 1) if tgt else None, distance_m=round(tgt[1], 2) if tgt else None,
                 x=p and round(p[0], 3), y=p and round(p[1], 3), yaw=p and round(p[2], 3), t=round(time.time(), 2))
        self.pub.publish(self.String(data=json.dumps(d)))
