"""State machine WAIT -> FOLLOW -> PURSUE -> SEARCH. step(): one camera frame -> (lin, ang, reason, seen).
--fms: no camera; each AI-server sighting (follow_cmd) comes in as one box (vision.box_from), frame None.
Photo mode: every move goes through Nav2 (FOLLOW goal toward the card, PURSUE goal, SEARCH spin);
only the close-range turn toward the card is our own command. Our own safety (guard) on every command.
Rules: SPEC_photo.md A. Every log text: SPEC_common.md G (keep it in step with this file)."""
import math
import time

from vision import wrap, clamp, full_view, iou, same_target, command, observe, appearance, appearance_dist


class FSM:
    def __init__(self, a, sensors, nav):
        self.a, self.sensors, self.nav, self.nav_cmd = a, sensors, nav, [0., 0., 0.]   # nav_cmd: t, lin, ang
        self.state, self.box, self.last_seen_t, self.side, self.phase_t, self.cx_hist = 'WAIT', None, 0., 1., 0., []
        self.side_known = True                 # 12-17: False = the card did not move before it was lost (side unknown)
        self.last_full = self.last_any = self.ref = self.goal = self.hold = self.srch_yaw = self.tgt = None
        self.pursue_limit = self.prev_h = self.best_d = self.prog_t = self.wall_until = self.srch_turned = 0.
        self.srch_flip, self.goal_t, self.sent = False, 0., (0., 0.)          # sent: last FOLLOW Nav2 goal
        self.pursue_speed = a.pursue_max_lin or a.max_lin
        self.pursue_fault = None          # local stop, consumed by FmsLink on the control thread
        self.d_stop = a.person_height * a.fy / (a.stop_height * 480)       # follow distance (photo 0.25 m)
        self.search_limit = a.search_timeout or math.radians(a.search_deg) / a.search_ang + 5
        self.hybrid_search_world = self.hybrid_search_sweep = None

    def reset(self, keep_target):
        """Server command (fms_link): stand still in WAIT; keep_target -> relock by the remembered colour."""
        if self.nav:
            self.nav.cancel()
        self.state, self.box, self.goal, self.srch_yaw, self.hold = 'WAIT', None, None, None, None
        self.hybrid_search_world = self.hybrid_search_sweep = None
        if not keep_target:
            self.ref = None

    def find(self, frame, dets):
        """-> (target box or None, reason, note). FOLLOW: by overlap. First lock: the only full-view person.
        Otherwise: full view, big enough, closest clothing colour within reid_thresh."""
        a, st, boxes = self.a, self.state, [d['bbox_xyxy'] for d in dets]
        if a.fms:          # the AI server already picked the target: its sighting is the only box
            return (boxes[0] if boxes else None), ('' if not boxes or st == 'FOLLOW' else f'server found it ({st})'), ''
        if st == 'FOLLOW' and self.box is not None:
            return max((b for b in boxes if same_target(self.box, b)), key=lambda b: iou(b, self.box),
                       default=None), '', ''
        if st == 'WAIT' and self.ref is None:
            if len(boxes) == 1 and full_view(boxes[0]):
                self.ref = appearance(frame, boxes[0])
                return boxes[0], 'locked (colour remembered)', ''
            return None, '', ''
        scored = [(appearance_dist(self.ref, appearance(frame, b)), b) for b in boxes
                  if b[3] - b[1] > a.relock_min_h and full_view(b)]
        if not scored:
            return None, '', ''
        diff, b = min(scored)
        if diff < a.reid_thresh:
            return b, f'relock from {st} (colour diff {diff:.0f})', ''
        return None, '', f'other person ignored (colour diff {diff:.0f})'

    def seen_at(self, frame, seen, now, pose):
        """Target seen: FOLLOW. Keep where it is (odom), its world direction over 1 s, slowly its colour."""
        a = self.a
        if getattr(a, 'hybrid_follow', 0):
            self.hybrid_search_world = self.hybrid_search_sweep = None
        if self.state != 'FOLLOW':
            self.cx_hist.clear()
            if self.nav and self.state in ('PURSUE', 'SEARCH'):
                self.nav.cancel()
        self.state, self.box, self.last_seen_t = 'FOLLOW', seen, now
        b, d, src, cut = observe(seen, a, self.sensors)
        self.tgt = (b, d)
        if pose is None:
            return
        self.cx_hist[:] = [c for c in self.cx_hist + [(now, pose[2] + b, b)] if now - c[0] < 1.0]
        off = a.lidar_x if src.startswith('lidar') else a.camera_x          # where the distance was measured from
        self.last_any = obs = dict(pose=pose, bearing=b, dist=min(d, a.max_goal), src=src, t=now, off=off)
        if not cut:
            self.last_full, sig = obs, (appearance(frame, seen) if frame is not None else None)   # --fms: no frame
            if sig is not None and appearance_dist(self.ref, sig) < a.reid_thresh:
                self.ref = [0.9 * r + 0.1 * g for r, g in zip(self.ref, sig)]   # slow light changes

    def lost(self, now, pose):
        """Unseen > grace_s: last-seen point (odom) + the side it left -> PURSUE, or SEARCH if it was close."""
        a, lf = self.a, self.last_full
        if self.nav:
            self.nav.cancel()                  # stop the FOLLOW goal
        last = lf if (lf and now - lf['t'] < a.last_full_s) else self.last_any
        if getattr(a, 'hybrid_follow', 0):
            self.hybrid_search_world = wrap(last['pose'][2] + last['bearing']) if last else None
            self.hybrid_search_sweep = None
        if last is None or pose is None:
            self.state, self.box = 'WAIT', None
            return 'lost, no last-seen pose'
        px, py, pyaw = last['pose']
        px, py = px + last['off'] * math.cos(pyaw), py + last['off'] * math.sin(pyaw)   # camera/LiDAR, not the axle
        th, gd = pyaw + last['bearing'], max(0., last['dist'] - a.arrive_dist)
        self.goal, h = (px + gd * math.cos(th), py + gd * math.sin(th)), self.cx_hist
        v = wrap(h[-1][1] - h[0][1]) if len(h) > 1 else 0.     # side: world direction change over 1 s
        # self.side = (1. if v > 0 else -1.) if abs(v) > math.radians(2) else \
        #     (1. if (h[-1][2] if h else last['bearing']) > 0 else -1.)   # before 12-17: else the last-seen bearing
        # 12-17 user: the side is where the card was moving before it was lost, never the last-seen bearing
        # (after PURSUE the robot faces that point, so the bearing says nothing about where the person went).
        # Not moving (<= 2 deg/1s) -> unknown: SEARCH looks right first, then left.
        self.side_known = abs(v) > math.radians(2)
        self.side = (1. if v > 0 else -1.) if self.side_known else -1.
        lr = ('L' if self.side > 0 else 'R') if self.side_known else 'R then L (did not move)'
        mv = f'moved {math.degrees(v):+.0f}deg/1s'
        togo = math.hypot(self.goal[0] - pose[0], self.goal[1] - pose[1])
        self.phase_t, self.box = now, None
        if last['dist'] < a.near_lost:        # walked past beside/behind: search from here
            self.state = 'SEARCH'
            return f'lost at {last["dist"]:.2f}m (< {a.near_lost}) -> search here {lr}, {mv}'
        self.state, self.pursue_limit = 'PURSUE', togo / self.pursue_speed * 2.0 + a.pursue_timeout
        self.prev_h, self.best_d, self.prog_t, self.wall_until = 0., togo, now, 0.
        # if self.nav:
        #     self.nav.go(*self.goal, math.atan2(self.goal[1] - pose[1], self.goal[0] - pose[0]))   # before 12-17
        # 12-17 user: team Nav2 -> straight line, controller only (no planner: it stalled next to walls)
        if self.nav and a.team_nav2 and getattr(self.nav, 'path_client', None):
            self.nav.line(pose[0], pose[1], *self.goal)
        elif self.nav:
            self.nav.go(*self.goal, math.atan2(self.goal[1] - pose[1], self.goal[0] - pose[0]))
        return (f'lost -> pursue {togo:.2f}m to last-seen point ({last["src"]}, {now - last["t"]:.1f}s old) '
                f'bearing {math.degrees(last["bearing"]):+.0f}deg, {mv}, search {lr}')

    def follow(self, seen, now, pose):
        """FOLLOW: Nav2 drives to d_stop short of the card (goal resent while the card moves; Nav2 also turns
        toward it); arrived -> no goal, the camera turns in place."""
        a = self.a
        lin, ang, reason = command(seen, a)
        # Experimental direct steering: exercise the hybrid FOLLOW state without
        # sending a new Nav2 goal on each observation. Live output is disabled by
        # config until arbitration and the collision monitor are integrated.
        if getattr(a, 'hybrid_follow', 0):
            return lin, ang, reason
        b, d = self.tgt
        if self.nav:
            if pose is None or (not lin and not reason.startswith('turn_first')):   # arrived/close: camera turns
                self.nav.cancel()
                if a.no_turn and ang:
                    return 0., 0., f'{reason} | no turn (--no-turn)'
                return 0., ang, reason
            cx, yaw = a.camera_x, pose[2]                   # card seen from the camera, cx ahead of the axle
            card = (pose[0] + cx * math.cos(yaw) + d * math.cos(yaw + b), pose[1] + cx * math.sin(yaw) + d * math.sin(yaw + b))
            th = math.atan2(card[1] - pose[1], card[0] - pose[0])
            gd = max(0., math.dist(card, pose[:2]) - self.d_stop - cx)   # axle stop so the camera is d_stop away
            goal = (pose[0] + gd * math.cos(th), pose[1] + gd * math.sin(th))
            if now - self.goal_t > a.nav_period and (not self.nav.driving() or math.dist(goal, self.sent) > a.nav_move):
                self.nav.go(*goal, th)
                self.goal_t, self.sent = now, goal
            return 0., 0., f'{reason} | nav2 {self.nav.status} {gd:.2f}m'

    def check_pursue(self, now):
        """Catch a failed pursuit before a queued START, sighting or Spin can mask it.
        Only enabled with photo + FM. The operator, not a detection, releases this stop.
        The distance timer starts on entry; the progress timer restarts on a >5 cm gain.
        """
        if not self.a.pursue_hold or self.state != 'PURSUE':
            return self.pursue_fault
        status, pose = self.nav.status, self.sensors.pose
        dist = math.dist(self.goal, pose[:2]) if pose is not None else None
        if status in ('failed', 'rejected', 'canceled'):
            fault = 'nav_' + status
        elif status == 'succeeded' or (dist is not None and dist < self.a.goal_tol):
            return None
        elif now - self.phase_t > self.pursue_limit:
            fault = 'pursue_timeout'
        elif (dist is not None and dist < 0.8 and dist >= self.best_d - 0.05
              and now - self.prog_t > self.a.stuck_s):
            fault = 'pursue_stuck'
        else:
            return None
        self.reset(keep_target=True)
        self.nav_cmd[:] = [0., 0., 0.]
        self.pursue_fault = fault
        return fault

    def pursue(self, now, pose, reason):
        """-> (lin, ang, reason). Watch the Nav2 goal to the odom-fixed last-seen point."""
        a = self.a
        if self.check_pursue(now):
            return 0., 0., self.pursue_fault
        if pose is None:
            return 0., 0., 'no odom'
        dx, dy = self.goal[0] - pose[0], self.goal[1] - pose[1]
        dist = math.hypot(dx, dy)
        if dist < a.goal_tol or (a.pursue_hold and self.nav.status == 'succeeded'):
            self.state, self.phase_t = 'SEARCH', now
            return 0., 0., reason or 'at last-seen point -> search'
        if now - self.phase_t > self.pursue_limit:
            if self.nav:
                self.nav.cancel()
            self.state, self.box = 'WAIT', None
            return 0., 0., 'pursue timeout'
        if dist < self.best_d - 0.05:
            self.best_d, self.prog_t = dist, now
        elif now - self.prog_t > a.stuck_s:        # no progress (Nav2 too)
            if dist < 0.8:
                self.state, self.phase_t = 'SEARCH', now
                return 0., 0., f'cannot get closer ({dist:.2f}m from point) -> search'
            self.prog_t = now                                     # restart the no-progress timer
        if self.nav:
            st = self.nav.status
            if st in ('succeeded', 'failed', 'rejected', 'canceled'):
                if a.pursue_hold and st != 'succeeded':
                    self.check_pursue(now)
                    return 0., 0., self.pursue_fault or 'nav2 result changed'
                self.state, self.phase_t, self.nav.status = 'SEARCH', now, 'idle'
                return 0., 0., f'nav2 {st} ({dist:.2f}m from point) -> search'
            fresh = time.monotonic() - self.nav_cmd[0] < 0.3
            note = '' if a.team_nav2 or fresh else ' (no nav2 cmd)'
            return 0., 0., reason or f'nav2 {st} -> point {dist:.2f}m' + note

    def search(self, now, pose, seen, ang, reason):
        """SEARCH: turn toward the side it left, up to search_deg (photo: Nav2 spin); blocked -> back the other way."""
        if getattr(self.a, 'hybrid_follow', 0) and self.state == 'SEARCH':
            # Live with --fms + --team-nav2 + --ns (hybrid_follow auto). 12-17 user: up to 90 deg, 10 s limit
            # (was 25 deg / 3 s: the collision monitor held the turn and 3 s ran out before it moved).
            if self.nav and self.nav.driving():
                self.nav.cancel()
                return 0., 'search waiting for Nav2'
            if pose is None or self.hybrid_search_world is None:
                self.state = 'WAIT'
                return 0., 'search done (no last heading)'
            yaw = pose[2]
            if self.hybrid_search_sweep is None:
                delta = wrap(self.hybrid_search_world - yaw)
                tol = math.radians(2.)
                # direction = self.side if min(abs(delta), math.pi - abs(delta)) <= tol else math.copysign(1., delta)   # before 12-17
                # amount = min(math.radians(25.), abs(delta) + math.radians(8.))   # before 12-17
                # amount = min(math.radians(90.), abs(delta) + math.radians(8.))   # 12-17 first try: PURSUE already faces the point, so only ~8 deg
                # 12-17 user: always 90 deg toward the side the card left (L/R).
                # direction, amount = self.side, math.radians(90.)   # 12-17 first: one side only
                # 12-17 user: side known -> 90 deg that way; unknown (card did not move) -> right 90, then left 90
                # (back past the start), targets relative to the start heading.
                # targets = [self.side * math.radians(90.)] if self.side_known else \
                #     [-math.radians(90.), math.radians(90.)]   # 12-17 before: side known -> that side only
                # 12-17 user (side is often wrong): side known -> 90 deg that way, then 180 back to 90 the other way;
                # unknown -> right 90, then left 90. Both end up looking 90 deg to each side of the start heading.
                targets = [self.side * math.radians(90.), -self.side * math.radians(90.)] if self.side_known else \
                    [-math.radians(90.), math.radians(90.)]
                self.hybrid_search_sweep = [yaw, targets, 0, now]
                return 0., 'search zero before yaw'
            start, targets, i, since = self.hybrid_search_sweep
            err = targets[i] - wrap(yaw - start)
            # if remain <= math.radians(2.) or now - since >= 10. or progress < -math.radians(2.):   # before 12-17 (user): one sweep, 10 s
            if abs(err) <= math.radians(2.):
                i = self.hybrid_search_sweep[2] = i + 1
                if i < len(targets):
                    err = targets[i] - wrap(yaw - start)
            # if i >= len(targets) or now - since >= 20.:     # 12-17 user: 20 s (was 10 s)
            if i >= len(targets) or now - since >= 25.:     # 12-17 user: 25 s (both sides = 270 deg, ~17 s at 0.3 rad/s)
                self.state = 'WAIT'
                return 0., 'search done (limit or timeout)'
            # return direction * min(.24, 2. * remain), 'search yaw only'   # before 12-17: 0.24 rad/s
            lr = 'L' if targets[i] > 0 else 'R'
            return math.copysign(min(.3, 2. * abs(err)), err), f'search yaw only {lr} {i + 1}/{len(targets)}'   # 12-17 user: 0.3 rad/s = FOLLOW max_ang
        if self.state != 'SEARCH':
            self.srch_yaw = None
            return ang, reason
        if pose is None or seen is not None:
            return ang, reason
        nav, full = self.nav, math.radians(self.a.search_deg)
        if self.a.no_turn:                     # no turning at all: give up here, FM shows lost (fms_link GAVE_UP)
            if nav:
                nav.cancel()
            self.state, self.box = 'WAIT', None
            return 0., 'search done (0deg, --no-turn: no search turn) -> wait'
        if self.srch_yaw is None:
            self.srch_yaw, self.srch_turned, self.srch_flip = pose[2], 0., False
            if nav:
                nav.cancel()                   # PURSUE goal off, then spin
                nav.spin(self.side * full, self.search_limit)
        self.srch_turned += abs(wrap(pose[2] - self.srch_yaw))     # accumulate: can go past 180
        self.srch_yaw, deg = pose[2], math.degrees(self.srch_turned)
        if self.srch_turned > full or now - self.phase_t > self.search_limit or (nav and nav.status == 'succeeded'):
            if nav:
                nav.cancel()
            self.state, self.box = 'WAIT', None
            return ang, f'search done ({deg:.0f}deg), not found -> wait'
        if self.sensors.turn_blocked(self.side) or (nav and nav.status in ('failed', 'rejected', 'canceled')):
            self.side = -self.side                                  # own body check, or Nav2 spin refused
            if self.srch_flip or self.sensors.turn_blocked(self.side):
                if nav:
                    nav.cancel()
                self.state, self.box = 'WAIT', None
                return 0., f'search blocked both ways ({deg:.0f}deg) -> wait'
            self.srch_flip = True
            if nav:
                nav.spin(self.side * full, self.search_limit)
            return 0., 'search blocked -> other way'
        lr = 'L' if self.side > 0 else 'R'
        return 0., reason or f'search {lr} {deg:.0f}deg (nav2 {nav.status})'

    def guard(self, lin, ang, reason):
        """Safety on every command: stale sensors -> 0; front obstacle -> no forward; in-place turn that would hit
        something -> no turn; while Nav2 drives, pass its command (own Nav2 only; --team-nav2: see main.TeamGate)."""
        a, s = self.a, self.sensors
        blk, nav_driving = s.block(), bool(self.nav) and self.nav.driving()
        if getattr(a, 'hybrid_follow', 0) and nav_driving and self.state != 'PURSUE':
            return 0., 0., 'waiting for Nav2 terminal result'
        if blk and (lin or ang or nav_driving):        # reason shown even when Nav2 is the one driving
            lin, ang = (0., ang) if blk.startswith(('obstacle', 'hard stop')) else (0., 0.)
            reason = f'{reason} | {blk}'
        if nav_driving and time.monotonic() - self.nav_cmd[0] < 0.3 and not (blk and not blk.startswith('obstacle')):
            cap = self.pursue_speed if self.state == 'PURSUE' else a.max_lin
            lin, ang = max(0., min(cap, self.nav_cmd[1])), clamp(self.nav_cmd[2], a.max_ang)
            if blk:     # own front stop stays on while Nav2 drives
                lin, reason = 0., reason + ' (nav2 forward blocked)'      # blk is already in reason
        elif nav_driving:
            lin = ang = 0.
        if ang and abs(lin) < 0.01 and s.turn_blocked(ang):
            ang, reason = 0., f'{reason} | turn blocked'
        return lin, ang, reason

    def step(self, frame, dets, now, t0):
        a, pose = self.a, self.sensors.pose
        if self.check_pursue(now):
            return 0., 0., self.pursue_fault, None
        seen, reason, note = self.find(frame, dets)
        if seen is not None:
            self.seen_at(frame, seen, now, pose)
        elif self.state == 'FOLLOW' and now - self.last_seen_t > a.grace_s:
            reason = self.lost(now, pose)
        reason, lin, ang = reason or note, 0., 0.
        if now - t0 > a.frame_timeout and not (self.nav and self.nav.driving()):
            reason = f'frame_late {1000 * (now - t0):.0f}ms'     # late frame: own steering unsafe
        elif self.state == 'FOLLOW' and seen is not None:
            lin, ang, r = self.follow(seen, now, pose)
            reason = reason or r
        elif self.state == 'FOLLOW':
            if self.hold and now - self.last_seen_t < 0.3:
                lin, ang = self.hold        # 1-2 frames missed: keep the last command briefly
            reason = 'grace (unseen)'
        elif self.state == 'PURSUE':
            lin, ang, reason = self.pursue(now, pose, reason)
        ang, reason = self.search(now, pose, seen, ang, reason)
        lin, ang, reason = self.guard(lin, ang, reason)
        if self.state != 'FOLLOW' or seen is not None:
            self.hold = (lin, ang) if self.state == 'FOLLOW' else None
        return lin, ang, reason, seen
