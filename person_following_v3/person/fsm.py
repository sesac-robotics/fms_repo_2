"""State machine WAIT -> FOLLOW -> PURSUE -> SEARCH. step(): one camera frame -> (lin, ang, reason, seen).
--fms: no camera; each AI-server sighting (follow_cmd) comes in as one box (vision.box_from), frame None.
Person mode: camera + VFH (vfh.py), no Nav2. Our own safety (guard) on every command.
Rules: SPEC_person.md A. Every log text: SPEC_common.md G (keep it in step with this file)."""
import math

from vfh import VFH
from vision import wrap, clamp, full_view, iou, same_target, command, observe, appearance, appearance_dist


class FSM:
    def __init__(self, a, sensors):
        self.a, self.sensors = a, sensors
        self.state, self.box, self.last_seen_t, self.side, self.phase_t, self.cx_hist = 'WAIT', None, 0., 1., 0., []
        self.last_full = self.last_any = self.ref = self.goal = self.hold = self.srch_yaw = self.tgt = None
        self.pursue_limit = self.prev_h = self.best_d = self.prog_t = self.wall_until = self.srch_turned = 0.
        self.srch_flip = False
        self.vfh = VFH(look=a.vfh_look, radius=a.robot_radius, margin=a.vfh_margin)
        self.search_limit = a.search_timeout or math.radians(a.search_deg) / a.search_ang + 5

    def reset(self, keep_target):
        """Server command (fms_link): stand still in WAIT; keep_target -> relock by the remembered colour."""
        self.state, self.box, self.goal, self.srch_yaw, self.hold = 'WAIT', None, None, None, None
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
        if self.state != 'FOLLOW':
            self.cx_hist.clear()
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
        last = lf if (lf and now - lf['t'] < a.last_full_s) else self.last_any
        if last is None or pose is None:
            self.state, self.box = 'WAIT', None
            return 'lost, no last-seen pose'
        px, py, pyaw = last['pose']
        px, py = px + last['off'] * math.cos(pyaw), py + last['off'] * math.sin(pyaw)   # camera/LiDAR, not the axle
        th, gd = pyaw + last['bearing'], max(0., last['dist'] - a.arrive_dist)
        self.goal, h = (px + gd * math.cos(th), py + gd * math.sin(th)), self.cx_hist
        v = wrap(h[-1][1] - h[0][1]) if len(h) > 1 else 0.     # side: world direction change over 1 s
        self.side = (1. if v > 0 else -1.) if abs(v) > math.radians(2) else \
            (1. if (h[-1][2] if h else last['bearing']) > 0 else -1.)
        lr, mv = 'L' if self.side > 0 else 'R', f'moved {math.degrees(v):+.0f}deg/1s'
        togo = math.hypot(self.goal[0] - pose[0], self.goal[1] - pose[1])
        self.phase_t, self.box = now, None
        if last['dist'] < a.near_lost:        # walked past beside/behind: search from here
            self.state = 'SEARCH'
            return f'lost at {last["dist"]:.2f}m (< {a.near_lost}) -> search here {lr}, {mv}'
        self.state, self.pursue_limit = 'PURSUE', togo / a.max_lin * 2.0 + a.pursue_timeout
        self.prev_h, self.best_d, self.prog_t, self.wall_until = 0., togo, now, 0.
        return (f'lost -> pursue {togo:.2f}m to last-seen point ({last["src"]}, {now - last["t"]:.1f}s old) '
                f'bearing {math.degrees(last["bearing"]):+.0f}deg, {mv}, search {lr}')

    def follow(self, seen, now, pose):
        """FOLLOW: camera command, steered by VFH around obstacles nearer than the target (the target itself ignored)."""
        a = self.a
        lin, ang, reason = command(seen, a)
        b, d = self.tgt
        h, clr = self.vfh.choose([p for p in self.sensors.points() if p[1] < d - 0.1], b, self.prev_h)
        if h is None:
            return 0., ang, reason + ' | no gap'
        self.prev_h, dev = h, wrap(h - b)
        if abs(dev) > math.radians(a.follow_dev):        # the way to the target is blocked: do not drive off
            return 0., ang, reason + ' | blocked toward target'
        if abs(dev) > self.vfh.step:                      # steer around, the target stays in view
            ang, reason = clamp(a.k_ang * h, a.max_ang), reason + f' | avoid {math.degrees(dev):+.0f}deg'
        return max(0., min(lin, 0.5 * (clr - a.stop_dist))), ang, reason

    def pursue(self, now, pose, reason):
        """-> (lin, ang, reason). VFH toward the odom-fixed point (wall-follow when stuck)."""
        a = self.a
        if pose is None:
            return 0., 0., 'no odom'
        dx, dy = self.goal[0] - pose[0], self.goal[1] - pose[1]
        dist, err = math.hypot(dx, dy), wrap(math.atan2(dy, dx) - pose[2])
        if dist < a.goal_tol:
            self.state, self.phase_t = 'SEARCH', now
            return 0., 0., reason or 'at last-seen point -> search'
        if now - self.phase_t > self.pursue_limit:
            self.state, self.box = 'WAIT', None
            return 0., 0., 'pursue timeout'
        if dist < self.best_d - 0.05:
            self.best_d, self.prog_t = dist, now
        elif now - self.prog_t > a.stuck_s:        # no progress
            if dist < 0.8:
                self.state, self.phase_t = 'SEARCH', now
                return 0., 0., f'cannot get closer ({dist:.2f}m from point) -> search'
            self.wall_until, self.prog_t = now + a.stuck_s, now   # VFH: follow the obstacle for a while
        walling = now < self.wall_until
        h, clr = self.vfh.choose(self.sensors.points(), err, self.prev_h, 0.5 if walling else 5.)
        if h is None:
            return 0., self.side * a.max_ang, reason or 'vfh: no gap, turning'
        self.prev_h, ang = h, clamp(1.5 * h, a.max_ang)
        lin = 0. if abs(h) > 0.6 else a.max_lin * (1 - abs(h) / 0.6)
        lin = max(0., min(lin, 0.5 * (clr - a.stop_dist), 0.5 * dist + 0.03))
        return lin, ang, reason or (f'{"wall" if walling else "vfh"} {dist:.2f}m to point, goal '
                                    f'{math.degrees(err):+.0f} -> go {math.degrees(h):+.0f}deg, clear {min(clr, 9):.2f}m')

    def search(self, now, pose, seen, ang, reason):
        """SEARCH: turn toward the side it left, up to search_deg; blocked -> back the other way."""
        if self.state != 'SEARCH':
            self.srch_yaw = None
            return ang, reason
        if pose is None or seen is not None:
            return ang, reason
        a, full = self.a, math.radians(self.a.search_deg)
        if self.srch_yaw is None:
            self.srch_yaw, self.srch_turned, self.srch_flip = pose[2], 0., False
        self.srch_turned += abs(wrap(pose[2] - self.srch_yaw))     # accumulate: can go past 180
        self.srch_yaw, deg = pose[2], math.degrees(self.srch_turned)
        if self.srch_turned > full or now - self.phase_t > self.search_limit:
            self.state, self.box = 'WAIT', None
            return ang, f'search done ({deg:.0f}deg), not found -> wait'
        if self.sensors.turn_blocked(self.side):
            self.side = -self.side                                  # own body check
            if self.srch_flip or self.sensors.turn_blocked(self.side):
                self.state, self.box = 'WAIT', None
                return 0., f'search blocked both ways ({deg:.0f}deg) -> wait'
            self.srch_flip = True
            return self.side * a.search_ang, 'search blocked -> other way'
        lr = 'L' if self.side > 0 else 'R'
        return self.side * a.search_ang, reason or f'search {lr} {deg:.0f}deg'

    def guard(self, lin, ang, reason):
        """Safety on every command: stale sensors -> 0; front obstacle -> no forward (PURSUE with VFH: only a
        very close one); in-place turn that would hit something -> no turn."""
        a, s = self.a, self.sensors
        blk = s.block()
        if self.state == 'PURSUE' and blk and blk.startswith('obstacle'):
            m = s.sector_min(-30, 30)
            blk = None if m > a.hard_stop else f'hard stop {m:.2f}m'
        if blk and (lin or ang):
            lin, ang = (0., ang) if blk.startswith(('obstacle', 'hard stop')) else (0., 0.)
            reason = f'{reason} | {blk}'
        if ang and abs(lin) < 0.01 and s.turn_blocked(ang):
            ang, reason = 0., f'{reason} | turn blocked'
        return lin, ang, reason

    def step(self, frame, dets, now, t0):
        a, pose = self.a, self.sensors.pose
        seen, reason, note = self.find(frame, dets)
        if seen is not None:
            self.seen_at(frame, seen, now, pose)
        elif self.state == 'FOLLOW' and now - self.last_seen_t > a.grace_s:
            reason = self.lost(now, pose)
        reason, lin, ang = reason or note, 0., 0.
        if now - t0 > a.frame_timeout:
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
