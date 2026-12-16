"""Person mode only (no Nav2): every person-mode move decision outside the shared state machine.
fsm.py calls these where photo mode would use Nav2; photo mode never imports VFH.
  VFH            LiDAR obstacle avoidance, VFH+ from one scan (SPEC_person.md E): 5 deg sectors, each point within
                 `look` blocks +-asin(R/r); pick the free sector with the lowest 5*|goal-c| + 2*|c| + 2*|prev-c|
                 (w_goal lower while wall-following)
  follow_steer   FOLLOW: camera command steered around obstacles nearer than the target
  pursue_steer   PURSUE: drive toward the odom-fixed last-seen point (wall-follow when stuck)
  search_turn    SEARCH: in-place turn speed (photo: Nav2 spin)
  guard_pursue   guard: while PURSUE steers with VFH, only a very close front obstacle stops forward
"""
import math
from vision import wrap, clamp


class VFH:
    def __init__(self, look, radius, margin, sector_deg=5.):
        self.n = int(round(360 / sector_deg))
        self.step, self.look, self.R = 2 * math.pi / self.n, look, radius + margin

    def choose(self, points, goal, prev=0., w_goal=5.):
        """-> (heading rad, free distance m along it), or (None, 0.) if every sector is blocked."""
        blk = [False] * self.n
        for th, r in points:
            if 0. < r <= self.look:
                half = math.asin(min(1., self.R / r))        # body width seen from this distance
                for k in range(int(math.floor((th - half + math.pi) / self.step)),
                               int(math.floor((th + half + math.pi) / self.step)) + 1):
                    blk[k % self.n] = True
        best, best_cost = None, float('inf')
        for k in range(self.n):
            c = -math.pi + (k + 0.5) * self.step
            cost = w_goal * abs(wrap(goal - c)) + 2. * abs(c) + 2. * abs(wrap(prev - c))
            if not blk[k] and cost < best_cost:
                best, best_cost = c, cost
        if best is None:
            return None, 0.
        free = float('inf')                                   # corridor of half width R along the heading
        for th, r in points:
            d = wrap(th - best)
            if abs(d) < math.pi / 2 and r * math.sin(abs(d)) < self.R:
                free = min(free, r * math.cos(d))
        return best, free


def make_vfh(a):
    return VFH(look=a.vfh_look, radius=a.robot_radius, margin=a.vfh_margin)


def follow_steer(f, lin, ang, reason, b, d):
    """FOLLOW (person): VFH around obstacles nearer than the target (the target itself ignored). -> (lin, ang, reason)"""
    a = f.a
    h, clr = f.vfh.choose([p for p in f.sensors.points() if p[1] < d - 0.1], b, f.prev_h)
    if h is None:
        return 0., ang, reason + ' | no gap'
    f.prev_h, dev = h, wrap(h - b)
    if abs(dev) > math.radians(a.follow_dev):        # the way to the target is blocked: do not drive off
        return 0., ang, reason + ' | blocked toward target'
    if abs(dev) > f.vfh.step:                         # steer around, the target stays in view
        ang, reason = clamp(a.k_ang * h, a.max_ang), reason + f' | avoid {math.degrees(dev):+.0f}deg'
    return max(0., min(lin, 0.5 * (clr - a.stop_dist))), ang, reason


def pursue_steer(f, now, err, dist, reason):
    """PURSUE (person): VFH toward the last-seen point; wall-follow while f.wall_until. -> (lin, ang, reason)"""
    a = f.a
    walling = now < f.wall_until
    h, clr = f.vfh.choose(f.sensors.points(), err, f.prev_h, 0.5 if walling else 5.)
    if h is None:
        return 0., f.side * a.max_ang, reason or 'vfh: no gap, turning'
    f.prev_h, ang = h, clamp(1.5 * h, a.max_ang)
    lin = 0. if abs(h) > 0.6 else a.max_lin * (1 - abs(h) / 0.6)
    lin = max(0., min(lin, 0.5 * (clr - a.stop_dist), 0.5 * dist + 0.03))
    return lin, ang, reason or (f'{"wall" if walling else "vfh"} {dist:.2f}m to point, goal '
                                f'{math.degrees(err):+.0f} -> go {math.degrees(h):+.0f}deg, clear {min(clr, 9):.2f}m')


def search_turn(f):
    """SEARCH (person): turn in place toward f.side."""
    return f.side * f.a.search_ang


def guard_pursue(f, blk):
    """guard (person PURSUE): VFH already steers around; only an obstacle nearer than hard_stop stops forward."""
    if f.state == 'PURSUE' and blk and blk.startswith('obstacle'):
        m = f.sensors.sector_min(-30, 30)
        return None if m > f.a.hard_stop else f'hard stop {m:.2f}m'
    return blk
