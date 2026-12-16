"""VFH+ from one scan (SPEC_person.md E): 5 deg sectors, each point within `look` blocks +-asin(R/r);
pick the free sector with the lowest  5*|goal-c| + 2*|c| + 2*|prev-c|  (w_goal lower while wall-following)."""
import math
from vision import wrap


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
