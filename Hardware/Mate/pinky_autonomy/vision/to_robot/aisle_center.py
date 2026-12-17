"""양쪽 벽까지의 LiDAR 거리로 통로 가운데를 따라가게 한다. 갈지 멈출지는 카메라가 정한다."""
import math
from collections import deque

import numpy as np

from aisle_fusion import fit_wall
from scan_geom import scan_to_points

LOOKAHEAD_M = 0.15            # 치우침을 이 거리 앞에서 없애는 방향으로 튼다
MAX_HEADING = math.radians(10)
TURN_GAIN = 1.5
MAX_WALL_ANGLE = math.radians(15)   # 양쪽 벽 방향이 이보다 다르면 통로로 보지 않는다
WIDTH_RANGE_M = (0.20, 0.50)
MAX_AGE_S = 0.5
OPEN_AHEAD_M = 0.45
MAX_BLOCKED = 0.6             # 앞을 막은 물체가 통로 폭의 이 비율보다 넓으면 벽으로 본다 (로봇·상자는 약 0.4)
END_GAP_M = 0.03              # 025: 점 사이가 이만큼 벌어지면 다른 칸막이
END_TOL_M = 0.01              # 칸막이 끝이 한 줄에서 벗어나도 되는 거리
END_SPAN_M = 0.12             # 한쪽 줄을 이루는 칸막이 끝들의 앞뒤 길이
WALL_SKIN_M = 0.03           # 벽에서 이만큼 안쪽부터 통로 안 물체로 본다


def divider_ends(points):
    """025: 칸이 뚫린 선반에서 칸막이마다 통로 쪽 끝점 (N, 2). points는 각도 순서."""
    if len(points) < 3:
        return np.zeros((0, 2))
    ends = []
    for piece in np.split(points, np.flatnonzero(np.linalg.norm(np.diff(points, axis=0), axis=1) > END_GAP_M) + 1):
        y = piece[:, 1]
        if len(piece) < 3 or np.ptp(np.sign(y)) > 0:      # 통로를 가로지른 것은 앞뒤 벽이나 장애물
            continue
        end = piece[int(np.argmin(np.abs(y)))]
        if -0.35 < end[0] < 0.65 and 0.06 < abs(end[1]) < 0.45:
            ends.append(end)
    return np.array(ends).reshape(-1, 2)


def shelf_lines(ends, most_m, least_m=0.24):
    """양쪽 칸막이 끝을 나란한 두 줄로 잇는다. (왼쪽 m, 오른쪽 m, 방향 rad) 또는 None. 폭은 least_m~most_m만."""
    sides = [ends[ends[:, 1] > 0], ends[ends[:, 1] < 0]]
    if min(len(s) for s in sides) < 2:
        return None
    best = None
    for side in sides:
        for i in range(len(side)):
            for k in range(i + 1, len(side)):
                dx, dy = side[k] - side[i]
                if abs(dx) < END_SPAN_M or abs(dy / dx) > 0.40:
                    continue
                slope = dy / dx
                across = [s[:, 1] - slope * s[:, 0] for s in sides]
                for a in across[0]:
                    for b in across[1]:
                        width = (a - b) / math.hypot(1.0, slope)
                        if not least_m <= width <= most_m:
                            continue
                        hits = [np.abs(across[0] - a) < END_TOL_M, np.abs(across[1] - b) < END_TOL_M]
                        if min(h.sum() for h in hits) < 2 or min(np.ptp(s[h, 0]) for s, h in zip(sides, hits)) < END_SPAN_M:
                            continue
                        score = (sum(h.sum() for h in hits), -width)
                        if best is None or score > best[0]:
                            best = score, hits
    if best is None or best[0][0] < 5:
        return None
    left, right = (s[h] for s, h in zip(sides, best[1]))
    rows = np.vstack([np.c_[left[:, 0], np.ones(len(left)), np.zeros(len(left))], np.c_[right[:, 0], np.zeros(len(right)), np.ones(len(right))]])
    slope, a, b = np.linalg.lstsq(rows, np.r_[left[:, 1], right[:, 1]], rcond=None)[0]
    return float(a), float(-b), math.atan(slope)


class AisleCenter:
    def __init__(self, front_deg, corridor_m=0.0):
        self.corridor_m, self.shelf = corridor_m, False
        self.widest = max(WIDTH_RANGE_M[1], corridor_m + 0.05)      # 024: 50cm 통로
        self.front_deg = front_deg
        self.rng = np.random.default_rng(0)
        self.history = deque(maxlen=5)
        self.side_history = {1: deque(maxlen=5), -1: deque(maxlen=5)}   # 한쪽씩 잰 벽 (왼쪽 1, 오른쪽 -1)
        self.received_at = None
        self.points = None
        self.lines = None

    def update(self, sample):
        if sample is None or sample.received_at == self.received_at:
            return
        self.received_at = sample.received_at
        points, _, _, _ = scan_to_points(sample.ranges, sample.angle_min, sample.angle_step, -self.front_deg,
                                         180.0, max(0.02, sample.range_min), min(1.0, sample.range_max))
        self.points, self.lines = points, None
        ahead = points[(points[:, 0] > -0.10) & (points[:, 0] < 0.45)]
        walls = []
        for sign in (1, -1):  # 왼쪽, 오른쪽
            side = sign * ahead[:, 1]
            wall = fit_wall(ahead[(side > 0.06) & (side < 0.45)], self.rng)
            if wall is None:
                self.side_history[sign].clear()
                walls.append(None)
                continue
            centre, direction = wall
            walls.append((sign * (centre[1] - centre[0] * direction[1] / direction[0]),
                          math.atan2(direction[1], direction[0])))
            self.side_history[sign].append(walls[-1])
        fits = None not in walls and abs((walls[0][0] + walls[1][0]) * math.cos(walls[0][1]) - self.corridor_m) <= 0.04
        ends = None if fits or not self.corridor_m else shelf_lines(divider_ends(points), self.corridor_m + 0.04)
        if (ends is not None) != self.shelf:
            self.history.clear()
        self.shelf = ends is not None
        if self.shelf:         # 025: 판판한 벽이 없고 칸막이 끝만 보이는 선반 통로
            for history in self.side_history.values():
                history.clear()
            left, right, angle = ends
            self.lines = (left, math.tan(angle), right, math.tan(angle))
            self.history.append(ends)
            return
        if None in walls:
            self.history.clear()
            return
        (left, left_angle), (right, right_angle) = walls
        if (abs(left_angle - right_angle) > MAX_WALL_ANGLE
                or not WIDTH_RANGE_M[0] <= left + right <= self.widest):
            self.history.clear()
            return
        self.lines = (left, math.tan(left_angle), right, math.tan(right_angle))
        self.history.append((left, right, (left_angle + right_angle) / 2.0))

    def walls(self, now):
        """(왼쪽 m, 오른쪽 m, 로봇 기준 통로 방향 rad) 또는 None."""
        if len(self.history) < 3 or now - self.received_at > MAX_AGE_S:
            return None
        return tuple(np.median(np.array(self.history), axis=0))

    def sides(self, now):
        """LiDAR로 잰 벽만 {1 또는 -1: (거리 m, 로봇 기준 방향 rad)}. 낮은 벽은 빠진다."""
        if self.received_at is None or now - self.received_at > MAX_AGE_S:
            return {}
        return {side: tuple(np.median(np.array(h), axis=0)) for side, h in self.side_history.items() if len(h) >= 3}

    def _inside(self, now, ahead_m):
        """앞 ahead_m까지 양쪽 벽 사이에 있는 점의 y(m). 벽을 못 재면 None."""
        if self.walls(now) is None or self.lines is None:
            return None
        left, left_slope, right, right_slope = self.lines
        x, y = self.points[:, 0], self.points[:, 1]
        inside = ((x > 0.05) & (x < ahead_m) & (y < left + left_slope * x - WALL_SKIN_M)
                  & (y > -right + right_slope * x + WALL_SKIN_M))
        return y[inside]

    def clear_until(self, now, ahead_m):
        """앞 ahead_m까지 양쪽 벽 사이에 LiDAR 점이 하나도 없으면 True. 벽을 못 재면 False."""
        inside = self._inside(now, ahead_m)
        return inside is not None and not inside.size

    def open_ahead(self, now):
        """양쪽 벽이 있고 앞이 벽으로 막히지 않은 통로면 True. 한쪽에 선 로봇·상자는 막힘으로 보지 않는다."""
        inside = self._inside(now, OPEN_AHEAD_M)
        if inside is None:
            return False
        return not inside.size or float(np.ptp(inside)) <= MAX_BLOCKED * (self.lines[0] + self.lines[2])

    def turn(self, now, max_ang):
        """가운데로 가는 회전 속도(+ = 왼쪽) 또는 None(카메라 조향 사용)."""
        walls = self.walls(now)
        if walls is None:
            return None
        left, right, direction = walls
        offset = (left - right) / 2.0     # + = 가운데가 왼쪽에 있음
        heading = direction + float(np.clip(offset / LOOKAHEAD_M, -MAX_HEADING, MAX_HEADING))
        return float(np.clip(TURN_GAIN * heading, -max_ang, max_ang))

    def status(self, now):
        walls = self.walls(now)
        if walls is None:
            return 'center=camera'
        left, right, direction = walls
        return f'center={"shelf" if self.shelf else "lidar"}(L{100 * left:.1f} R{100 * right:.1f}cm {math.degrees(direction):+.0f}deg)'
