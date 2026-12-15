"""Wall-to-wall aisle width at the robot's map position, from the farm map and the aisle graph.

The robot pose (ROS `map` frame) is projected onto the nearest graph edge. Rays are cast
perpendicular to that edge, left and right, until an occupied or unknown map cell; the width is
the median over a few stations from the robot to LOOKAHEAD_M ahead along the edge. The parked
robot is not in the static map, so this is the full aisle width, not the free gap.

Map: map_farm_1cm.pgm/.yaml (1 cm cells). Graph: 005 farm1cm_graph.json (same map frame).
Run `python3 -B map_corridor.py` to print the width along every graph edge.
"""
from dataclasses import dataclass
import json
import math
from pathlib import Path

import numpy as np

DEFAULT_MAP = Path('~/claude/simul_personal_amr/map_farm_1cm.yaml').expanduser()
DEFAULT_GRAPH = (Path(__file__).resolve().parents[3]
                 / '005_graph_aisle_rejoin_Codex/graph_gui/app/mate_graph_click/farm1cm_graph.json')

EDGE_SNAP_M = 0.10       # farther than this from every edge -> no answer (keep the configured width)
LOOKAHEAD_M = 0.30       # stations from the robot to this far ahead along the edge
STATION_STEP_M = 0.05
MAX_RAY_M = 0.60         # a side open farther than this is not an aisle wall
MIN_WIDTH_M, MAX_WIDTH_M = 0.15, 0.60


def read_pgm(path):
    data = Path(path).read_bytes()
    tokens, pos = [], 0
    while len(tokens) < 4:
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b'#':
            pos = data.index(b'\n', pos) + 1
            continue
        end = pos
        while not data[end:end + 1].isspace():
            end += 1
        tokens.append(data[pos:end])
        pos = end
    magic, width, height, maxval = tokens[0], int(tokens[1]), int(tokens[2]), int(tokens[3])
    if magic != b'P5' or maxval > 255:
        raise ValueError(f'{path}: expected an 8-bit binary PGM')
    pixels = np.frombuffer(data, np.uint8, width * height, pos + 1)
    return pixels.reshape(height, width)


def read_map_yaml(path):
    fields = {}
    for line in Path(path).read_text().splitlines():
        key, sep, value = line.partition(':')
        if sep:
            fields[key.strip()] = value.split('#')[0].strip()
    origin = [float(v) for v in fields['origin'].strip('[]').split(',')]
    return {'image': Path(path).parent / fields['image'], 'resolution': float(fields['resolution']),
            'origin': origin, 'negate': int(fields.get('negate', 0)),
            'free_thresh': float(fields.get('free_thresh', 0.196))}


@dataclass
class Width:
    width_m: float
    left_m: float
    right_m: float
    edge: str
    offset_m: float      # robot distance from the edge line (+ left of the edge direction)
    direction: tuple = (1.0, 0.0)   # edge unit vector, pointed along the robot heading


class MapCorridor:
    def __init__(self, map_yaml=DEFAULT_MAP, graph_json=DEFAULT_GRAPH):
        meta = read_map_yaml(map_yaml)
        image = read_pgm(meta['image']).astype(float)
        occupancy = image / 255.0 if meta['negate'] else (255.0 - image) / 255.0
        self.free = occupancy < meta['free_thresh']      # unknown counts as wall
        self.res = meta['resolution']
        self.ox, self.oy = meta['origin'][:2]
        graph = json.loads(Path(graph_json).read_text())
        nodes = {n['id']: (n['x'], n['y']) for n in graph['nodes']}
        self.edges = [(e['id'], np.array(nodes[e['from']], float), np.array(nodes[e['to']], float))
                      for e in graph['edges'] if e['from'] in nodes and e['to'] in nodes]

    def is_free(self, x, y):
        col = int(math.floor((x - self.ox) / self.res))
        row = self.free.shape[0] - 1 - int(math.floor((y - self.oy) / self.res))
        return 0 <= row < self.free.shape[0] and 0 <= col < self.free.shape[1] and bool(self.free[row, col])

    def ray(self, point, direction):
        step = self.res / 2.0
        distance = 0.0
        while distance < MAX_RAY_M:
            if not self.is_free(point[0] + direction[0] * distance, point[1] + direction[1] * distance):
                return distance
            distance += step
        return None

    def nearest_edge(self, x, y, yaw):
        p = np.array([x, y])
        best = None
        for name, a, b in self.edges:
            ab = b - a
            length = float(np.linalg.norm(ab))
            if length < 1e-6:
                continue
            u = ab / length
            t = float(np.clip((p - a) @ u, 0.0, length))
            gap = float(np.linalg.norm(p - (a + t * u)))
            if best is None or gap < best[0]:
                # Point the edge along the robot heading.
                if math.cos(yaw) * u[0] + math.sin(yaw) * u[1] < 0:
                    u = -u
                best = (gap, name, u, a)
        return best

    def width_at(self, x, y, yaw):
        """Width at map pose (x, y, yaw), or None off the graph or in an open area."""
        best = self.nearest_edge(x, y, yaw)
        if best is None or best[0] > EDGE_SNAP_M:
            return None
        _, name, u, a = best
        left_dir = np.array([-u[1], u[0]])
        p = np.array([x, y])
        offset = float((p - a) @ left_dir)
        samples = []
        for s in np.arange(0.0, LOOKAHEAD_M + 1e-9, STATION_STEP_M):
            station = p + s * u
            if not self.is_free(*station):
                break
            left, right = self.ray(station, left_dir), self.ray(station, -left_dir)
            if left is not None and right is not None:
                samples.append((left + right, left, right))
        if not samples:
            return None
        width, left, right = (float(np.median([sample[i] for sample in samples])) for i in range(3))
        if not MIN_WIDTH_M <= width <= MAX_WIDTH_M:
            return None
        return Width(width, left, right, name, offset, (float(u[0]), float(u[1])))


if __name__ == '__main__':
    corridor = MapCorridor()
    print(f'map {corridor.free.shape[1]}x{corridor.free.shape[0]} cells, {len(corridor.edges)} edges')
    for name, a, b in corridor.edges:
        u = (b - a) / max(1e-9, np.linalg.norm(b - a))
        yaw = math.atan2(u[1], u[0])
        widths = []
        for t in np.linspace(0.15, 0.85, 8):
            p = a + t * (b - a)
            w = corridor.width_at(p[0], p[1], yaw)
            widths.append('  -- ' if w is None else f'{100 * w.width_m:5.1f}')
        print(f'{name:28s} len={100 * np.linalg.norm(b - a):5.1f}cm  width(cm) along edge:', ' '.join(widths))
