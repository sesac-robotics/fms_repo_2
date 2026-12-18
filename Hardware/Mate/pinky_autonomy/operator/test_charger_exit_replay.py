"""Replay the deployed C2 exit using the current Nav2 controller parameters.

This is a kinematic regression, not a replacement for an observed vehicle test.
Collision checks use the larger monitoring body even though FollowPathGraph
normally delegates collision stopping to the live lidar monitor.
"""
import json
import math
import os
from pathlib import Path
import unittest

import test_charger_exit as fixtures
import path_plan as pp
import rpp_replay as replay
import upgrade


def polygon_at(points, pose):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * u - s * v, y + s * u + c * v) for u, v in points]


def overlap(first, second):
    """Independent separating-axis check for the convex vehicle outlines."""
    for polygon in (first, second):
        for a, b in zip(polygon, polygon[1:] + polygon[:1]):
            nx, ny = a[1] - b[1], b[0] - a[0]
            one = [x * nx + y * ny for x, y in first]
            two = [x * nx + y * ny for x, y in second]
            if max(one) < min(two) or max(two) < min(one):
                return False
    return True


class C2ReplayTest(unittest.TestCase):
    report = []

    @classmethod
    def setUpClass(cls):
        fixtures.ChargerExitTest.setUpClass()
        cls.factory = fixtures.ChargerExitTest()
        cls.mission_cfg = cls.factory.cfg
        nav = fixtures.ROOT.parent / 'farmmate/config/param/nav2_basket.yaml'
        cls.controller = dict(upgrade.controller_params(str(nav), 'FollowPathGraph'))
        cls.body = pp.body_corners(cls.mission_cfg['footprint'])
        cls.controller.update(collision_check=True, footprint=cls.body, footprint_padding=pp.PAD)
        path = Path(cls.mission_cfg['map_path'])
        cls.occupancy = replay.OccupancyMap1cm(path.with_suffix('.pgm'), path)
        cls.outlines = [pp._grow(pp.FOOT, pp.PAD), pp._grow(cls.body, pp.PAD)]
        cls.parked = [polygon_at(body, pose) for body in cls.outlines for pose in
                      ((2.12, 2.386, -math.pi / 2), (2.138, 2.502, -1.623))]

    def departure(self, pose):
        segment = self.factory.segment()
        io = fixtures.IO(pose)
        segment.start(io, 0.0)
        self.assertEqual(segment.tick(io, 0.0), fixtures.core.RUNNING)
        self.assertEqual(io.sent[0][1], 'FollowPathGraph')
        self.assertIsNone(segment.rev)
        self.assertEqual(io.commands, [])
        return segment, io.sent[0][0]

    def check_motion(self, segment, path, result):
        self.assertTrue(result.ok, result.reason)
        self.assertEqual(result.sign_flips, 0)
        self.assertTrue(segment.fit.fits_path(result.trajectory))
        self.assertTrue(segment.exit_fit.fits_path(result.trajectory))
        for poses in (path, result.trajectory):
            for pose in poses:
                for body in self.outlines:
                    polygon = polygon_at(body, pose)
                    self.assertFalse(any(overlap(polygon, parked) for parked in self.parked))

    def test_position_and_heading_sensitivity(self):
        cases = [('base', 0, 0, 0), ('x-1cm', -.01, 0, 0), ('x+1cm', .01, 0, 0),
                 ('y-1cm', 0, -.01, 0), ('y+1cm', 0, .01, 0),
                 ('yaw-3deg', 0, 0, -3), ('yaw+3deg', 0, 0, 3),
                 ('near-wall', .01, .01, 3), ('away-from-wall', -.01, -.01, -3)]
        for label, dx, dy, degrees in cases:
            with self.subTest(label=label):
                pose = (2.294 + dx, 2.329 + dy, math.radians(-92.7 + degrees))
                if label == 'near-wall':
                    segment = self.factory.segment()
                    io = fixtures.IO(pose)
                    self.factory.assert_stopped(segment, io)
                    self.report.append(dict(case=label, start=pose, stopped=True,
                                            reason=segment.note))
                    continue
                segment, path = self.departure(pose)
                result = replay.replay_rpp(path, pose, self.controller, self.occupancy)
                self.check_motion(segment, path, result)
                nearest = min(math.dist(q[:2], (2.12, 2.17)) for q in result.trajectory)
                self.assertLessEqual(nearest, 0.10)
                self.assertTrue(all(q[1] <= pose[1] + 1e-9 for q in result.trajectory))
                self.report.append(dict(case=label, start=pose, length_m=pp.length(path),
                                        replay_ok=result.ok, final_pose=result.final_pose,
                                        nearest_N1_m=nearest,
                                        replay_wall_clearance_m=segment.exit_fit.clearance(result.trajectory)))
                if label == 'base':
                    self.report[-1].update(path=path, trajectory=result.trajectory,
                                           keepouts=segment.p['exit_keepouts'])

    def test_next_move_after_N1_pass_does_not_require_in_place_turn(self):
        pose = (2.294, 2.329, math.radians(-92.7))
        segment, path = self.departure(pose)
        first = replay.replay_rpp(path, pose, self.controller, self.occupancy)
        via_index = segment.via_idx[0]
        progress, handoff = 0, None
        for q in first.trajectory:
            progress = pp.progress(path, q[0], q[1], progress)
            if progress >= via_index:
                handoff = q
                break
        self.assertIsNotNone(handoff)
        self.assertLessEqual(math.dist(handoff[:2], (2.12, 2.17)), 0.10)
        nodes = ('O1', 'F2E')
        coordinates = [self.mission_cfg['graph_nodes'][name] for name in nodes]
        cmd = fixtures.mc.Cmd(2, fixtures.mc.MOVE, nodes, [q[0] for q in coordinates],
                              [q[1] for q in coordinates], [0.0, 0.0], '', 5)
        raw, _ = fixtures.mc.plan(cmd, self.mission_cfg, self.factory.bays, 'N1')
        runner = fixtures.mc.MoveRunner(self.mission_cfg, self.factory.bays, robot_id=5)
        runner.charger_departure = {key: segment.p[key] for key in
                                    ('charger_exit', 'exit_foot', 'exit_keepouts', 'exit_margin')}
        runner._guard_charger_departure(fixtures.IO(handoff), cmd, raw)
        self.assertTrue(raw[0]['charger_exit'])
        raw[0].update(clear_costmaps=False, obstacle=False, moving=False)
        following = fixtures.core.build_segments(raw, self.factory.bays)[0]
        io = fixtures.IO(handoff)
        following.start(io, 0.0)
        self.assertEqual(following.tick(io, 0.0), fixtures.core.RUNNING)
        self.assertEqual(io.commands, [])
        self.assertIsNone(following.turn_to)
        result = replay.replay_rpp(io.sent[0][0], handoff, self.controller, self.occupancy)
        self.check_motion(segment, io.sent[0][0], result)
        self.report.append(dict(case='N1-handoff-to-F2E', start=handoff,
                                replay_ok=result.ok, final_pose=result.final_pose))


if __name__ == '__main__':
    program = unittest.main(exit=False)
    destination = os.environ.get('CHARGER_EXIT_REPORT')
    if destination:
        Path(destination).write_text(json.dumps(C2ReplayTest.report, indent=2) + '\n')
    raise SystemExit(0 if program.result.wasSuccessful() else 1)
