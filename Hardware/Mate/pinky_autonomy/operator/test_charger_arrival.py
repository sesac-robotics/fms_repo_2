"""Guarded charger return regressions. These tests never import ROS or open devices."""
import json
import math
import os
from pathlib import Path
import unittest
from unittest.mock import patch

import test_charger_exit as fixtures
from test_charger_exit_replay import polygon_at, overlap
import path_plan as pp
import rpp_replay as replay
import upgrade


class ArrivalIO(fixtures.IO):
    def __init__(self, pose):
        super().__init__(pose)
        self.blocked = False
        self.watch_calls = []
        self.sweep_feet = []
        self.dock_calls = []
        self.status = 'IDLE req=0'

    def nav_result(self):
        return None if self.nav_state == 'ACTIVE' else self.nav_state

    def sweep_check(self, yaw_from, yaw_to, foot=None):
        self.sweep_feet.append(foot)
        return 'blocked' if self.blocked else None

    def obstacle_check(self, now):
        return 'blocked' if self.blocked else None

    def obstacle_clear(self, now):
        return not self.blocked

    def obstacle_watch(self, target, **options):
        self.watch_calls.append((target, options))

    def dock_enable(self, enable, topic='dock'):
        self.dock_calls.append((topic, enable))

    def dock_status(self, topic='dock'):
        return self.status, 0.0


class ChargerArrivalTest(unittest.TestCase):
    report = []

    @classmethod
    def setUpClass(cls):
        fixtures.ChargerExitTest.setUpClass()
        cls.cfg, cls.bays = fixtures.ChargerExitTest.cfg, fixtures.ChargerExitTest.bays
        nav = fixtures.ROOT.parent / 'farmmate/config/param/nav2_basket.yaml'
        cls.controller = dict(upgrade.controller_params(str(nav), 'FollowPathReverse'))
        cls.body = pp.body_corners(cls.cfg['footprint'])
        cls.controller.update(collision_check=True, footprint=cls.body, footprint_padding=pp.PAD)
        path = Path(cls.cfg['map_path'])
        cls.occupancy = replay.OccupancyMap1cm(path.with_suffix('.pgm'), path)
        outlines = [pp._grow(pp.FOOT, pp.PAD), pp._grow(cls.body, pp.PAD)]
        cls.outlines = outlines
        cls.parked = [polygon_at(body, pose) for body in outlines for pose in
                      ((2.12, 2.386, -math.pi / 2), (2.138, 2.502, -1.623))]

    def command(self, number=1, kind=None, names=('N1', 'CA2', 'C2')):
        xy = [self.cfg['graph_nodes'][name] for name in names]
        return fixtures.mc.Cmd(number, fixtures.mc.DOCK_IN if kind is None else kind, names,
                               [q[0] for q in xy], [q[1] for q in xy], [0.0] * len(xy),
                               'C2' if kind is None else '', 5)

    def plan(self, **changes):
        raw, marks = fixtures.mc.plan(self.command(), self.cfg, self.bays, 'O1')
        raw[0].update(clear_costmaps=False, obstacle=False, turn_check=False)
        raw[0].update(changes)
        return fixtures.core.build_segments(raw, self.bays), marks

    def ready(self, pose=(1.895, 2.138, math.radians(-136.7)), **changes):
        segments, _ = self.plan(**changes)
        seg, io = segments[0], ArrivalIO(pose)
        seg.start(io, 0.0)
        self.assertEqual(seg.tick(io, 0.0), fixtures.core.RUNNING)
        self.assertEqual(seg.phase, 'turn')
        delta = pp.wrap(seg.turn_to - pose[2])
        self.assertLess(abs(math.degrees(delta)), 65.0)
        seg.tick(io, 0.05)
        self.assertEqual(io.sweep_feet[-1], seg.p['exit_foot'])
        pivot = [(pose[0], pose[1], pp.wrap(pose[2] + delta * k / 60)) for k in range(61)]
        io.current_pose = pivot[-1]
        seg.tick(io, 0.1)
        with patch.object(pp, 'plan_exit', side_effect=AssertionError('legacy reverse fallback must not run')):
            seg.tick(io, 0.8)
        self.assertEqual(seg.phase, 'send')
        seg.tick(io, 0.9)
        self.assertEqual(io.sent[0][1], 'FollowPathReverse')
        return segments, io, pivot

    def feed(self, segment, io, result):
        for index, pose in enumerate(result.trajectory):
            io.current_pose = pose
            self.assertEqual(segment.tick(io, 1.0 + index * 0.05), fixtures.core.RUNNING)
        self.assertEqual(segment.passed, len(segment.via))
        io.nav_state = 'SUCCEEDED'
        return 1.1 + len(result.trajectory) * 0.05

    def test_return_is_reverse_approach_then_V_dock_without_extra_align_or_forward_line(self):
        segments, marks = self.plan()
        self.assertEqual([segment.kind for segment in segments], ['path', 'dock'])
        self.assertTrue(segments[0].p['charger_approach'])
        self.assertTrue(segments[1].p['aligned_only'])
        self.assertEqual(segments[1].p['topic'], 'cdock_aligned')
        self.assertEqual(marks, [(fixtures.mc.PASSED, 'CA2', ''), (fixtures.mc.DONE, 'C2', '')])

    def test_recorded_and_nearby_returns_replay_without_entering_C1(self):
        cases = [('recorded', 1.895, 2.138), ('first-recorded', 1.902, 2.144),
                 ('x-2cm', 1.875, 2.138), ('x+2cm', 1.915, 2.138),
                 ('y-2cm', 1.895, 2.118), ('y+2cm', 1.895, 2.158)]
        for label, x, y in cases:
            with self.subTest(label=label):
                segments, io, pivot = self.ready((x, y, math.radians(-136.7)))
                seg = segments[0]
                path = io.sent[0][0]
                result = replay.replay_rpp(path, path[0], self.controller, self.occupancy)
                self.assertTrue(result.ok, result.reason)
                self.assertEqual(result.sign_flips, 0)
                for poses in (pivot, path, result.trajectory):
                    self.assertTrue(seg.fit.fits_path(poses))
                    self.assertTrue(seg.exit_fit.fits_path(poses))
                    for pose in poses:
                        for body in self.outlines:
                            self.assertFalse(any(overlap(polygon_at(body, pose), parked) for parked in self.parked))
                self.assertLessEqual(min(math.dist(q[:2], (2.12, 2.17)) for q in result.trajectory), 0.10)
                now = self.feed(seg, io, result)
                self.assertEqual(seg.tick(io, now), fixtures.core.DONE)
                self.assertFalse(any(linear > 1e-6 for linear, _ in io.commands))
                row = dict(case=label, initial_turn_deg=math.degrees(pp.wrap(pivot[-1][2] - pivot[0][2])),
                           reverse_length_m=pp.length(path), replay_ok=result.ok,
                           final_pose=result.final_pose,
                           min_clearance_m=seg.exit_fit.clearance(pivot + result.trajectory))
                if label == 'recorded':
                    row.update(path=path, trajectory=result.trajectory, pivot=pivot,
                               keepouts=seg.p['exit_keepouts'])
                self.report.append(row)

    def test_unsafe_start_map_or_clearance_fails_without_sending_a_path(self):
        for changes in ({'map': None}, {'exit_margin': 1.0}):
            with self.subTest(changes=changes):
                seg = self.plan(**changes)[0][0]
                io = ArrivalIO((1.895, 2.138, -2.39))
                seg.start(io, 0.0)
                self.assertEqual(seg.tick(io, 0.0), fixtures.core.FAIL)
                self.assertEqual(io.sent, [])
                self.assertFalse(any(v or w for v, w in io.commands))

    def test_corner_start_which_cannot_pivot_is_refused(self):
        seg = self.plan()[0][0]
        io = ArrivalIO((1.915, 2.158, math.radians(-136.7)))
        seg.start(io, 0.0)
        self.assertEqual(seg.tick(io, 0.0), fixtures.core.FAIL)
        self.assertEqual(io.sent, [])

    def test_missing_reverse_controller_is_refused_before_motion(self):
        cfg = dict(self.cfg, charger_approach_controller='')
        with self.assertRaisesRegex(ValueError, '후진 접근 제어기'):
            fixtures.mc.plan(self.command(), cfg, self.bays, 'O1')

    def test_reverse_lidar_guard_stops_and_never_starts_vision_avoidance(self):
        segments, io, _ = self.ready(obstacle=True)
        seg = segments[0]
        self.assertTrue(io.watch_calls[-1][1]['reverse'])
        self.assertFalse(seg.p['avoid'])
        io.blocked = True
        self.assertEqual(seg.tick(io, 1.0), fixtures.core.RUNNING)
        self.assertEqual(seg.phase, 'blocked')
        self.assertEqual(io.nav_state, 'CANCELED')
        self.assertEqual(io.commands[-1], (0.0, 0.0))

    def test_bad_terminal_heading_cannot_enable_V_docking(self):
        segments, io, _ = self.ready()
        seg = segments[0]
        seg.passed = len(seg.via)
        io.current_pose, io.nav_state = (2.29, 2.30, math.radians(-105)), 'SUCCEEDED'
        mission = fixtures.core.Mission(segments)
        mission.cur = seg
        self.assertEqual(mission.tick(io, 2.0), fixtures.core.FAIL)
        self.assertEqual(io.dock_calls, [])
        self.assertEqual(io.commands[-1], (0.0, 0.0))

    def test_unvisited_reserved_node_prevents_handoff(self):
        segments, io, _ = self.ready()
        seg = segments[0]
        io.current_pose, io.nav_state = (2.29, 2.33, -math.pi / 2), 'SUCCEEDED'
        self.assertEqual(seg.tick(io, 2.0), fixtures.core.FAIL)
        self.assertIn('경유 0/1', seg.note)

    def test_stop_and_new_move_keep_protection_during_arrival(self):
        cfg = dict(self.cfg, path_obstacle_stop=False, obstacle_stop=False)
        runner = fixtures.mc.MoveRunner(cfg, self.bays, robot_id=5)
        runner.last_node = 'O1'
        io = ArrivalIO((1.895, 2.138, -2.39))
        runner.command(io, self.command(), 0.0)
        self.assertIsNotNone(runner.charger_departure)
        runner.command(io, self.command(2, fixtures.mc.STOP, ()), 0.1)
        self.assertIsNotNone(runner.charger_departure)
        runner.last_node = 'N1'
        io.current_pose = (2.2865, 2.2802, math.radians(-97.78))
        runner.command(io, self.command(3, fixtures.mc.MOVE, ('O1',)), 0.2)
        segment = runner.mission.segs[0]
        self.assertTrue(segment.p['charger_exit'])
        self.assertTrue(segment.p['exit_keepouts'])

    def test_V_handoff_rejects_a_controller_that_requests_a_big_rotation(self):
        dock = self.plan()[0][1]
        io = ArrivalIO((2.2865, 2.2802, -math.pi / 2))
        dock.start(io, 0.0)
        self.assertEqual(dock.tick(io, 0.0), fixtures.core.RUNNING)
        io.status = 'ROTATE req=1'
        self.assertEqual(dock.tick(io, 0.1), fixtures.core.FAIL)
        self.assertEqual(io.commands[-1], (0.0, 0.0))
        self.assertEqual(io.dock_calls[-3:], [('cdock_aligned', False)] * 3)


if __name__ == '__main__':
    program = unittest.main(exit=False)
    destination = os.environ.get('CHARGER_ARRIVAL_REPORT')
    if destination:
        Path(destination).write_text(json.dumps(ChargerArrivalTest.report, indent=2) + '\n')
    raise SystemExit(0 if program.result.wasSuccessful() else 1)
