"""Charger departure regressions against the deployed mission core, without ROS."""
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'farmmate_mission/farmmate_mission/core'))
import move_core as mc
import orch_core as core
import path_plan as pp


class IO:
    def __init__(self, pose):
        self.current_pose = pose
        self.sent = []
        self.commands = []
        self.nav_state = None
        self.cancels = 0

    def pose(self):
        return self.current_pose

    def log(self, message):
        pass

    def clear_costmaps(self):
        pass

    def path_ready(self):
        return True

    def path_send(self, poses, controller, checker):
        self.sent.append((poses, controller))
        self.nav_state = 'ACTIVE'

    def nav_cancel(self):
        self.cancels += 1
        self.nav_state = 'CANCELED'

    def nav_result(self):
        return None

    def cmd(self, linear, angular):
        self.commands.append((linear, angular))


class OpenMap:
    def fits_path(self, poses):
        return True

    def clearance(self, poses):
        return math.inf


class ChargerExitTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg, cls.bays = mc.load_config(str(ROOT / 'farmmate_mission/config/move_config.yaml'))

    def segment(self, start='CA2', nodes=('N1', 'O1'), **changes):
        cfg = dict(self.cfg, path_rev_exit=True, obstacle_avoid=True)
        xy = [cfg['graph_nodes'][name] for name in nodes]
        cmd = mc.Cmd(1, mc.MOVE, list(nodes), [q[0] for q in xy],
                     [q[1] for q in xy], [0.0] * len(xy), '', 5)
        raw, _ = mc.plan(cmd, cfg, self.bays, start)
        raw[0].update(clear_costmaps=False, obstacle=False, **changes)
        return core.build_segments(raw, self.bays)[0]

    def assert_stopped(self, seg, io):
        seg.start(io, 0.0)
        self.assertEqual(seg.tick(io, 0.0), core.FAIL)
        self.assertIn('충전소 전진 출차', seg.note)
        self.assertEqual(io.sent, [])
        self.assertFalse(any(v or w for v, w in io.commands))
        self.assertIsNone(seg.rev)
        self.assertIsNone(seg.creep)

    def test_recorded_c2_start_cannot_repeat_reverse_into_c1(self):
        io = IO((2.294, 2.329, math.radians(-92.7)))
        seg = self.segment()
        seg.start(io, 0.0)
        self.assertEqual(seg.tick(io, 0.0), core.RUNNING)
        self.assertEqual(io.sent[0][1], 'FollowPathGraph')
        self.assertIsNone(seg.rev)
        self.assertEqual(io.commands, [])
        path = io.sent[0][0]
        self.assertLess(min(math.dist(q[:2], (2.12, 2.17)) for q in path), 0.09)
        self.assertTrue(all(q[1] <= io.current_pose[1] + 1e-9 for q in path))

    def test_no_path_with_required_clearance_stops(self):
        self.assert_stopped(self.segment(exit_margin=1.0), IO((2.294, 2.329, -math.pi / 2)))

    def test_missing_map_stops_even_with_legacy_reverse_flag(self):
        self.assert_stopped(self.segment(map=None, rev_exit=True), IO((2.294, 2.329, -math.pi / 2)))

    def test_missing_pose_stops(self):
        self.assert_stopped(self.segment(), IO(None))

    def test_avoidance_merge_cannot_bypass_departure_check(self):
        seg = self.segment()
        io = IO((2.294, 2.329, -math.pi / 2))
        seg.start(io, 0.0)
        seg.av_merge = {'ref': [(2.294, 2.329, -math.pi / 2)], 'lat': 0.04}
        with patch.object(pp, 'side_merge') as merge, patch.object(pp, 'plan_forward_exit', return_value=None):
            self.assertEqual(seg.tick(io, 0.0), core.FAIL)
            merge.assert_not_called()
        self.assertEqual(io.sent, [])

    def test_departure_does_not_adopt_or_start_vision_avoidance(self):
        seg = self.segment(avoid=True)
        seg.adopt = object()
        with patch.object(seg, '_adopt_avoid') as adopt:
            seg.start(IO((2.294, 2.329, -math.pi / 2)), 0.0)
            adopt.assert_not_called()
        self.assertFalse(seg.p['avoid'])

    def test_merged_departure_preserves_full_monitoring_body(self):
        seg = self.segment()
        self.assertTrue(seg.p['charger_exit'])
        self.assertFalse(seg.p['rev_exit'])
        self.assertEqual(seg.p['exit_foot'], [list(q) for q in pp.body_corners(self.cfg['footprint'])])
        self.assertEqual(seg.p['via'][0]['name'], 'N1')

    def test_non_charger_path_keeps_ordinary_planning(self):
        seg = self.segment(start='R5', nodes=('R6', 'R7'))
        self.assertFalse(seg.p['charger_exit'])
        self.assertTrue(seg.p['back_out'])

    def test_replacement_departure_cancels_existing_action_before_validation(self):
        cfg = dict(self.cfg, obstacle_stop=False, path_obstacle_stop=False, obstacle_avoid=False)
        runner = mc.MoveRunner(cfg, self.bays, robot_id=5)
        runner.last_node = 'CA1'
        nodes = ['N1', 'R4']
        xy = [cfg['graph_nodes'][name] for name in nodes]
        def command(number):
            return mc.Cmd(number, mc.MOVE, nodes, [q[0] for q in xy],
                          [q[1] for q in xy], [0.0, 0.0], '', 5)
        io = IO((*cfg['graph_nodes']['CA1'], -math.pi / 2))
        runner.command(io, command(1), 0.0)
        runner.tick(io, 0.0)
        runner.tick(io, 0.4)
        self.assertEqual(io.nav_state, 'ACTIVE')
        with patch.object(pp, 'plan_forward_exit', return_value=None):
            runner.command(io, command(2), 0.5)
            self.assertEqual(io.nav_state, 'CANCELED')
            runner.tick(io, 0.5)
            runner.tick(io, 0.9)
        self.assertFalse(runner.busy())
        self.assertEqual(io.nav_state, 'CANCELED')
        self.assertGreater(io.cancels, 0)
        self.assertEqual(len(io.sent), 1)
        self.assertFalse(any(v or w for v, w in io.commands))

    def test_c1_sends_continuous_forward_path_without_rotation(self):
        seg = self.segment(start='CA1', nodes=('N1', 'R4'))
        io = IO((*self.cfg['graph_nodes']['CA1'], -math.pi / 2))
        seg.start(io, 0.0)
        self.assertEqual(seg.tick(io, 0.0), core.RUNNING)
        self.assertEqual(len(io.sent), 1)
        poses, controller = io.sent[0]
        self.assertEqual(controller, 'FollowPathGraph')
        self.assertIsNone(seg.rev)
        self.assertEqual(io.commands, [])
        self.assertEqual(poses[0], io.current_pose)
        self.assertTrue(seg.fit.fits_path(poses))
        self.assertTrue(seg.exit_fit.fits_path(poses))
        for a, b in zip(poses, poses[1:]):
            self.assertLessEqual(math.dist(a[:2], b[:2]), 0.0050001)
            if math.dist(a[:2], b[:2]) > 1e-9:
                direction = math.atan2(b[1] - a[1], b[0] - a[0])
                self.assertGreater(math.cos(direction - a[2]), 0.0)

    def test_departure_guard_survives_N1_command_boundary(self):
        cfg = dict(self.cfg, obstacle_stop=False, path_obstacle_stop=False, obstacle_avoid=False)
        runner = mc.MoveRunner(cfg, self.bays, robot_id=5)
        runner.last_node = 'CA1'
        def command(number, names):
            xy = [cfg['graph_nodes'][name] for name in names]
            return mc.Cmd(number, mc.MOVE, names, [q[0] for q in xy], [q[1] for q in xy],
                          [0.0] * len(names), '', 5)
        io = IO((*cfg['graph_nodes']['CA1'], -math.pi / 2))
        runner.command(io, command(1, ['N1', 'R4']), 0.0)
        runner.tick(io, 0.0)
        runner.tick(io, 0.4)
        self.assertEqual(io.nav_state, 'ACTIVE')
        io.current_pose = (*cfg['graph_nodes']['N1'], -math.pi / 2)
        runner.last_node = 'N1'
        runner.command(io, command(2, ['O1']), 0.5)
        self.assertTrue(runner.mission.segs[0].p['charger_exit'])
        runner.tick(io, 0.5)
        runner.tick(io, 0.9)
        self.assertFalse(runner.busy())
        self.assertEqual(io.nav_state, 'CANCELED')
        self.assertEqual(len(io.sent), 1)
        self.assertFalse(any(v or w for v, w in io.commands))
        # A stopped/retried command cannot discard protection while still near a bay.
        self.assertIsNotNone(runner.charger_departure)
        io.current_pose = (*cfg['graph_nodes']['R4'], -math.pi / 2)
        runner.last_node = 'R4'
        runner.command(io, command(3, ['N1', 'O1']), 1.0)
        self.assertFalse(runner.mission.segs[0].p['charger_exit'])
        self.assertIsNone(runner.charger_departure)

    def test_helper_rejects_backward_destination(self):
        self.assertIsNone(pp.plan_forward_exit((0, 0, 0), [(-0.2, 0)], OpenMap()))

    def test_other_charger_bays_are_reserved_without_mutating_original_map(self):
        import numpy as np
        original = pp.load_map(self.cfg['map_path'], pp.body_corners(self.cfg['footprint']))
        before = original.wall.copy()
        seg = self.segment()
        seg.start(IO((2.294, 2.329, -math.pi / 2)), 0.0)
        self.assertTrue(np.array_equal(original.wall, before))
        self.assertTrue(np.any(seg.exit_fit.wall != before))
        self.assertFalse(seg.exit_fit.fits(2.12, 2.411, -math.pi / 2))
        self.assertTrue(seg.exit_fit.fits(2.294, 2.329, -math.pi / 2))

    def test_helper_discards_hidden_rotation_or_backward_steps(self):
        malformed = [
            [(0, 0, 0), (0, 0, math.pi / 2), (0.3, 0, 0)],
            [(0, 0, 0), (0.2, 0, 0), (0.1, 0, 0), (0.3, 0, 0)],
        ]
        for poses in malformed:
            with self.subTest(poses=poses), patch.object(pp, 'plan', return_value=(poses, 'test', [])):
                result = pp.plan_forward_exit((0, 0, 0), [(0.3, 0)], OpenMap())
                self.assertIsNotNone(result)
                clean, _ = result
                self.assertTrue(all(b[0] > a[0] for a, b in zip(clean, clean[1:])))
                self.assertTrue(all(abs(q[2]) < 1e-9 for q in clean))


if __name__ == '__main__':
    unittest.main()
