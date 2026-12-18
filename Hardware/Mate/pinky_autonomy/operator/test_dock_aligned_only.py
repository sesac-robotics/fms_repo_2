"""Exercise the deployed docking state machine without importing ROS or opening devices.

The AST loader extracts the real Dock.step method, so these regressions cover
its state transitions and outgoing commands rather than a second controller.
Run with: python3 -m unittest discover -s operator -p test_dock_aligned_only.py
"""
import argparse
import ast
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

CORE = Path(__file__).resolve().parents[1] / 'farmmate_mission/farmmate_mission/core'
sys.path.insert(0, str(CORE))
import dock_ctrl
import dock_targets
import path_plan


# Four C2 V fits from the 2026-12-18 scans, transformed with the independently
# fitted straight-wall robot poses. Values are map x/y and inward bisector yaw.
# These fixed geometric estimates do not assert full-map clearance during final
# V entry; the existing map/body models disagree there.
C2_V_FITS = (
    ((2.3019137701297736, 2.7154490660752453), 1.5374384502389244),
    ((2.3025913723844496, 2.717307926670608), 1.5176435795132581),
    ((2.3025538617440158, 2.7218259563693588), 1.5109256639067503),
    ((2.302075959870529, 2.7190674216391018), 1.5126910215122626),
)


def transform_polygon(polygon, pose):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return [(pose[0] + c * x - s * y, pose[1] + s * x + c * y) for x, y in polygon]


def polygons_overlap(a, b):
    """Convex polygon SAT: touching counts as a collision."""
    for polygon in (a, b):
        for p, q in zip(polygon, polygon[1:] + polygon[:1]):
            axis = (p[1] - q[1], q[0] - p[0])
            av = [x * axis[0] + y * axis[1] for x, y in a]
            bv = [x * axis[0] + y * axis[1] for x, y in b]
            if max(av) < min(bv) or max(bv) < min(av):
                return False
    return True


def load_dock_methods():
    """Retain production method bodies while omitting ROS imports and Node setup."""
    path = CORE / 'dock.py'
    source = ast.parse(path.read_text(encoding='utf-8'), filename=str(path))
    dock = next(node for node in source.body if isinstance(node, ast.ClassDef) and node.name == 'Dock')
    step = next(node for node in dock.body if isinstance(node, ast.FunctionDef) and node.name == 'step')
    args = next(node for node in source.body if isinstance(node, ast.FunctionDef) and node.name == 'build_args')
    namespace = dict(vars(dock_ctrl), math=math, argparse=argparse,
                     TARGETS=dock_targets.TARGETS, pick_target=dock_targets.pick_target,
                     V_CAP=0.04, W_CAP=0.6)
    module = ast.fix_missing_locations(ast.Module(body=[step, args], type_ignores=[]))
    exec(compile(module, str(path), 'exec'), namespace)
    return namespace


METHODS = load_dock_methods()


class DockHarness:
    step = METHODS['step']

    def __init__(self, *, aligned_only=True, state='APPROACH', dist=0.42, lat=0.0, yaw_deg=0.0):
        self.args = SimpleNamespace(aligned_only=aligned_only, max_time=60.0,
                                    slide_tol=1.0, corridor=0.0)
        self.c = dock_ctrl.CtrlParams(d_stop=0.202, d_gate=0.30, d_backoff=0.50,
                                     look=0.10, k_w=1.2, gate_lat=0.025, gate_yaw_deg=8.0)
        self.state = state
        self.est = (dist, lat, math.radians(yaw_deg))
        self.run_info, self.t_seen = {'t0': 0.0}, 0.0
        self.tg = SimpleNamespace(name='주차 V', gate_fail='입구 정렬 실패', final_max=None)
        self.corr, self.slid, self.rot_off = False, False, 0.018
        self.rot_planned, self.rot_sign = False, None
        self.bay, self.res = None, object()
        self.retry, self.odom, self.final_start = 0, (0.0, 0.0), None
        self.trace = None
        # An old nonzero command must be cleared when the guard rejects a transition.
        self.cmd = (-0.02, 0.1)
        self.finished, self.rotation_plans = [], 0

    def finish(self, state, reason):
        self.state, self.cmd = state, (0.0, 0.0)
        self.finished.append((state, reason))

    def plan_rotation(self):
        self.rotation_plans += 1

    def moved_recent(self, seconds):
        return None

    def rot_stall(self, now, linear, angular, yaw):
        return None


class AlignedOnlyGuardTest(unittest.TestCase):
    def test_allows_reverse_steering_and_zero_command_in_docking_states(self):
        for state in ('APPROACH', 'FINAL'):
            for linear, angular in ((-0.03, 0.0), (-0.015, 0.12), (0.0, 0.0)):
                with self.subTest(state=state, command=(linear, angular)):
                    self.assertIsNone(dock_ctrl.aligned_only_guard(state, linear, angular))

    def test_rejects_non_docking_maneuvers(self):
        for state in ('ROTATE', 'BACKOFF', 'TURN90', 'SLIDE', 'SHIFT', 'OUT',
                      'LANE_T1', 'LANE_GO', 'LANE_T2'):
            with self.subTest(state=state):
                self.assertIsInstance(dock_ctrl.aligned_only_guard(state), str)

    def test_rejects_actual_forward_motion(self):
        for state in ('APPROACH', 'FINAL'):
            with self.subTest(state=state):
                self.assertIsInstance(dock_ctrl.aligned_only_guard(state, 0.02, 0.0), str)

    def test_rejects_stationary_rotation_in_an_allowed_state(self):
        for linear in (0.0, -1e-12):
            with self.subTest(linear=linear):
                self.assertIsInstance(dock_ctrl.aligned_only_guard('APPROACH', linear, 0.2), str)


class AlignedOnlyDockStepTest(unittest.TestCase):
    def assert_stopped(self, dock):
        self.assertEqual(dock.state, 'FAIL')
        self.assertEqual(dock.cmd, (0.0, 0.0))
        self.assertEqual(len(dock.finished), 1)
        self.assertTrue(dock.finished[0][1])

    def test_aligned_approach_reverses_with_small_heading_correction(self):
        dock = DockHarness(dist=0.42, lat=0.002, yaw_deg=5.0)
        dock.step(0.0)
        self.assertEqual(dock.state, 'APPROACH')
        self.assertLess(dock.cmd[0], 0.0)
        self.assertGreater(dock.cmd[1], 0.0)
        self.assertEqual(dock.finished, [])

    def test_aligned_gate_enters_final_and_keeps_reversing(self):
        dock = DockHarness(dist=0.29, lat=0.003, yaw_deg=3.0)
        dock.step(0.0)
        self.assertEqual(dock.state, 'FINAL')
        self.assertLess(dock.cmd[0], 0.0)
        self.assertEqual(dock.finished, [])

    def test_final_stops_successfully_at_existing_distance(self):
        dock = DockHarness(state='FINAL', dist=0.20)
        dock.step(0.0)
        self.assertEqual(dock.state, 'DONE')
        self.assertEqual(dock.cmd, (0.0, 0.0))

    def test_large_heading_error_fails_without_planning_a_rotation(self):
        dock = DockHarness(dist=0.42, yaw_deg=30.0)
        dock.step(0.0)
        self.assert_stopped(dock)
        self.assertEqual(dock.rotation_plans, 0)

    def test_gate_lateral_error_fails_instead_of_forward_backoff(self):
        dock = DockHarness(dist=0.29, lat=0.04)
        dock.step(0.0)
        self.assert_stopped(dock)

    def test_gate_heading_error_fails_instead_of_forward_backoff(self):
        dock = DockHarness(dist=0.29, yaw_deg=9.0)
        dock.step(0.0)
        self.assert_stopped(dock)

    def test_preexisting_unsafe_state_fails_before_maneuver_execution(self):
        for state in ('ROTATE', 'BACKOFF', 'TURN90', 'SHIFT', 'OUT', 'LANE_GO'):
            with self.subTest(state=state):
                dock = DockHarness(state=state)
                dock.step(0.0)
                self.assert_stopped(dock)
                self.assertEqual(dock.rotation_plans, 0)

    def test_command_guard_blocks_forward_command_even_in_approach(self):
        dock = DockHarness()
        with patch.dict(METHODS, approach_cmd=lambda *_: (-0.02, 0.0)):
            dock.step(0.0)
        self.assert_stopped(dock)

    def test_command_guard_blocks_pivot_command_even_in_approach(self):
        dock = DockHarness()
        with patch.dict(METHODS, approach_cmd=lambda *_: (0.0, 0.2)):
            dock.step(0.0)
        self.assert_stopped(dock)

    def test_legacy_mode_retains_rotation_for_large_heading_error(self):
        dock = DockHarness(aligned_only=False, yaw_deg=30.0)
        dock.step(0.0)
        self.assertEqual(dock.state, 'ROTATE')
        self.assertEqual(dock.cmd[0], 0.0)
        self.assertGreater(abs(dock.cmd[1]), 0.0)
        self.assertEqual(dock.rotation_plans, 1)
        self.assertEqual(dock.finished, [])

    def test_legacy_mode_retains_forward_backoff_after_failed_gate(self):
        dock = DockHarness(aligned_only=False, dist=0.29, lat=0.04)
        dock.step(0.0)
        self.assertEqual(dock.state, 'BACKOFF')
        self.assertGreater(dock.cmd[0], 0.0)
        self.assertEqual(dock.cmd[1], 0.0)
        self.assertEqual(dock.finished, [])

    def test_cli_is_opt_in(self):
        _, defaults = METHODS['build_args'](['--target', 'park'])
        _, aligned = METHODS['build_args'](['--target', 'park', '--aligned-only'])
        self.assertFalse(defaults.aligned_only)
        self.assertTrue(aligned.aligned_only)

    def test_recorded_v_geometries_close_loop_without_forward_pivot_or_c1_collision(self):
        # Current charger launch calibration: --lat-bias 0.6 --yaw-bias -1.4.
        lat_bias, yaw_bias = 0.006, math.radians(-1.4)
        dt = 0.05
        body_shapes = [path_plan._grow(list(shape), path_plan.PAD) for shape in (
            path_plan.FOOT, path_plan.body_corners((0.055, -0.177, 0.055)))]
        parked_shapes = [transform_polygon(shape, parked) for parked in (
            (2.12, 2.386, -math.pi / 2), (2.138, 2.502, -1.623)) for shape in body_shapes]

        for index, (apex, inward_yaw) in enumerate(C2_V_FITS):
            with self.subTest(scan=index):
                pose = [2.286479873435991, 2.2802321774625325, -1.7065064597338686]
                dock = DockHarness()
                park = dock_targets.TARGETS['park'].dock
                dock.c = dock_ctrl.CtrlParams(
                    d_stop=0.202, d_gate=park['d_gate'] / 100.0,
                    d_backoff=park['d_backoff'] / 100.0, look=park['look'] / 100.0,
                    k_w=park['k_w'], gate_lat=park['gate_lat'] / 100.0,
                    gate_yaw_deg=park['gate_yaw'])
                opening = (-math.cos(inward_yaw), -math.sin(inward_yaw))
                visited = set()
                for tick in range(600):
                    now = tick * dt
                    # The laser is 1.7 cm behind base and faces backwards.
                    laser = (pose[0] - 0.017 * math.cos(pose[2]),
                             pose[1] - 0.017 * math.sin(pose[2]))
                    relative = (laser[0] - apex[0], laser[1] - apex[1])
                    distance = relative[0] * opening[0] + relative[1] * opening[1]
                    lateral = opening[0] * relative[1] - opening[1] * relative[0] - lat_bias
                    yaw = dock_ctrl.wrap(inward_yaw - (pose[2] + math.pi) - yaw_bias)
                    dock.est, dock.odom, dock.t_seen = (distance, lateral, yaw), tuple(pose), now

                    for shape in body_shapes:
                        moving = transform_polygon(shape, pose)
                        self.assertFalse(any(polygons_overlap(moving, parked) for parked in parked_shapes),
                                         f'C1 overlap at tick {tick}, pose {pose}')

                    dock.step(now)
                    if dock.state == 'DONE':
                        self.assertEqual(dock.cmd, (0.0, 0.0))
                        self.assertLessEqual(distance, dock.c.d_stop)
                        break
                    self.assertIn(dock.state, ('APPROACH', 'FINAL'), dock.finished)
                    visited.add(dock.state)
                    linear, angular = dock.cmd
                    self.assertLess(linear, 0.0)
                    self.assertIsNone(dock_ctrl.aligned_only_guard(dock.state, linear, angular))
                    pose[2] = dock_ctrl.wrap(pose[2] + angular * dt)
                    pose[0] += linear * dt * math.cos(pose[2])
                    pose[1] += linear * dt * math.sin(pose[2])
                else:
                    self.fail(f'V fit {index} did not dock within 30 seconds')

                self.assertEqual(visited, {'APPROACH', 'FINAL'})
                self.assertEqual(dock.state, 'DONE')
                self.assertEqual(dock.rotation_plans, 0)
                self.assertLess(abs(lateral), 0.003)
                self.assertLess(abs(math.degrees(yaw)), 2.0)


if __name__ == '__main__':
    unittest.main()
