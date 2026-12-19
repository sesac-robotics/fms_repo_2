"""--team-nav2: who publishes cmd_vel. The team Nav2 drives (FM call moves and our goals); we publish only our own
in-place turn and ZERO_N zeros after it. No ROS needed (main.TeamGate is plain Python)."""

import math
import sys
import types
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from threading import Lock

from config import parse
from fsm import FSM
from main import ZERO_N, FollowFilter, TeamGate
from nav import Nav


class Future:
    def __init__(self):
        self.callbacks = []
        self.value = None

    def add_done_callback(self, callback):
        self.callbacks.append(callback)

    def result(self):
        return self.value

    def finish(self, value):
        self.value = value
        for callback in self.callbacks:
            callback(self)


class Handoff(unittest.TestCase):
    def test_filter_never_replays_stale_or_opposite_command(self):
        gate = FollowFilter(timeout=0.3)
        gate.receive(0.05, 0.2, 10.0)
        self.assertEqual(gate.command((0.05, 0.2), 10.1, False), (0.05, 0.2))
        self.assertEqual(gate.command((0.0, 0.0), 10.1, False), (0.0, 0.0))
        self.assertEqual(gate.command((0.0, -0.2), 10.1, False), (0.0, 0.0))
        self.assertEqual(gate.command((0.05, 0.2), 10.31, False), (0.0, 0.0))
        self.assertIsNone(gate.command((0.05, 0.2), 10.1, True))

    def test_hybrid_follow_and_search_turn(self):
        opts = parse(["--fms", "2", "--team-nav2", "1", "--ns", "/mate2", "--hybrid-follow", "1", "--dry-run"])
        nav = types.SimpleNamespace(driving=lambda: False, cancel=lambda: None)
        fsm = FSM(opts, None, nav)
        v, w, _ = fsm.follow([0.65, 0.2, 0.85, 0.8], 1.0, (0.0, 0.0, 0.0))
        self.assertEqual(v, 0.0)
        self.assertLess(w, 0.0)
        fsm.state = "SEARCH"
        fsm.hybrid_search_world = math.radians(12.0)
        w, _ = fsm.search(1.0, (0.0, 0.0, 0.0), None, 0.0, "")
        self.assertEqual(w, 0.0)
        w, _ = fsm.search(1.05, (0.0, 0.0, 0.0), None, 0.0, "")
        self.assertGreater(w, 0.0)
        # 12-17 user: SEARCH always sweeps 90 deg toward the lost side (was: last-seen heading + 8 deg, done at 20 deg).
        # w, _ = fsm.search(1.1, (0., 0., math.radians(20.)), None, 0., '')   # before 12-17
        w, _ = fsm.search(1.1, (0.0, 0.0, math.radians(20.0)), None, 0.0, "")
        self.assertGreater(w, 0.0)
        self.assertEqual(fsm.state, "SEARCH")
        # w, _ = fsm.search(5., (0., 0., math.radians(89.)), None, 0., '')   # 12-17 before: lost side only -> done
        # self.assertEqual(w, 0.)
        # self.assertEqual(fsm.state, 'WAIT')
        # 12-17 user: lost side 90, then 180 back to 90 the other way (both sides of the start heading)
        w, _ = fsm.search(5.0, (0.0, 0.0, math.radians(89.0)), None, 0.0, "")
        self.assertAlmostEqual(w, -0.3)
        self.assertEqual(fsm.state, "SEARCH")
        w, _ = fsm.search(8.0, (0.0, 0.0, 0.0), None, 0.0, "")
        self.assertAlmostEqual(w, -0.3)
        w, _ = fsm.search(12.0, (0.0, 0.0, math.radians(-89.0)), None, 0.0, "")
        self.assertEqual((w, fsm.state), (0.0, "WAIT"))
        # fsm.state, fsm.hybrid_search_sweep = 'SEARCH', None     # 12-17: 20 s limit (was 10 s)
        # fsm.search(20., (0., 0., 0.), None, 0., '')
        # fsm.search(30.1, (0., 0., 0.), None, 0., '')
        # self.assertEqual(fsm.state, 'SEARCH')
        # fsm.search(40.1, (0., 0., 0.), None, 0., '')
        # self.assertEqual(fsm.state, 'WAIT')
        fsm.state, fsm.hybrid_search_sweep = "SEARCH", None  # 12-17 user: 25 s limit (was 20 s)
        fsm.search(20.0, (0.0, 0.0, 0.0), None, 0.0, "")
        fsm.search(44.9, (0.0, 0.0, 0.0), None, 0.0, "")
        self.assertEqual(fsm.state, "SEARCH")
        fsm.search(45.1, (0.0, 0.0, 0.0), None, 0.0, "")
        self.assertEqual(fsm.state, "WAIT")
        # 12-17 user: card did not move -> right 90 first, then left to +90 from the start; 0.3 rad/s cap
        fsm.state, fsm.hybrid_search_sweep, fsm.side, fsm.side_known = "SEARCH", None, -1.0, False
        fsm.search(50.0, (0.0, 0.0, 0.0), None, 0.0, "")
        w, _ = fsm.search(50.1, (0.0, 0.0, 0.0), None, 0.0, "")
        self.assertAlmostEqual(w, -0.3)
        w, _ = fsm.search(53.0, (0.0, 0.0, math.radians(-89.0)), None, 0.0, "")
        self.assertAlmostEqual(w, 0.3)
        self.assertEqual(fsm.state, "SEARCH")
        w, _ = fsm.search(56.0, (0.0, 0.0, 0.0), None, 0.0, "")
        self.assertAlmostEqual(w, 0.3)
        w, _ = fsm.search(59.0, (0.0, 0.0, math.radians(89.0)), None, 0.0, "")
        self.assertEqual((w, fsm.state), (0.0, "WAIT"))

    def test_reacquisition_waits_for_nav_terminal(self):
        opts = parse(["--fms", "2", "--team-nav2", "1", "--ns", "/mate2", "--hybrid-follow", "1", "--dry-run"])
        nav = types.SimpleNamespace(driving=lambda: True)
        sensors = types.SimpleNamespace(block=lambda: None)
        fsm = FSM(opts, sensors, nav)
        fsm.state = "FOLLOW"
        v, w, reason = fsm.guard(0.05, 0.2, "reacquired")
        self.assertEqual((v, w), (0.0, 0.0))
        self.assertIn("terminal", reason)

    def test_cancel_before_accept_waits_for_terminal_result(self):
        accepted, result = Future(), Future()
        canceled = []
        handle = types.SimpleNamespace(
            accepted=True, get_result_async=lambda: result, cancel_goal_async=lambda: canceled.append(True)
        )
        client = types.SimpleNamespace(send_goal_async=lambda goal: accepted)
        nav = Nav.__new__(Nav)
        nav._lock, nav.status, nav.live = Lock(), "idle", True
        nav.handle, nav.cancel_requested, nav.wait_terminal = None, False, True
        self.assertTrue(nav._send_wait_terminal(client, object()))
        nav.cancel()
        self.assertTrue(nav.driving())
        accepted.finish(handle)
        self.assertEqual(len(canceled), 1)
        self.assertTrue(nav.driving())
        self.assertFalse(nav._send_wait_terminal(client, object()))
        result.finish(types.SimpleNamespace(status=5))
        self.assertEqual(nav.status, "canceled")
        self.assertFalse(nav.driving())

    def test_failed_result_read_stays_blocked(self):
        accepted, result = Future(), Future()
        handle = types.SimpleNamespace(accepted=True, get_result_async=lambda: result, cancel_goal_async=lambda: None)
        nav = Nav.__new__(Nav)
        nav._lock, nav.status, nav.live = Lock(), "idle", True
        nav.handle, nav.cancel_requested, nav.wait_terminal = None, False, True
        nav._send_wait_terminal(types.SimpleNamespace(send_goal_async=lambda goal: accepted), object())
        accepted.finish(handle)
        result.finish(None)
        self.assertEqual(nav.status, "unknown")
        self.assertTrue(nav.driving())


class Gate(unittest.TestCase):
    def test_silent_before_start(self):  # FM call move: team Nav2 drives, we stay quiet
        g = TeamGate()
        self.assertFalse(any(g(0.0, 0.0, False) for _ in range(100)))

    def test_silent_while_nav2_drives(self):
        g = TeamGate()
        self.assertFalse(g(0.0, 0.0, True))
        self.assertFalse(g(0.03, 0.2, True))  # guard output while Nav2 drives is never published

    def test_own_turn_then_zeros_then_silent(self):
        g = TeamGate()
        self.assertTrue(g(0.0, 0.3, False))
        self.assertEqual([g(0.0, 0.0, False) for _ in range(ZERO_N + 3)], [True] * ZERO_N + [False] * 3)

    def test_nav2_takes_over_after_turn(self):  # a goal sent mid-turn: Nav2 stops our zeros
        g = TeamGate()
        g(0.0, 0.3, False)
        self.assertFalse(g(0.0, 0.0, True))
        self.assertFalse(g(0.0, 0.0, False))


class Options(unittest.TestCase):
    def quiet_error(self, argv):
        with self.assertRaises(SystemExit), open("/dev/null", "w") as dn:
            err, sys.stderr = sys.stderr, dn
            try:
                parse(argv)
            finally:
                sys.stderr = err

    def test_drive_defaults(self):
        self.assertFalse(parse([]).drive)
        self.assertTrue(parse(["--drive"]).drive)
        self.assertTrue(parse(["--mode", "photo", "--fms", "12"]).drive)
        self.assertFalse(parse(["--mode", "photo", "--fms", "12", "--dry-run"]).drive)
        self.quiet_error(["--drive", "--dry-run"])

    def test_team_nav2(self):
        self.assertEqual(parse(["--team-nav2", "1"]).team_nav2, 1)
        self.quiet_error(["--mode", "person", "--team-nav2", "1"])  # this folder is photo only
        self.quiet_error(["--mode", "photo", "--team-nav2", "2"])

    def test_hybrid_auto_and_legacy_override(self):
        args = ["--fms", "2", "--team-nav2", "1", "--ns", "/mate2"]
        self.assertEqual(parse(args).hybrid_follow, 1)
        self.assertEqual(parse(args + ["--hybrid-follow", "0"]).hybrid_follow, 0)

    def test_no_turn(self):  # basket robots: no own in-place turn, no search turn
        self.assertEqual(parse([]).no_turn, 0)
        self.assertEqual(parse(["--fms", "2", "--team-nav2", "1", "--no-turn", "1"]).no_turn, 1)
        self.quiet_error(["--no-turn", "2"])

    def test_action_names(self):  # relative names stay for the own Nav2; team Nav2 gets the prefix
        names, NS = [], types.SimpleNamespace
        fake = {
            "rclpy": NS(),
            "rclpy.action": NS(ActionClient=lambda node, typ, name: names.append(name)),
            "nav2_msgs": NS(),
            "nav2_msgs.action": NS(NavigateToPose=None, Spin=None),
        }
        with patch.dict(sys.modules, fake):
            for prefix in ("", "/mate2", "/mate2/"):
                Nav(NS(), False, prefix)
        self.assertEqual(
            names,
            [
                "navigate_to_pose",
                "spin",
                "/mate2/navigate_to_pose",
                "/mate2/spin",
                "/mate2/navigate_to_pose",
                "/mate2/spin",
            ],
        )


if __name__ == "__main__":
    unittest.main()
