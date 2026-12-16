"""--team-nav2: who publishes cmd_vel. The team Nav2 drives (FM call moves and our goals); we publish only our own
in-place turn and ZERO_N zeros after it. No ROS needed (main.TeamGate is plain Python)."""
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from config import parse
from main import TeamGate, ZERO_N
from nav import Nav


class Gate(unittest.TestCase):
    def test_silent_before_start(self):          # FM call move: team Nav2 drives, we stay quiet
        g = TeamGate()
        self.assertFalse(any(g(0., 0., False) for _ in range(100)))

    def test_silent_while_nav2_drives(self):
        g = TeamGate()
        self.assertFalse(g(0., 0., True))
        self.assertFalse(g(0.03, 0.2, True))    # guard output while Nav2 drives is never published

    def test_own_turn_then_zeros_then_silent(self):
        g = TeamGate()
        self.assertTrue(g(0., 0.3, False))
        self.assertEqual([g(0., 0., False) for _ in range(ZERO_N + 3)], [True] * ZERO_N + [False] * 3)

    def test_nav2_takes_over_after_turn(self):   # a goal sent mid-turn: Nav2 stops our zeros
        g = TeamGate()
        g(0., 0.3, False)
        self.assertFalse(g(0., 0., True))
        self.assertFalse(g(0., 0., False))


class Options(unittest.TestCase):
    def quiet_error(self, argv):
        with self.assertRaises(SystemExit), open('/dev/null', 'w') as dn:
            err, sys.stderr = sys.stderr, dn
            try:
                parse(argv)
            finally:
                sys.stderr = err

    def test_drive_defaults(self):
        self.assertFalse(parse([]).drive)
        self.assertTrue(parse(['--drive']).drive)
        self.assertTrue(parse(['--mode', 'photo', '--fms', '12']).drive)
        self.assertFalse(parse(['--mode', 'photo', '--fms', '12', '--dry-run']).drive)
        self.quiet_error(['--drive', '--dry-run'])

    def test_team_nav2(self):
        self.assertEqual(parse(['--team-nav2', '1']).team_nav2, 1)
        self.quiet_error(['--mode', 'person', '--team-nav2', '1'])     # this folder is photo only
        self.quiet_error(['--mode', 'photo', '--team-nav2', '2'])

    def test_no_turn(self):                      # basket robots: no own in-place turn, no search turn
        self.assertEqual(parse([]).no_turn, 0)
        self.assertEqual(parse(['--fms', '2', '--team-nav2', '1', '--no-turn', '1']).no_turn, 1)
        self.quiet_error(['--no-turn', '2'])

    def test_action_names(self):                 # relative names stay for the own Nav2; team Nav2 gets the prefix
        names, NS = [], types.SimpleNamespace
        fake = {'rclpy': NS(), 'rclpy.action': NS(ActionClient=lambda node, typ, name: names.append(name)),
                'nav2_msgs': NS(), 'nav2_msgs.action': NS(NavigateToPose=None, Spin=None)}
        with patch.dict(sys.modules, fake):
            for prefix in ('', '/mate2', '/mate2/'):
                Nav(NS(), False, prefix)
        self.assertEqual(names, ['navigate_to_pose', 'spin', '/mate2/navigate_to_pose', '/mate2/spin',
                                 '/mate2/navigate_to_pose', '/mate2/spin'])


if __name__ == '__main__':
    unittest.main()
