"""Offline photo interlocks: real FSM, Nav callbacks and FmsLink; no ROS, motors, model or live FM.
All ages, non-default speed and depth code here are test fixtures, not deployment choices.
"""

import contextlib
import io
import json
import sys
import types
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from config import parse
from fms_link import FmsLink
from fsm import FSM
from nav import Nav
from vision import box_from

NS = types.SimpleNamespace
FC = NS(
    START=1, UPDATE=2, PAUSE=3, STOP=4, REASON_NONE=0, REASON_LOST=1, REASON_PAUSED=2, REASON_FOUND=3, REASON_RESUMED=4
)
YIELD, FAKE_DEPTH = 5, 240
opts = ["--mode", "photo", "--fms", "2"]
manual = ["--pursue-hold", "1", "--yield-wait", "1", "--depth-reason", str(FAKE_DEPTH)]


class Future:
    def __init__(self, value=None):
        self.value = value

    def result(self):
        return self.value

    def add_done_callback(self, cb):
        self.cb = cb
        if self.value is not None:
            cb(self)

    def complete(self, value):
        self.value = value
        self.cb(self)


class Handle:
    def __init__(self, accepted=True):
        self.accepted, self.canceled, self.future = accepted, False, Future()

    def cancel_goal_async(self):
        self.canceled = True

    def get_result_async(self):
        return self.future


class Action:
    def __init__(self, *args):
        self.goals, self.deferred, self.reject = [], False, False

    def wait_for_server(self, **kw):
        return True

    def send_goal_async(self, goal):
        handle = Handle(not self.reject)
        fut = Future(None if self.deferred else handle)
        self.goals.append((goal, handle, fut))
        return fut


class Goal:
    def __init__(self):
        self.pose = NS(header=NS(), pose=NS(position=NS(), orientation=NS()))
        self.time_allowance = NS()


class Node:
    def __init__(self):
        self.t, self.sent = 100.0, []

    def get_clock(self):
        return self

    def now(self):
        return NS(nanoseconds=round(self.t * 1e9))

    def create_subscription(self, cls, topic, cb, qos):
        self.cb = cb

    def create_publisher(self, cls, topic, qos):
        return NS(publish=lambda m: self.sent.append(json.loads(m.data)))


class PhotoOptions(unittest.TestCase):
    def setUp(self):
        mods = {
            "rclpy": NS(),
            "rclpy.action": NS(ActionClient=Action),
            "rclpy.qos": NS(QoSProfile=NS, ReliabilityPolicy=NS(RELIABLE=1)),
            "std_msgs": NS(),
            "std_msgs.msg": NS(String=NS),
            "farmmate_msgs": NS(),
            "farmmate_msgs.msg": NS(FollowCommand=FC),
            "nav2_msgs": NS(),
            "nav2_msgs.action": NS(NavigateToPose=NS(Goal=Goal), Spin=NS(Goal=Goal)),
        }
        self.enterContext(patch.dict(sys.modules, mods))
        self.enterContext(patch("time.monotonic", lambda: self.node.t))
        self.setup_link(manual)

    def setup_link(self, flags):
        self.node = Node()
        self.a = parse(opts + flags)
        self.nav = Nav(self.node, True)
        self.s = NS(pose=(0.0, 0.0, 0.0), block=lambda: None, turn_blocked=lambda a: False)
        self.f = FSM(self.a, self.s, self.nav)
        self.link = FmsLink(self.node, 2, self.f)

    def queue(self, act, why=0, card="cardA", d=0.45, theta=0.0, stamp=None, robot=2):
        self.node.t += 0.01
        stamp = self.node.now().nanoseconds if stamp is None else stamp
        self.node.cb(
            NS(
                robot_id=robot,
                action=act,
                reason=why,
                person_id=card,
                theta_deg=theta,
                distance_m=d,
                stamp=NS(sec=stamp // 10**9, nanosec=stamp % 10**9),
            )
        )

    def tick(self, *args, **kwargs):
        if args:
            self.queue(*args, **kwargs)
        now = self.node.t
        hold = self.link.hold(now)
        obs = None if hold else self.link.take()
        dets = [{"bbox_xyxy": box_from(*obs[:2], self.a)}] if obs else []
        out = (0.0, 0.0, hold, None) if hold else self.f.step(None, dets, now, obs[2] if obs else now)
        self.link.send(out[2])
        return out[:2]

    def start(self):
        self.tick(FC.START)
        self.assertEqual(self.f.state, "FOLLOW")

    def pursuing(self):
        self.start()
        self.node.t += self.a.grace_s
        self.tick(FC.UPDATE, FC.REASON_LOST)
        self.assertEqual(self.f.state, "PURSUE")

    def waiting(self, expected):
        self.assertEqual(self.f.state, "WAIT")
        self.assertEqual(self.node.sent[-1]["wait"], expected)
        self.assertFalse(self.nav.driving())
        self.assertIsNone(self.link.take())

    def test_invalid_configuration(self):
        cases = [opts + ["--pursue-max-lin", n] for n in ["nan", "inf", "-1", ".05", ".6"]]
        cases += [opts + ["--depth-reason", n] for n in ["-1", "1", "5", "256"]]
        cases += [opts + ["--yield-wait", "2"], ["--pursue-hold", "1"], ["--mode", "photo", "--yield-wait", "1"]]
        for args in cases:
            with self.subTest(args=args), contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                parse(args)

    def test_future_reserved_reason(self):
        with patch.object(FC, "REASON_TEST_RESERVED", FAKE_DEPTH, create=True), self.assertRaises(SystemExit):
            self.setup_link(manual)

    def test_default_off(self):
        self.setup_link([])
        self.assertFalse(self.link.guarded)
        self.assertEqual(self.f.pursue_speed, self.a.max_lin)
        self.pursuing()
        self.nav.handle.future.complete(NS(status=6))
        self.tick()
        self.assertEqual(self.f.state, "SEARCH")

    def test_distance_deadlines(self):
        # goal distance is togo at loss, after the camera/axle offset, not repeated raw ranges.
        for cap, expected in [(0.0, (25.0, 35.0, 47.0, 55.0)), (0.025, (35.0, 55.0, 79.0, 95.0))]:
            for dist, limit in zip((0.25, 0.50, 0.80, 1.0), expected, strict=True):
                with self.subTest(m=dist, cap=cap):
                    self.setup_link(manual + ["--pursue-max-lin", str(cap)])
                    self.start()
                    self.f.last_full = self.f.last_any = dict(
                        pose=self.s.pose, bearing=0.0, dist=dist, src="camera", t=self.node.t, off=0.0
                    )
                    self.f.lost(self.node.t, self.s.pose)
                    self.assertAlmostEqual(self.f.pursue_limit, limit)
                    self.node.t += limit
                    self.f.prog_t = self.node.t  # isolate deadline from the separate progress check
                    self.assertIsNone(self.f.check_pursue(self.node.t))
                    self.node.t += 0.01
                    self.tick()
                    self.waiting("blocked")
                    self.assertIn("pursue_timeout", self.node.sent[-1]["reason"])

    def test_cap_only_pursuit_and_guard(self):
        self.setup_link(manual + ["--pursue-max-lin", ".03"])
        self.start()
        self.f.nav_cmd[:] = [self.node.t, 0.09, 0.7]
        self.assertEqual(self.f.guard(0.0, 0.0, "")[:2], (0.05, 0.3))
        self.node.t += self.a.grace_s
        self.f.nav_cmd[0] = self.node.t
        self.assertEqual(self.tick(FC.UPDATE, FC.REASON_LOST), (0.03, 0.3))
        self.s.block = lambda: "obstacle"
        self.assertEqual(self.f.guard(0.0, 0.0, "")[0], 0.0)
        self.s.block = lambda: "lidar_stale"
        self.assertEqual(self.f.guard(0.0, 0.0, "")[:2], (0.0, 0.0))
        self.s.block = lambda: None
        self.f.nav_cmd[1] = -0.2
        self.assertEqual(self.f.guard(0.0, 0.0, "")[0], 0.0)
        self.f.nav_cmd[1] = 0.05
        self.node.t += 0.31
        self.assertEqual(self.f.guard(0.0, 0.0, "")[:2], (0.0, 0.0))

    def test_progress_not_fixed_six_seconds(self):
        self.pursuing()
        self.node.t += 5.0
        self.s.pose = (0.07, 0.0, 0.0)
        self.tick(FC.UPDATE, FC.REASON_LOST)
        self.node.t += 2.0
        self.tick(FC.UPDATE, FC.REASON_LOST)
        self.assertEqual(self.f.state, "PURSUE")  # 7 s total but progress was 2 s ago
        self.node.t += 4.1
        self.tick(FC.UPDATE, FC.REASON_LOST)
        self.waiting("blocked")
        self.assertIn("pursue_stuck", self.node.sent[-1]["reason"])

    def test_far_stall_is_not_in_the_near_progress_gate(self):
        self.pursuing()
        self.f.goal = (0.8, 0.0)
        self.node.t += 6.1
        self.tick(FC.UPDATE, FC.REASON_LOST)
        self.assertEqual(self.f.state, "PURSUE")

    def test_no_replay_of_delayed_twist_while_waiting(self):
        self.start()
        self.tick(FC.PAUSE, FAKE_DEPTH)
        self.tick(FC.START, FC.REASON_RESUMED)
        self.f.nav_cmd[:] = [self.node.t, 0.05, 0.3]  # residual smoother output while paused
        self.assertEqual(self.tick(FC.UPDATE), (0.0, 0.0))
        self.assertEqual(self.f.state, "FOLLOW")
        self.f.nav_cmd[:] = [self.node.t, 0.05, 0.0]
        self.assertEqual(self.tick(FC.UPDATE), (0.05, 0.0))

    def test_yield_only_and_bad_release_time(self):
        self.setup_link(["--yield-wait", "1"])
        self.start()
        self.tick(FC.PAUSE, YIELD)
        self.tick(FC.START, YIELD, stamp=self.node.now().nanoseconds + 10**9)
        self.tick(FC.UPDATE)
        self.waiting("yield")
        self.tick(FC.START, YIELD)
        self.tick(FC.UPDATE)
        self.assertEqual(self.f.state, "FOLLOW")

    def test_older_action_result_does_not_clear_new_goal(self):
        self.start()
        old = self.nav.handle
        self.tick(FC.PAUSE, YIELD)
        self.tick(FC.START, YIELD)
        self.tick(FC.UPDATE)
        new = self.nav.handle
        old.future.complete(NS(status=6))
        self.assertIs(self.nav.handle, new)
        self.assertTrue(self.nav.driving())

    def test_arrival_and_success_still_search(self):
        for kind in ("odom", "succeeded"):
            self.setup_link(manual)
            self.pursuing()
            if kind == "odom":
                # self.s.pose = (self.f.goal[0] - .059, 0., 0.)   # before 12-17: goal_tol 6 cm
                self.s.pose = (self.f.goal[0] - 0.029, 0.0, 0.0)  # 12-17 user: goal_tol 3 cm
            else:
                self.nav.handle.future.complete(NS(status=4))
            self.tick()
            self.assertEqual(self.f.state, "SEARCH")
            self.assertEqual(len(self.nav.spin_client.goals), 1)

    def test_abort_cancel_no_spin_even_with_same_tick_sighting(self):
        for status in (5, 6):
            self.setup_link(manual)
            self.pursuing()
            self.nav.handle.future.complete(NS(status=status))
            self.f.nav_cmd[:] = [self.node.t, 0.05, 0.3]
            self.assertEqual(self.tick(FC.UPDATE), (0.0, 0.0))
            self.waiting("blocked")
            self.assertEqual(self.f.nav_cmd, [0.0, 0.0, 0.0])
            self.assertEqual(len(self.nav.spin_client.goals), 0)

    def test_immediately_rejected_pursuit(self):
        self.start()
        self.nav.client.reject = True
        self.node.t += 0.51
        self.tick(FC.UPDATE, FC.REASON_LOST)
        self.waiting("blocked")
        self.assertEqual(len(self.nav.spin_client.goals), 0)

    def test_depth_resume_only_after_new_same_id(self):
        self.start()
        h = self.nav.handle
        self.tick(FC.PAUSE, FAKE_DEPTH)
        self.waiting("depth")
        self.assertTrue(h.canceled)
        old = self.node.now().nanoseconds
        for act, why in [(FC.START, YIELD), (FC.START, FC.REASON_FOUND), (FC.START, 0), (FC.UPDATE, 0)]:
            self.assertEqual(self.tick(act, why), (0.0, 0.0))
            self.waiting("depth")
        self.tick(FC.START, FC.REASON_RESUMED, d=0.5)
        self.waiting("depth")
        for kwargs in [
            dict(card="cardB"),
            dict(card=""),
            dict(robot=3),
            dict(d=0.0),
            dict(stamp=old),
            dict(stamp=0),
            dict(theta=float("nan")),
            dict(d=float("inf")),
        ]:
            self.tick(FC.UPDATE, **kwargs)
            self.waiting("depth")
        self.tick(FC.UPDATE, FC.REASON_LOST)
        self.waiting("depth")
        self.tick(FC.UPDATE)
        self.assertEqual(self.f.state, "FOLLOW")

    def test_pause_yield_exact_pair_and_fresh_sighting(self):
        self.start()
        self.tick(FC.PAUSE, YIELD)
        self.waiting("yield")
        self.tick(FC.START, FC.REASON_RESUMED)
        self.tick(FC.UPDATE)
        self.waiting("yield")
        self.tick(FC.START, YIELD)
        self.waiting("yield")
        self.tick(FC.UPDATE, card="cardB")
        self.waiting("yield")
        self.tick(FC.UPDATE)
        self.assertEqual(self.f.state, "FOLLOW")

    def test_priority_and_stop(self):
        self.pursuing()
        self.nav.handle.future.complete(NS(status=6))
        self.tick(FC.PAUSE, YIELD)
        self.waiting("blocked")
        self.tick(FC.START, YIELD)
        self.tick(FC.UPDATE)
        self.waiting("blocked")
        self.tick(FC.START, FC.REASON_RESUMED)
        self.tick(FC.PAUSE, FAKE_DEPTH)
        self.tick(FC.UPDATE)
        self.waiting("depth")
        self.tick(FC.STOP)
        self.waiting("stopped")
        self.tick(FC.START, FC.REASON_RESUMED)
        self.tick(FC.UPDATE)
        self.waiting("stopped")
        self.tick(FC.START, card="cardB")
        self.assertEqual(self.link.card, "cardB")
        self.assertEqual(self.f.state, "FOLLOW")

    def test_delayed_accepted_goal_cancel_only_old_handle(self):
        self.nav.client.deferred = True
        self.start()
        _, old, future = self.nav.client.goals[-1]
        self.tick(FC.PAUSE, YIELD)
        self.waiting("yield")
        self.nav.client.deferred = False
        self.tick(FC.START, YIELD)
        self.tick(FC.UPDATE)
        new = self.nav.handle
        future.complete(old)
        self.assertTrue(old.canceled)
        self.assertIsNot(old, new)
        self.assertIsNotNone(new)
        self.assertFalse(new.canceled)
        self.assertIs(self.nav.handle, new)

    def test_stale_transport_and_restart(self):
        self.start()
        self.node.t += 0.7
        self.tick()
        self.waiting("stale")
        self.tick(FC.UPDATE, stamp=self.node.now().nanoseconds - 650_000_000)
        self.waiting("stale")
        self.tick(FC.UPDATE)
        self.assertEqual(self.f.state, "FOLLOW")

    def test_user_pause_overrides_yield(self):
        self.start()
        self.tick(FC.PAUSE, YIELD)
        self.tick(FC.PAUSE, FC.REASON_PAUSED)
        self.tick(FC.START, YIELD)
        self.tick(FC.UPDATE)
        self.waiting("paused")
        self.tick(FC.START, FC.REASON_RESUMED)
        self.tick(FC.UPDATE)
        self.assertEqual(self.f.state, "FOLLOW")

    def test_blocked_queue_stale_resume_not_authorization(self):
        self.pursuing()
        self.nav.handle.future.complete(NS(status=6))
        self.queue(FC.START, FC.REASON_RESUMED)
        self.queue(FC.UPDATE)
        self.tick()
        self.waiting("blocked")
        self.tick(FC.UPDATE)
        self.waiting("blocked")
        self.tick(FC.START, FC.REASON_RESUMED, d=0.0)
        self.waiting("blocked")
        self.tick(FC.UPDATE)
        self.assertEqual(self.f.state, "FOLLOW")


if __name__ == "__main__":
    unittest.main()
