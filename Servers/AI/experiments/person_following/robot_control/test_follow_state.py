"""Follow authority state machine against a mock motor sink. No ROS, no motor.

Run from a prepared runtime: python -B -m unittest discover -s experiments/person_following/robot_control \
-p test_follow_state.py
"""
import random
from time import monotonic_ns, time_ns
import unittest

from person_following.robot_control.controller import Decision, FollowController, Settings
from person_following.robot_control.follow_state import (FAULTS, LEGACY, OBSTACLES, PAUSE_HOLD, PAUSES, POLICIES,
                                                         TRANSIENT_FAULTS, TRANSIENT_PAUSE, Policy,
                                                         FollowAuthority, transient_pause_candidate)
from person_following.robot_control.robot_node import OperatorControl
from person_following.settings import PACKAGE, read_yaml

SAFETY = read_yaml(PACKAGE / "control.yaml")["spatial"]["vision_safety"]
TARGET = (14, 0)
GO = Decision(None, linear_x=0.05)


class MockMotorSink:
    """Records what would be published; motion is only legal while the authority is in FOLLOW."""
    def __init__(self, test):
        self.test, self.commands = test, []

    def publish(self, authority, decision):
        moving = bool(decision.linear_x or decision.angular_z)
        self.test.assertTrue(not moving or (authority.armed and authority.state == "FOLLOW"),
                             f"motion in {authority.state} armed={authority.armed}")
        self.commands.append((authority.state, decision.reason, moving))
        return moving


class Rig:
    def __init__(self, test, policy=LEGACY):
        self.authority, self.sink, self.t = FollowAuthority(policy), MockMotorSink(test), 0.
        self.frame = 0

    def start(self, proposed=GO, ready=True):
        return self.authority.arm(proposed, ready=ready, now_s=self.t, target=TARGET)

    def step(self, proposed, target=TARGET, front=2.0, dt=0.05, observation="new"):
        """observation: "new" = a distinct new camera frame each call, or an explicit identity (None = absent)."""
        self.t += dt
        if observation == "new":
            self.frame += 1
            observation = self.frame
        command = self.authority.step(proposed, now_s=self.t, target=target, front_m=front, observation=observation)
        return self.sink.publish(self.authority, command)


class LegacyPolicyTests(unittest.TestCase):
    def test_normal_start_follows(self):
        rig = Rig(self)
        self.assertTrue(rig.start())
        self.assertTrue(rig.step(GO))
        self.assertEqual(rig.authority.state, "FOLLOW")

    def test_start_is_refused_while_any_reason_stands(self):
        rig = Rig(self)
        self.assertFalse(rig.start(Decision("hold")))
        self.assertFalse(rig.start(ready=False))
        self.assertFalse(rig.step(GO))
        self.assertEqual(rig.authority.disarmed_reason, "arm_preconditions_failed")

    def test_every_stop_reason_releases_authority_as_before(self):
        for reason in sorted(FAULTS | PAUSES | OBSTACLES | {"target_lost", "bearing_invalid", "inconsistent_intent"}):
            rig = Rig(self)
            rig.start()
            self.assertFalse(rig.step(Decision(reason)))
            self.assertFalse(rig.authority.armed, reason)
            self.assertFalse(rig.step(GO), reason)            # no resume without a new start

    def test_operator_stop_and_shutdown(self):
        for reason in ("control_released", "shutdown"):
            rig = Rig(self)
            rig.start()
            rig.authority.release(reason)
            self.assertFalse(rig.step(GO))
            self.assertEqual((rig.authority.state, rig.authority.disarmed_reason), ("DISARMED", reason))

    def test_communication_failure_faults_then_waits_for_the_operator(self):
        rig = Rig(self)
        rig.start()
        self.assertFalse(rig.step(Decision("communication_unavailable")))
        self.assertEqual(rig.authority.state, "FAULT")
        self.assertFalse(rig.step(GO))
        self.assertEqual(rig.authority.state, "DISARMED")

    def test_watchdog_expiry_faults(self):
        rig = Rig(self)
        rig.start()
        self.assertFalse(rig.step(Decision("command_timeout")))
        self.assertEqual((rig.authority.state, rig.authority.disarmed_reason), ("FAULT", "command_timeout"))

    def test_camera_session_change_faults(self):
        for reason in ("unexpected_source", "session_not_running", "camera_stale_or_invalid"):
            rig = Rig(self)
            rig.start()
            self.assertFalse(rig.step(Decision(reason)))
            self.assertEqual(rig.authority.state, "FAULT", reason)

    def test_target_loss_reacquires_but_needs_a_new_start(self):
        rig = Rig(self)
        rig.start()
        self.assertFalse(rig.step(Decision("target_lost")))
        self.assertEqual(rig.authority.state, "REACQUIRING")
        self.assertFalse(rig.step(GO))                        # recovered (same logical ID): still no motion
        self.assertEqual(rig.authority.state, "DISARMED")
        self.assertTrue(rig.start())
        self.assertTrue(rig.step(GO))

    def test_another_target_or_generation_releases(self):
        for other in ((15, 0), (14, 1), (None, None)):
            rig = Rig(self)
            rig.start()
            self.assertFalse(rig.step(GO, target=other))
            self.assertEqual(rig.authority.disarmed_reason, "target_lock_mismatch")

    def test_obstacle_and_unobserved_path_stop_in_the_same_tick(self):
        for policy in (LEGACY, PAUSE_HOLD):
            for reason in ("local_obstacle_detected", "local_path_unobserved", "local_forward_hysteresis"):
                rig = Rig(self, policy)
                rig.start()
                self.assertTrue(rig.step(GO))
                self.assertFalse(rig.step(Decision(reason)))
                self.assertFalse(rig.authority.armed)
                self.assertFalse(rig.step(GO))


class PauseHoldPolicyTests(unittest.TestCase):
    def test_transient_hold_keeps_authority_at_zero_speed_then_follows(self):
        rig = Rig(self, PAUSE_HOLD)
        rig.start()
        rig.step(GO)
        for _ in range(10):
            self.assertFalse(rig.step(Decision("hold")))
            self.assertEqual((rig.authority.state, rig.authority.armed), ("HOLD", True))
        self.assertTrue(rig.step(GO))
        self.assertEqual(rig.authority.state, "FOLLOW")

    def test_a_long_pause_releases(self):
        rig = Rig(self, PAUSE_HOLD)
        rig.start()
        for _ in range(round(PAUSE_HOLD.max_pause_s / 0.05) + 2):
            rig.step(Decision("hold"))
        self.assertEqual((rig.authority.armed, rig.authority.disarmed_reason), (False, "pause_timeout"))
        self.assertFalse(rig.step(GO))

    def test_failures_during_a_hold_still_release(self):
        for reason in ("communication_unavailable", "target_lost", "command_timeout", "local_scan_stale",
                       "local_obstacle_detected", "bearing_invalid"):
            rig = Rig(self, PAUSE_HOLD)
            rig.start()
            rig.step(Decision("hold"))
            self.assertFalse(rig.step(Decision(reason)))
            self.assertFalse(rig.authority.armed, reason)
            self.assertFalse(rig.step(GO), reason)

    def test_another_target_during_a_hold_releases(self):
        rig = Rig(self, PAUSE_HOLD)
        rig.start()
        rig.step(Decision("hold"))
        self.assertFalse(rig.step(Decision("hold"), target=(15, 0)))
        self.assertEqual(rig.authority.disarmed_reason, "target_lock_mismatch")


class ObstacleAutoResumeCandidateTests(unittest.TestCase):
    """Candidate only (Mock); the robot uses LEGACY or PAUSE_HOLD, where an obstacle releases authority."""
    POLICY = Policy(name="candidate", pause_keeps_authority=True, obstacle_auto_resume=True,
                    resume_valid_ticks=5, lease_s=5.)

    def test_resume_needs_consecutive_valid_decisions_and_the_resume_distance(self):
        rig = Rig(self, self.POLICY)
        rig.start()
        self.assertFalse(rig.step(Decision("local_obstacle_detected"), front=0.8))
        self.assertEqual(rig.authority.state, "HOLD")
        for _ in range(4):
            self.assertFalse(rig.step(GO, front=1.5))
        self.assertFalse(rig.step(GO, front=1.05))           # 5th valid decision but short of 1.1 m
        self.assertFalse(rig.step(Decision("hold")))         # a pause resets the count; obstacle hold remains
        self.assertEqual(rig.authority.held_by, "local_obstacle_detected")
        for _ in range(4):
            self.assertFalse(rig.step(GO, front=1.5))
        self.assertTrue(rig.step(GO, front=1.5))

    def test_lease_expiry_and_target_change_release(self):
        rig = Rig(self, self.POLICY)
        rig.start()
        rig.step(Decision("local_path_unobserved"))
        for _ in range(200):
            rig.step(Decision("local_path_unobserved"))
        self.assertEqual((rig.authority.armed, rig.authority.disarmed_reason),
                         (False, "authorization_lease_expired"))
        rig = Rig(self, self.POLICY)
        rig.start()
        rig.step(Decision("local_obstacle_detected"))
        self.assertFalse(rig.step(GO, target=(15, 0)))
        self.assertEqual(rig.authority.disarmed_reason, "target_lock_mismatch")


class TransientPausePolicyTests(unittest.TestCase):
    """transient_pause: selectable in robot_node, never the default."""
    POLICY = TRANSIENT_PAUSE

    def test_policy_values_and_default(self):
        self.assertIs(POLICIES["transient_pause"], TRANSIENT_PAUSE)
        self.assertEqual((TRANSIENT_PAUSE.max_transient_pause_s, TRANSIENT_PAUSE.transient_resume_observations,
                          TRANSIENT_PAUSE.resume_front_m), (1.0, 3, 1.1))
        self.assertFalse(LEGACY.transient_pause or PAUSE_HOLD.transient_pause)
        self.assertIs(FollowAuthority().policy, LEGACY)

    def test_short_gap_pauses_at_zero_speed_and_resumes_after_three_new_observations(self):
        for reason in sorted(TRANSIENT_FAULTS):
            rig = Rig(self, self.POLICY)
            rig.start()
            self.assertTrue(rig.step(GO))
            for _ in range(6):                                # 0.3 s gap: speed 0 from the first tick
                self.assertFalse(rig.step(Decision(reason)), reason)
                self.assertEqual((rig.authority.state, rig.authority.armed), ("PAUSE", True))
            self.assertFalse(rig.step(GO))                    # 1st and 2nd new observation: still paused
            self.assertFalse(rig.step(GO))
            self.assertTrue(rig.step(GO), reason)             # 3rd: resumes
            self.assertEqual(rig.authority.state, "FOLLOW")

    def test_a_repeated_or_missing_observation_does_not_count(self):
        rig = Rig(self, self.POLICY)
        rig.start()
        rig.step(Decision("communication_unavailable"))
        for _ in range(8):                                    # the same frame decided again and again
            self.assertFalse(rig.step(GO, observation=41))
        self.assertFalse(rig.step(GO, observation=42))
        self.assertTrue(rig.step(GO, observation=43))         # 41, 42, 43: three distinct
        rig = Rig(self, self.POLICY)
        rig.start()
        rig.step(Decision("camera_stale_or_invalid"))
        for _ in range(30):                                   # no identity: never resumes, releases at 1 s
            self.assertFalse(rig.step(GO, observation=None))
        self.assertEqual(rig.authority.disarmed_reason, "transient_timeout")

    def test_every_counted_observation_needs_the_resume_distance(self):
        rig = Rig(self, self.POLICY)
        rig.start()
        rig.step(Decision("communication_unavailable"))
        self.assertFalse(rig.step(GO, front=1.5))
        self.assertFalse(rig.step(GO, front=1.5))
        self.assertFalse(rig.step(GO, front=1.05))            # clear of 1.0 m but short of 1.1 m: count restarts
        self.assertFalse(rig.step(GO, front=1.5))
        self.assertFalse(rig.step(GO, front=1.5))
        self.assertTrue(rig.step(GO, front=1.5))
        rig = Rig(self, self.POLICY)
        rig.start()
        rig.step(Decision("communication_unavailable"))
        rig.step(GO); rig.step(GO)
        self.assertFalse(rig.step(Decision("camera_stale_or_invalid")))   # a gap restarts the count
        self.assertFalse(rig.step(GO)); self.assertFalse(rig.step(GO))
        self.assertTrue(rig.step(GO))

    def test_a_gap_followed_by_a_bearing_pause_becomes_an_ordinary_hold(self):
        for reason in sorted(PAUSES):
            rig = Rig(self, self.POLICY)
            rig.start()
            rig.step(Decision("communication_unavailable"))
            for _ in range(3):                                # three new valid observations, target off-axis
                self.assertFalse(rig.step(Decision(reason)))
            self.assertEqual(rig.authority.state, "HOLD")     # the link has recovered: no 1 s transient window
            for _ in range(40):                               # 2 s more of bearing pause: still held
                self.assertFalse(rig.step(Decision(reason)))
            self.assertEqual((rig.authority.state, rig.authority.armed), ("HOLD", True))
            self.assertTrue(rig.step(GO), reason)             # on-axis again: follows as pause_hold does
        rig = Rig(self, self.POLICY)
        rig.start()
        rig.step(Decision("communication_unavailable"))
        for _ in range(30):                                   # the same frame only: not a recovery
            rig.step(Decision("hold"), observation=7)
        self.assertEqual(rig.authority.disarmed_reason, "transient_timeout")
        rig = Rig(self, self.POLICY)
        rig.start()
        rig.step(Decision("communication_unavailable"))
        for _ in range(30):                                   # off-axis but the path short of 1.1 m: not a recovery
            rig.step(Decision("hold"), front=1.05)
        self.assertEqual(rig.authority.disarmed_reason, "transient_timeout")
        rig = Rig(self, self.POLICY)
        rig.start()
        rig.step(Decision("communication_unavailable"))
        rig.step(Decision("hold")); rig.step(Decision("hold"))
        self.assertFalse(rig.step(Decision("hold"), target=(15, 0)))      # another target: released
        self.assertEqual(rig.authority.disarmed_reason, "target_lock_mismatch")
        rig = Rig(self, self.POLICY)
        rig.start()
        rig.step(Decision("communication_unavailable"))
        for _ in range(3):
            rig.step(Decision("hold"))
        for _ in range(round(self.POLICY.max_pause_s / 0.05) + 2):        # the ordinary pause limit still applies
            rig.step(Decision("hold"))
        self.assertEqual(rig.authority.disarmed_reason, "pause_timeout")

    def test_a_long_gap_releases_and_never_resumes_without_a_start(self):
        rig = Rig(self, self.POLICY)
        rig.start()
        for _ in range(round(self.POLICY.max_transient_pause_s / 0.05) + 2):
            rig.step(Decision("communication_unavailable"))
        self.assertEqual((rig.authority.armed, rig.authority.disarmed_reason), (False, "transient_timeout"))
        for _ in range(20):
            self.assertFalse(rig.step(GO))
        rig = Rig(self, self.POLICY)                          # gaps between single valid frames keep the window
        rig.start()
        for _ in range(15):
            rig.step(Decision("camera_stale_or_invalid"))
            rig.step(GO)
        self.assertFalse(rig.authority.armed)

    def test_disarm_classes_during_a_pause_still_release(self):
        for reason in ("target_lost", "target_unlocked", "target_lock_mismatch", "local_scan_stale",
                       "local_scan_unavailable", "local_scan_invalid", "local_tf_unavailable",
                       "odometry_stale_or_invalid", "local_obstacle_detected", "local_forward_hysteresis",
                       "local_path_unobserved", "session_not_running", "unexpected_source", "stale_lidar",
                       "bearing_invalid", "inconsistent_intent", "log_unavailable", "motor_path_not_exclusive"):
            rig = Rig(self, self.POLICY)
            rig.start()
            rig.step(Decision("communication_unavailable"))
            self.assertFalse(rig.step(Decision(reason)), reason)
            self.assertFalse(rig.authority.armed, reason)
            for _ in range(5):
                self.assertFalse(rig.step(GO), reason)

    def test_unknown_target_is_never_evidence_of_the_same_target(self):
        rig = Rig(self, self.POLICY)
        rig.start()
        for _ in range(5):                                    # a failed poll clears the observation
            self.assertFalse(rig.step(Decision("communication_unavailable"), target=(None, None)))
        self.assertTrue(rig.authority.armed)
        self.assertFalse(rig.step(GO, target=(None, None)))   # a motion decision with an unknown target releases
        self.assertFalse(rig.authority.armed)
        rig = Rig(self, self.POLICY)
        rig.start()
        rig.step(Decision("communication_unavailable"), target=(None, None))
        self.assertFalse(rig.step(Decision("camera_stale_or_invalid"), target=(15, 0)))
        self.assertEqual(rig.authority.disarmed_reason, "target_lock_mismatch")
        rig = Rig(self, self.POLICY)                          # other generation of the same track
        rig.start()
        rig.step(Decision("communication_unavailable"), target=(None, None))
        self.assertFalse(rig.step(GO, target=(TARGET[0], TARGET[1] + 1)))
        self.assertEqual(rig.authority.disarmed_reason, "target_lock_mismatch")
        rig = Rig(self, LEGACY)                               # deployed default: unchanged
        rig.start()
        self.assertFalse(rig.step(Decision("communication_unavailable"), target=(None, None)))
        self.assertFalse(rig.authority.armed)

    def test_operator_stop_is_never_followed_by_an_auto_resume(self):
        rig = Rig(self, self.POLICY)
        rig.start()
        rig.step(Decision("camera_stale_or_invalid"))
        rig.authority.release("control_released")
        for _ in range(10):
            self.assertFalse(rig.step(GO))
        self.assertEqual(rig.authority.disarmed_reason, "control_released")


class NoUnauthorizedResumeTests(unittest.TestCase):
    def test_random_sequences_never_move_after_a_release_without_a_start(self):
        reasons = [None] * 6 + sorted(FAULTS | PAUSES | OBSTACLES | {"target_lost", "inconsistent_intent"})
        rng = random.Random(7)
        for policy in (LEGACY, PAUSE_HOLD, ObstacleAutoResumeCandidateTests.POLICY,
                       TRANSIENT_PAUSE, transient_pause_candidate(2.0, 1)):
            for _ in range(200):
                rig = Rig(self, policy)
                rig.start()
                released = False
                for _ in range(60):
                    reason = rng.choice(reasons)
                    target = TARGET if rng.random() > 0.02 else (15, 0)
                    moved = rig.step(Decision(reason, linear_x=0.05 if reason is None else 0.), target=target,
                                     front=rng.choice((0.9, 1.05, 1.5)))
                    released = released or not rig.authority.armed
                    self.assertFalse(released and moved)


class OperatorSequenceTests(unittest.TestCase):
    """The robot's operator gate (unchanged) feeding the authority: an old or replayed start never arms."""

    def request(self, op, sequence, action="start", age_ms=10.):
        return dict(sequence=sequence, action=action, age_ms=age_ms, instance=op.instance, target_id=14,
                    lock_generation=0)

    def test_old_and_replayed_sequences(self):
        op, rig = OperatorControl(), Rig(self)
        self.assertEqual(op.consume(self.request(op, 0, "stop"), 0, *TARGET), ("stop", "control_released"))
        self.assertEqual(op.consume(self.request(op, 1), 0, *TARGET), ("start", None))
        rig.start()
        rig.step(Decision("target_lost"))
        self.assertEqual(op.consume(self.request(op, 1), 0, *TARGET), (None, None))      # replay: nothing
        self.assertEqual(op.consume(self.request(op, 0), 0, *TARGET),
                         ("stop", "operator_request_out_of_order"))
        self.assertFalse(rig.step(GO))
        self.assertFalse(rig.authority.armed)


class ControllerToAuthorityTests(unittest.TestCase):
    """End to end through the unchanged controller: a session or target change releases authority."""

    def observation(self, **changes):
        return dict(dict(robot_id="mate1", source_id="mate1-fusion", source_mode="mjpeg_lidar", target_locked=True,
                         track_id=14, lock_generation=0, playing=True, camera_valid=True,
                         camera_capture_ns=str(time_ns()), camera_clock_domain="unix_realtime_ns",
                         camera_observation_age_ms=20., camera_receive_age_ms=20., target_state="TRACKING",
                         target_visible=True), **changes)

    def test_changes_reach_the_authority_as_releasing_reasons(self):
        cases = {"target_lock_mismatch": dict(track_id=15), "unexpected_source": dict(source_id="other"),
                 "session_not_running": dict(playing=False), "target_lost": dict(target_visible=False)}
        for expected, change in cases.items():
            controller = FollowController(Settings(14, 0, "mate1", "mate1-fusion"), SAFETY)
            tick = monotonic_ns()
            controller.receive(self.observation(**change), tick - 1_000_000, tick)
            proposed = controller.decide(monotonic_ns(), time_ns())
            self.assertEqual(proposed.reason, expected)
            rig = Rig(self, PAUSE_HOLD)
            rig.start()
            self.assertFalse(rig.step(proposed))
            self.assertFalse(rig.authority.armed)


if __name__ == "__main__":
    unittest.main()
