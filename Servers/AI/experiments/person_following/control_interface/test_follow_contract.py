"""Robot follow-status contract (PF-17) and operator re-authorization, without camera or inference.

Run from a prepared runtime: python -B -m unittest discover -s experiments/person_following/control_interface -p test_follow_contract.py
Set FOLLOW_ROBOT_NODE to a copy of the deployed robot_control/robot_node.py to also exercise the
controller's OperatorControl against this API (skipped otherwise).
"""
import ast
import json
import os
from math import isfinite
from pathlib import Path
import secrets
from threading import Event, Thread
from time import monotonic
from types import SimpleNamespace
import unittest

from fastapi.testclient import TestClient

from person_following import api

# Verbatim X-Follow-Status captured from the deployed robot_node (2026-12-05). The deployed API
# answered 400 to 80/80 such requests because it did not know operator_sequence.
CAPTURED = ('{"instance":"e1Nea2FjxeHLkR7K81VtZNjv","sequence":0,"operator_sequence":0,"armed":false,'
            '"ready":false,"reason":"communication_unavailable","target_id":0,"lock_generation":0}')


def status(**changes):
    value = dict(instance="robotInstanceA", sequence=0, operator_sequence=0, armed=False, ready=True,
                 reason=None, target_id=7, lock_generation=0)
    value.update(changes)
    return {k: v for k, v in value.items() if v is not ...}


class FakeSession:
    def __init__(self):
        self.source = {"mode": "mjpeg_lidar", "id": "mate1-fusion"}
        self.robot_id = "mate1"
        self.stopped = False
        self.observation = dict(robot_id="mate1", source_id="mate1-fusion", source_mode="mjpeg_lidar",
                                lock_generation=0, playing=True, track_id=7, target_locked=True,
                                target_visible=True, target_state="TRACKING", following_intent="FORWARD")

    def snapshot(self, *, raw=False, follow_input=False):
        return dict(self.observation)


class ContractBase(unittest.TestCase):
    def setUp(self):
        self.client = TestClient(api.app, base_url="http://127.0.0.1")
        self.key = "contract-" + secrets.token_hex(4)
        self.session = FakeSession()
        with api.service.lock:
            api.service.sessions[self.key] = self.session

    def tearDown(self):
        with api.service.lock:
            api.service.sessions.pop(self.key, None)
            api.service.follow_controls.pop(self.key, None)

    def poll(self, report=None):
        headers = {}
        if report is not None:
            headers["X-Follow-Status"] = report if isinstance(report, str) else json.dumps(report, separators=(",", ":"))
        return self.client.get(f"/api/sessions/{self.key}/follow-input", headers=headers)

    def act(self, action, expected=None):
        return self.client.post(f"/api/sessions/{self.key}/following", json=dict(action=action, expected_sequence=expected),
                                headers={"X-Follow-Token": api.token})

    def state(self):
        return api.service.follow_controls[self.key]


class StatusSchemaTests(ContractBase):
    def test_captured_robot_status_is_accepted_80_of_80(self):
        codes = [self.poll(CAPTURED).status_code for _ in range(80)]
        self.assertEqual(codes, [200] * 80)
        robot = self.state()["robot"]
        self.assertEqual((robot["sequence"], robot["operator_sequence"]), (0, 0))

    def test_legacy_status_without_operator_sequence_is_normalized(self):
        self.assertEqual(self.poll(status(operator_sequence=...)).status_code, 200)
        self.assertEqual(self.state()["robot"]["operator_sequence"], 0)

    def test_missing_required_fields_are_rejected(self):
        for field in ("instance", "sequence", "armed", "ready", "target_id", "lock_generation"):
            with self.subTest(field=field):
                self.assertEqual(self.poll(status(**{field: ...})).status_code, 400)

    def test_wrong_types_are_rejected(self):
        for change in (dict(operator_sequence="0"), dict(sequence=0.0, operator_sequence=0.0), dict(sequence=True),
                       dict(armed="false"), dict(ready=1), dict(target_id=True), dict(lock_generation="0"),
                       dict(operator_sequence=-1, sequence=-1), dict(instance="bad instance")):
            with self.subTest(change=change):
                self.assertEqual(self.poll(status(**change)).status_code, 400)

    def test_inconsistent_sequence_names_are_rejected(self):
        self.assertEqual(self.poll(status(sequence=0, operator_sequence=1)).status_code, 400)

    def test_unknown_fields_and_oversized_status_stay_rejected(self):
        self.assertEqual(self.poll(dict(status(), operator_seq=0)).status_code, 400)
        self.assertEqual(self.poll(dict(status(), reason="x" * 1100)).status_code, 400)
        self.assertNotIn("robot", api.service.follow_controls.get(self.key, {}))

    def test_acknowledging_an_unissued_request_is_rejected(self):
        self.assertEqual(self.poll(status(sequence=3, operator_sequence=3)).status_code, 409)

    def test_observation_carries_operator_control(self):
        body = self.poll(status()).json()
        control = body["operator_control"]
        self.assertEqual((control["sequence"], control["action"]), (0, "stop"))
        self.assertGreaterEqual(control["age_ms"], 0)


class ReauthorizationTests(ContractBase):
    def ready_robot(self, **changes):
        self.assertEqual(self.poll(status(**changes)).status_code, 200)

    def test_start_requires_current_sequence_fresh_ready_unarmed_robot(self):
        self.assertEqual(self.act("start", 0).status_code, 409)  # no robot report yet
        self.ready_robot(ready=False)
        self.assertEqual(self.act("start", 0).status_code, 409)
        self.ready_robot(armed=True)
        self.assertEqual(self.act("start", 0).status_code, 409)
        self.ready_robot()
        self.state()["reported_at"] -= 1.0  # status older than 0.5 s
        self.assertEqual(self.act("start", 0).status_code, 409)
        self.assertFalse(self.client.get(f"/api/sessions/{self.key}/following").json()["connected"])
        self.ready_robot()
        response = self.act("start", 0)
        self.assertEqual(response.status_code, 200)
        self.assertEqual((self.state()["sequence"], self.state()["action"]), (1, "start"))
        self.assertEqual((self.state()["target_id"], self.state()["lock_generation"]), (7, 0))
        self.assertFalse(response.json()["acknowledged"])

    def test_stale_expected_sequence_is_rejected(self):
        self.ready_robot()
        self.assertEqual(self.act("start", 0).status_code, 200)
        self.ready_robot(sequence=1, operator_sequence=1)
        self.assertEqual(self.act("stop").status_code, 200)            # sequence 2
        self.ready_robot(sequence=2, operator_sequence=2)
        self.assertEqual(self.act("start", 0).status_code, 409)        # replay of an old UI request
        self.assertEqual(self.act("start", 1).status_code, 409)

    def test_reauthorization_waits_for_the_robot_to_consume_the_stop(self):
        self.ready_robot()
        self.assertEqual(self.act("start", 0).status_code, 200)        # sequence 1
        self.ready_robot(sequence=1, operator_sequence=1)
        self.assertTrue(self.client.get(f"/api/sessions/{self.key}/following").json()["acknowledged"])
        self.assertEqual(self.act("stop").status_code, 200)            # sequence 2
        self.assertEqual(self.act("start", 2).status_code, 409)        # robot still reports 1
        self.ready_robot(sequence=2, operator_sequence=2)
        self.assertEqual(self.act("start", 2).status_code, 200)        # sequence 3
        self.assertEqual(self.state()["sequence"], 3)

    def test_lock_generation_and_target_must_match_the_robot(self):
        self.ready_robot(lock_generation=0)
        self.session.observation["lock_generation"] = 1                # target reset after robot start
        self.assertEqual(self.act("start", 0).status_code, 409)
        self.session.observation.update(lock_generation=0, track_id=13)  # Re-ID recovered on a new track (PF-14)
        self.assertEqual(self.act("start", 0).status_code, 409)
        self.session.observation.update(track_id=7, target_state="LOST", target_visible=False)
        self.assertEqual(self.act("start", 0).status_code, 409)

    def test_new_controller_instance_forces_stop(self):
        self.ready_robot()
        self.assertEqual(self.act("start", 0).status_code, 200)        # sequence 1
        self.ready_robot(sequence=1, operator_sequence=1)
        self.ready_robot(instance="robotInstanceB", sequence=0, operator_sequence=0)
        self.assertEqual((self.state()["sequence"], self.state()["action"]), (2, "stop"))


class BlockingReset:
    """Session stand-in whose reset_target blocks, as Session.reset_target waits on pipeline_lock."""
    def __init__(self, inner):
        self.inner, self.source, self.robot_id, self.stopped = inner, inner.source, inner.robot_id, False
        self.entered, self.release = Event(), Event()

    def snapshot(self, **kw):
        return self.inner.snapshot(**kw)

    def reset_target(self):
        self.entered.set()
        self.release.wait(5)
        self.inner.observation.update(lock_generation=self.inner.observation["lock_generation"] + 1,
                                      track_id=None, target_locked=False, target_visible=False,
                                      target_state="UNINITIALIZED")

    def command(self, action, index=None):
        self.entered.set()
        self.release.wait(5)


class TargetResetBarrier(ContractBase):
    """PF-19: a target reset (or pause) revokes control first and refuses start until it ends."""
    def setUp(self):
        super().setUp()
        self.blocking = BlockingReset(self.session)
        with api.service.lock:
            api.service.sessions[self.key] = self.blocking

    def begin(self, path="/target/reset", body=None):
        thread = Thread(target=lambda: self.client.post(f"/api/sessions/{self.key}{path}", json=body,
                                                        headers={"X-Follow-Token": api.token}))
        thread.start()
        self.assertTrue(self.blocking.entered.wait(5))
        return thread

    def finish(self, thread):
        self.blocking.release.set()
        thread.join(5)

    def test_start_is_refused_for_the_whole_reset_even_after_the_robot_acknowledges_the_stop(self):
        self.poll(status())
        reset = self.begin()
        sequence = self.state()["sequence"]                            # stop issued before the reset work
        self.assertEqual((sequence, self.state()["action"]), (1, "stop"))
        self.poll(status(sequence=1, operator_sequence=1))             # robot consumed and acknowledged it
        self.assertEqual(self.act("start", sequence).status_code, 409)
        self.assertEqual(self.act("stop").status_code, 200)            # stop is never blocked
        self.finish(reset)
        self.assertEqual(self.state()["barriers"], 0)
        self.assertEqual(self.state()["action"], "stop")              # the refused start left nothing behind

    def test_after_reset_only_a_new_lock_and_explicit_start_authorize(self):
        self.poll(status())
        self.finish(self.begin())
        self.poll(status(sequence=1, operator_sequence=1))
        self.assertEqual(self.act("start", 1).status_code, 409)        # target unlocked after reset
        self.session.observation.update(track_id=9, target_locked=True, target_visible=True,
                                        target_state="TRACKING")      # operator locks the new target (gen 1)
        self.assertEqual(self.act("start", 1).status_code, 409)        # robot still bound to generation 0
        self.poll(status(sequence=1, operator_sequence=1, target_id=9, lock_generation=1))
        self.assertEqual(self.act("start", 1).status_code, 200)
        self.assertEqual((self.state()["target_id"], self.state()["lock_generation"]), (9, 1))

    def test_observation_taken_before_a_reset_cannot_authorize_after_it(self):
        self.poll(status())
        key, blocking = self.key, self.blocking

        class ResetDuringSnapshot:
            source, robot_id, stopped = blocking.source, blocking.robot_id, False
            def snapshot(self, **kw):
                observation = blocking.snapshot(**kw)                 # old target, generation 0
                with api.follow_barrier(key, self):                    # a whole reset happens meanwhile
                    pass
                with api.service.lock:                                 # the robot acknowledges the stop
                    api.service.follow_controls[key].update(robot=status(sequence=1, operator_sequence=1),
                                                            reported_at=monotonic())
                return observation
        with api.service.lock:
            api.service.sessions[key] = ResetDuringSnapshot()
        self.assertEqual(self.act("start", 1).status_code, 409)
        self.assertEqual(self.state()["action"], "stop")

    def test_pause_uses_the_same_barrier(self):
        self.poll(status())
        pause = self.begin("/command", dict(action="pause"))
        self.poll(status(sequence=1, operator_sequence=1))
        self.assertEqual(self.act("start", 1).status_code, 409)
        self.finish(pause)
        self.assertEqual(self.state()["barriers"], 0)

    def test_failed_reset_releases_the_barrier(self):
        def failing():
            raise ValueError("Live target reset requires an open camera session.")
        self.blocking.reset_target = failing
        self.poll(status())
        response = self.client.post(f"/api/sessions/{self.key}/target/reset", headers={"X-Follow-Token": api.token})
        self.assertEqual(response.status_code, 409)
        self.assertEqual((self.state()["barriers"], self.state()["action"]), (0, "stop"))


class SessionRemovalRace(ContractBase):
    """PF-20: a request that loses the race with session removal must not re-create a control record."""
    def removing(self):
        key, inner = self.key, self.session

        class Removing:
            source, robot_id, stopped = inner.source, inner.robot_id, False
            def snapshot(self, **kw):
                with api.service.lock:
                    api.service.sessions.pop(key, None)
                    api.service.follow_controls.pop(key, None)
                return inner.snapshot(**kw)
        with api.service.lock:
            api.service.sessions[key] = Removing()

    def test_robot_poll(self):
        self.removing()
        self.assertEqual(self.poll(status()).status_code, 404)
        self.assertNotIn(self.key, api.service.follow_controls)

    def test_operator_action(self):
        self.removing()
        self.assertEqual(self.act("stop").status_code, 404)
        self.assertNotIn(self.key, api.service.follow_controls)


def robot_operator_control():
    path = os.environ.get("FOLLOW_ROBOT_NODE")
    if not path or not Path(path).is_file():
        return None
    tree = ast.parse(Path(path).read_text(encoding="utf-8"))
    node = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "OperatorControl")
    scope = dict(secrets=secrets, isfinite=isfinite)
    exec(compile(ast.Module(body=[node], type_ignores=[]), path, "exec"), scope)
    return scope["OperatorControl"]


@unittest.skipIf(robot_operator_control() is None, "FOLLOW_ROBOT_NODE (deployed robot_node.py copy) not provided")
class RobotOperatorControlInterop(ContractBase):
    TRACK, GEN = 7, 0

    def setUp(self):
        super().setUp()
        self.robot = robot_operator_control()()
        self.report = None

    def robot_poll(self, request_age_ns=1_000_000, ready=True, armed=False):
        response = self.poll(self.report)
        self.assertEqual(response.status_code, 200, response.text)
        action, reason = self.robot.consume(response.json()["operator_control"], request_age_ns, self.TRACK, self.GEN)
        # robot_node reports the same value under both names after each update
        self.report = dict(instance=self.robot.instance, sequence=self.robot.sequence,
                           operator_sequence=self.robot.sequence, armed=armed or action == "start",
                           ready=ready, reason=reason, target_id=self.TRACK, lock_generation=self.GEN)
        return action, reason

    def test_full_operator_cycle(self):
        self.assertEqual(self.robot_poll(), ("stop", "control_released"))          # first request: sync only
        self.robot_poll()                                                          # first report reaches the API
        self.assertEqual(self.act("start", 0).status_code, 200)
        self.assertEqual(self.robot_poll(), ("start", None))                       # explicit start consumed once
        self.assertEqual(self.robot_poll(armed=True), (None, None))                # not consumed twice
        self.assertTrue(self.client.get(f"/api/sessions/{self.key}/following").json()["acknowledged"])
        self.assertEqual(self.act("stop").status_code, 200)
        self.assertEqual(self.robot_poll(), ("stop", "control_released"))
        self.robot_poll()
        self.assertEqual(self.act("start", 2).status_code, 200)                     # re-authorization
        self.assertEqual(self.robot_poll(), ("start", None))

    def test_expired_start_is_refused_by_the_robot(self):
        self.robot_poll(); self.robot_poll()
        self.assertEqual(self.act("start", 0).status_code, 200)
        self.assertEqual(self.robot_poll(request_age_ns=400_000_000), ("stop", "operator_start_expired"))

    def test_start_is_not_inherited_by_a_new_controller(self):
        self.robot_poll(); self.robot_poll()
        self.assertEqual(self.act("start", 0).status_code, 200)
        self.robot = robot_operator_control()()                                    # controller restarted
        self.report = None
        self.assertEqual(self.robot_poll(), ("stop", "operator_start_not_inherited"))
        self.robot_poll()                                                          # new instance reported: API issues stop
        self.assertEqual(self.state()["action"], "stop")

    def test_start_for_another_target_or_generation_is_refused(self):
        self.robot_poll(); self.robot_poll()
        self.assertEqual(self.act("start", 0).status_code, 200)
        self.TRACK = 13                                                            # PF-14: robot bound to the old ID
        self.assertEqual(self.robot_poll(), ("stop", "operator_start_target_or_instance_mismatch"))

    def test_qa_d1_reset_window_never_arms_the_robot(self):
        # QA D1 (PF-19): before the fix, start was accepted here and consume() returned "start".
        blocking = BlockingReset(self.session)
        with api.service.lock:
            api.service.sessions[self.key] = blocking
        self.robot_poll(); self.robot_poll()
        reset = Thread(target=lambda: self.client.post(f"/api/sessions/{self.key}/target/reset",
                                                       headers={"X-Follow-Token": api.token}))
        reset.start()
        self.assertTrue(blocking.entered.wait(5))
        self.assertEqual(self.robot_poll(), ("stop", "control_released"))         # robot consumes the stop
        self.robot_poll()                                                          # and acknowledges it
        self.assertEqual(self.act("start", self.state()["sequence"]).status_code, 409)
        self.assertEqual(self.robot_poll(), ("stop", "control_released"))
        blocking.release.set(); reset.join(5)
        self.assertNotEqual(self.robot_poll()[0], "start")


if __name__ == "__main__":
    unittest.main()
