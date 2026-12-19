"""fms_link without ROS: fake messages, fake fsm. Run: python3 tests/test_fms_link.py"""

import json
import sys
import time as _t
import types
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


def mod(name, **kw):
    m = types.ModuleType(name)
    m.__dict__.update(kw)
    sys.modules[name] = m


class QoS:
    def __init__(s, **k):
        pass


mod("rclpy")
mod("rclpy.qos", QoSProfile=QoS, ReliabilityPolicy=types.SimpleNamespace(RELIABLE=1))


class String:
    def __init__(s, data=""):
        s.data = data


mod("std_msgs")
mod("std_msgs.msg", String=String)
FC = types.SimpleNamespace(
    START=1, UPDATE=2, PAUSE=3, STOP=4, REASON_NONE=0, REASON_LOST=1, REASON_PAUSED=2, REASON_FOUND=3, REASON_RESUMED=4
)
mod("farmmate_msgs")
mod("farmmate_msgs.msg", FollowCommand=FC)
OUT = []


class Node:
    def create_subscription(s, typ, topic, cb, q):
        s.cb = cb

    def create_publisher(s, typ, topic, q):
        return types.SimpleNamespace(publish=lambda m: OUT.append(json.loads(m.data)))


class Fsm:
    state, tgt, resets = "WAIT", None, []
    sensors = types.SimpleNamespace(pose=(1.0, 2.0, 0.5))

    def reset(s, keep_target):
        s.resets.append(keep_target)
        s.state = "WAIT"


from fms_link import FmsLink  # noqa: E402 - load only after fake ROS messages are installed.

node, fsm = Node(), Fsm()
L = FmsLink(node, 12, fsm)


def cmd(act, reason=0, rid=12, th=0.0, d=0.0):
    node.cb(types.SimpleNamespace(robot_id=rid, action=act, reason=reason, theta_deg=th, distance_m=d))


def ok(c, msg):
    print(("ok   " if c else "FAIL ") + msg)
    return c


res = []
res.append(ok(L.hold(0.0) == "fms: idle (waiting for START)", "stands still before START"))
cmd(1, rid=11, d=1.0)
res.append(ok(L.hold(0.1) is not None and L.take() is None, "START for another robot ignored"))
cmd(1, th=10.0, d=1.2)
res.append(ok(L.hold(0.2) is None and fsm.resets[-1] is False, "START (new target) -> follow, colour forgotten"))
o = L.take()
res.append(ok(o and abs(o[0] - 0.17453) < 1e-4 and o[1] == 1.2 and L.take() is None, f"START sighting given once: {o}"))
cmd(2, th=-5.0, d=1.0)
res.append(ok(L.hold(0.4) is None and L.take()[1] == 1.0, "UPDATE NONE -> sighting"))
cmd(2, 1, th=-5.0, d=1.0)
res.append(ok(L.hold(0.6) is None and L.take() is None, "UPDATE LOST -> alive, no sighting (keep pursuing)"))
res.append(
    ok(
        L.hold(1.3).startswith("fms: no UPDATE") and fsm.resets[-1] is True,
        "no UPDATE 0.7s -> stand still, target kept",
    )
)
cmd(2, th=1.0, d=0.9)
res.append(ok(L.hold(1.4) is None and L.take() is not None, "UPDATE again -> follow"))
cmd(3, 2)
res.append(
    ok(
        L.hold(1.5) == "fms: paused (waiting for START)" and fsm.resets[-1] is True,
        "PAUSE PAUSED -> stand still, target kept",
    )
)
cmd(1, 4, d=1.0)
res.append(ok(L.hold(1.6) is None and fsm.resets[-1] is True, "START RESUMED -> same target"))
cmd(3, 1)
res.append(ok(L.hold(1.7) == "fms: lost_fm (waiting for START)", "PAUSE LOST (spec) -> stand still"))
cmd(1, 3, d=1.0)
res.append(ok(L.hold(1.8) is None and fsm.resets[-1] is True, "START FOUND -> same target"))
cmd(4)
res.append(
    ok(
        L.hold(1.9) == "fms: stopped (waiting for START)" and fsm.resets[-1] is False,
        "STOP -> stopped, target forgotten",
    )
)
fsm.state, fsm.tgt = "FOLLOW", (0.1, 1.234)
L.send("approach h=0.30")
L.send("approach h=0.31")
L.send("arrived h=0.48")
res.append(
    ok(
        len(OUT) == 2 and OUT[0]["state"] == "FOLLOW" and OUT[0]["distance_m"] == 1.23 and OUT[0]["wait"] is None,
        f"status sent on change only: {OUT[0]}",
    )
)
L.mode = "follow"
fsm.state = "WAIT"
L.send("search done (360deg), not found -> wait")
L.send("")
res.append(
    ok(
        OUT[-1]["wait"] == "lost" and len(OUT) == 4 and OUT[-2]["wait"] == "lost",
        f'our search failed -> wait=lost: {OUT[-1]["wait"]}',
    )
)
# Orchestrator launches after FM START; the next UPDATE supplies the first observation.

fsm2 = Fsm()
fsm2.a = types.SimpleNamespace(fms_start="card7")
node2 = Node()
L2 = FmsLink(node2, 12, fsm2)
t0 = _t.monotonic()
res.append(ok(L2.mode == "stale" and L2.take() is None, "--fms-start: begins as started, no sighting yet"))
node2.cb(types.SimpleNamespace(robot_id=12, action=2, reason=0, theta_deg=5.0, distance_m=0.8))
res.append(ok(L2.hold(t0 + 0.1) is None and L2.take()[1] == 0.8, "--fms-start: first UPDATE (no START) -> follow"))
fsm3 = Fsm()
fsm3.a = types.SimpleNamespace()
res.append(ok(FmsLink(Node(), 12, fsm3).mode == "idle", "without --fms-start: idle, waits for START as before"))
sys.exit(0 if all(res) else 1)
