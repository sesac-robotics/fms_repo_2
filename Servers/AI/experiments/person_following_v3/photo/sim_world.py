"""Fake world for regression tests: walls, people/photo paths, LiDAR ray casting, odom, clock.
Runs main.py without ROS/camera and prints every command, terminal line and every fsm.step result.
Photo mode drives with Nav2: a fake Nav2 here drives straight to goals (ignores walls) and spins (fails if the
body would hit a wall), so photo runs test the logic, not Nav2's path planning.
Usage: python sim_world.py CODE_DIR SCENARIO
  scenarios: person_corner person_near photo_wall photo_nav trap photo_lane photo_search fuzz:N
  fms+SCENARIO: same world, run with --fms 12; a fake FM server sends the target's sighting every 0.2 s
  (START, then UPDATE NONE / UPDATE LOST), FMS_LAT=seconds of delay (default 0)
The robot body (Pinky basic: 11.8 x 15.3 cm, LiDAR at its center) is checked against walls every step:
'HIT' frames are printed at the end (the fake robot drives through walls, so this counts frames inside one)."""

import contextlib
import io
import math
import os
import random
import sys
import time as _t
import types

import numpy as np

CODE, SC = sys.argv[1], sys.argv[2]
FMS = SC.startswith("fms+")
SC = SC[4:] if FMS else SC
# ---------- fake clock

CLK = [1000.0]
_t.monotonic = lambda: CLK[0]
_t.time = lambda: CLK[0]  # status reports carry wall time
_t.sleep = lambda s: None
# ---------- world
WALLS = []
LOW = []  # low obstacles: LiDAR sees them, camera looks over them
ODOM_OFF = [None]


def seg(x1, y1, x2, y2):
    WALLS.append((x1, y1, x2, y2))


R = dict(x=0.0, y=0.0, yaw=0.0)
CMD = [0.0, 0.0]
PEOPLE = []  # functions t -> (x, y) or None, with colours
SCAN_OFF = [None]  # (t0, t1): no scan in this window
SIM_T = [0.0]

SEED = int(SC.split(":")[1]) if SC.startswith("fuzz") else 0
rnd = random.Random(SEED)
PHOTO = SC.startswith("photo") or (SEED % 2 == 1)
DELAY = [0.0]
HEIGHT = 0.091 if PHOTO else 1.7


def ray(ox, oy, a, extra):
    best = float("inf")
    dx, dy = math.cos(a), math.sin(a)
    for x1, y1, x2, y2 in WALLS + extra:
        ex, ey = x2 - x1, y2 - y1
        den = dx * ey - dy * ex
        if abs(den) < 1e-12:
            continue
        t = ((x1 - ox) * ey - (y1 - oy) * ex) / den
        u = ((x1 - ox) * dy - (y1 - oy) * dx) / den
        if t > 0 and 0 <= u <= 1:
            best = min(best, t)
    return best


def visible(px, py):
    d = math.hypot(px - R["x"], py - R["y"])
    return ray(R["x"], R["y"], math.atan2(py - R["y"], px - R["x"]), []) > d


# scenarios
if SC == "person_corner":
    seg(1.5, 0.6, 3.5, 0.6)
    seg(1.5, 0.6, 1.5, 2.5)  # table corner at (1.5,0.6)
    seg(-1, -1.2, 5, -1.2)
    seg(5, -1.2, 5, 3)

    def p1(t):
        if t < 6:
            return (2.0 + 0.1 * t, 0.0)
        if t < 12:
            return (2.6, 0.0 + 0.2 * (t - 6))  # walks left behind the table
        return (2.6, 1.3)

    PEOPLE.append((p1, (40, 120, 40), (90, 40, 20)))

    def p2(t):
        return (3.5, -0.8) if 3 < t < 40 else None  # other person, other colours

    PEOPLE.append((p2, (200, 30, 30), (30, 200, 200)))
    STEPS = 900
elif SC == "person_near":
    seg(-2, -1.5, 6, -1.5)
    seg(-2, 1.5, 6, 1.5)

    def p1(t):
        if t < 4:
            return (1.5 - 0.1 * t, 0.0)
        return (1.1 - 0.25 * (t - 4), 0.45 + 0.0 * t) if t < 10 else None

    PEOPLE.append((p1, (40, 120, 40), (90, 40, 20)))
    SCAN_OFF[0] = (20, 22)
    STEPS = 500
elif SC == "photo_wall":  # card goes forward-right next to a wall on the right
    seg(-0.5, -0.25, 2.5, -0.25)
    seg(-0.5, 0.45, 1.0, 0.45)
    seg(1.0, 0.45, 1.0, 1.5)
    seg(2.5, -0.25, 2.5, 1.5)

    def p1(t):
        if t < 5:
            return (0.5, 0.0)
        if t < 15:
            return (0.5 + 0.06 * (t - 5), -0.1)
        if t < 25:
            return (1.1 + 0.0, -0.1 + 0.08 * (t - 15))  # turns left past the corner
        return (1.4, 0.9)

    PEOPLE.append((p1, (40, 120, 40), (90, 40, 20)))
    STEPS = 700
elif SC == "trap":  # boxed in by low obstacles after the person leaves

    def p1(t):
        return (4.5, 0.0) if t < 3 else None

    PEOPLE.append((p1, (40, 120, 40), (90, 40, 20)))
    n = 24
    for k in range(n):
        a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        LOW.append((0.12 * math.cos(a0), 0.12 * math.sin(a0), 0.12 * math.cos(a1), 0.12 * math.sin(a1)))
    ODOM_OFF[0] = (40, 41)
    STEPS = 1400
elif SC == "photo_lane":  # 25 cm lane, the card turns left at its end (12-11: robot cut the corner)
    seg(-0.5, -0.125, 1.25, -0.125)
    seg(1.25, -0.125, 1.25, 0.9)  # right wall, end wall
    seg(-0.5, 0.125, 1.0, 0.125)
    seg(1.0, 0.125, 1.0, 0.9)  # left wall up to the side lane

    def p1(t):
        if t < 4:
            return (0.3, 0.0)
        if t < 14:
            return (0.3 + 0.08 * (t - 4), -0.03 * min(1, (t - 4) / 5))
        if t < 24:
            return (1.12, -0.03 + 0.07 * (t - 14))
        return (1.12, 0.67)

    PEOPLE.append((p1, (40, 120, 40), (90, 40, 20)))
    STEPS = 500
elif SC == "photo_search":  # card vanishes in a 25 cm lane, robot 3 cm off center: no room for a full turn
    seg(-0.5, -0.125, 2.0, -0.125)
    seg(-0.5, 0.125, 2.0, 0.125)
    R["y"] = -0.03

    def p1(t):
        return (0.35, -0.03) if t < 3 else None

    PEOPLE.append((p1, (40, 120, 40), (90, 40, 20)))
    STEPS = 400
elif SC == "photo_nav":
    seg(-0.5, -0.4, 3, -0.4)
    seg(-0.5, 0.4, 3, 0.4)

    def p1(t):
        return (0.6 + 0.05 * t, 0.0) if t < 8 else None

    PEOPLE.append((p1, (40, 120, 40), (90, 40, 20)))
    STEPS = 300
if SC.startswith("fuzz"):
    S = 0.25 if PHOTO else 1.0  # world scale
    for _ in range(rnd.randint(2, 7)):
        x, y = rnd.uniform(-1, 4) * S, rnd.uniform(-2, 2) * S
        a = rnd.uniform(0, 6.3)
        L = rnd.uniform(0.3, 2.5) * S
        seg(x, y, x + L * math.cos(a), y + L * math.sin(a))

    def mkpath():
        pts = [(rnd.uniform(0.4, 3.0) * S, rnd.uniform(-0.6, 0.6) * S)]
        for _ in range(6):
            pts.append((pts[-1][0] + rnd.uniform(-1.2, 1.2) * S, pts[-1][1] + rnd.uniform(-1.2, 1.2) * S))
        gaps = [(rnd.uniform(0, 40), rnd.uniform(1, 12)) for _ in range(rnd.randint(0, 3))]

        def f(t):
            if any(g0 <= t < g0 + gl for g0, gl in gaps):
                return None
            k = min(int(t / 6), 5)
            u = t / 6 - k if t < 36 else 1.0
            return (pts[k][0] + (pts[k + 1][0] - pts[k][0]) * u, pts[k][1] + (pts[k + 1][1] - pts[k][1]) * u)

        return f

    target_col = ((40, 120, 40), (90, 40, 20))
    PEOPLE.append((mkpath(),) + target_col)
    for _ in range(rnd.randint(0, 2)):
        col = target_col if rnd.random() < 0.3 else ((rnd.randint(0, 255),) * 3, (rnd.randint(0, 255), 0, 90))
        PEOPLE.append((mkpath(),) + col)
    if rnd.random() < 0.5:
        SCAN_OFF[0] = (rnd.uniform(5, 40), 0)
        SCAN_OFF[0] = (SCAN_OFF[0][0], SCAN_OFF[0][0] + rnd.uniform(0.3, 3))
    STEPS = 450


def dets_and_frame():
    img = np.full((480, 640, 3), 150, np.uint8)
    out = []
    for f, top, bot in PEOPLE:
        p = f(SIM_T[0])
        if p is None or not visible(*p):
            continue
        d = math.hypot(p[0] - R["x"], p[1] - R["y"])
        b = math.atan2(p[1] - R["y"], p[0] - R["x"]) - R["yaw"]
        b = math.atan2(math.sin(b), math.cos(b))
        if abs(b) > math.radians(26.5) or d < 0.05:
            continue
        h = HEIGHT * 634 / d / 480
        cx = 0.5 - math.tan(b) * 634 / 640
        y2 = 0.5 + 0.55 * h
        y1 = y2 - h
        w = 0.32 * h * 480 / 640
        box = [cx - w / 2, y1, cx + w / 2, y2]
        box = [min(max(v, 0.0), 1.0) for v in box]
        if box[2] - box[0] < 0.005 or box[3] - box[1] < 0.02:
            continue
        X1, Y1, X2, Y2 = int(box[0] * 640), int(box[1] * 480), int(box[2] * 640), int(box[3] * 480)
        ym = Y1 + (Y2 - Y1) // 2
        img[Y1:ym, X1:X2] = top
        img[ym:Y2, X1:X2] = bot
        out.append(dict(bbox_xyxy=box, confidence=0.8, class_id=0))
    return out, img


# ---------- body collision (LiDAR at the body center: +-5.9 cm long, +-7.7 cm wide)
HITS = []


def hit():
    c, s_ = math.cos(R["yaw"]), math.sin(R["yaw"])
    for x1, y1, x2, y2 in WALLS + LOW:
        n = max(2, int(math.hypot(x2 - x1, y2 - y1) / 0.005))
        for k in range(n + 1):
            px, py = x1 + (x2 - x1) * k / n - R["x"], y1 + (y2 - y1) * k / n - R["y"]
            if abs(c * px + s_ * py) <= 0.059 and abs(-s_ * px + c * py) <= 0.077:
                return True
    return False


# ---------- fake ROS
SUBS = {}
PUB = []
STATUS = []


class Vec:
    def __init__(s):
        s.x = s.y = s.z = 0.0


class Twist:
    def __init__(s):
        s.linear, s.angular = Vec(), Vec()


class Node:
    def get_clock(s):
        return types.SimpleNamespace(now=lambda: types.SimpleNamespace(nanoseconds=round(CLK[0] * 1e9)))

    def create_publisher(s, typ, topic, q):
        if topic.endswith("follow_status"):
            return types.SimpleNamespace(publish=lambda m: STATUS.append(m.data))

        class P:
            def publish(_, m):
                PUB.append((round(m.linear.x, 6), round(m.angular.z, 6)))
                CMD[:] = [m.linear.x, m.angular.z]

        return P()

    def create_subscription(s, typ, topic, cb, q):
        SUBS[topic] = cb

    def destroy_node(s):
        pass


def mod(name, **kw):
    m = types.ModuleType(name)
    m.__dict__.update(kw)
    sys.modules[name] = m
    return m


class Ex:
    def add_node(s, n):
        pass

    def spin(s):
        pass

    def shutdown(s):
        pass


class Auto:  # message stand-in: any attribute path can be set
    def __getattr__(s, k):
        v = Auto()
        object.__setattr__(s, k, v)
        return v


class Done:  # future that runs callbacks at once (or when resolved later)
    def __init__(s, val=None):
        s.val, s.cbs = val, []

    def add_done_callback(s, cb):
        if s.val is not None:
            cb(s)
        else:
            s.cbs.append(cb)

    def result(s):
        return s.val

    def resolve(s, val):
        s.val = val
        [cb(s) for cb in s.cbs]


NAV = {}  # the one active fake Nav2 goal


class Handle:
    accepted = True

    def __init__(s, kind, g):
        s.kind, s.g, s.res, s.turned = kind, g, Done(), 0.0

    def get_result_async(s):
        return s.res

    def cancel_goal_async(s):
        NAV.pop("h", None)


class AC:
    def __init__(s, node, typ, name):
        s.name = name

    def wait_for_server(s, timeout_sec=0):
        return True

    def send_goal_async(s, g):
        h = Handle(s.name, g)
        NAV["h"] = h
        return Done(h)


def fake_nav_cmd():
    h = NAV.get("h")
    if not h:
        return None
    if h.kind == "spin":
        d = 1 if h.g.target_yaw > 0 else -1
        y0 = R["yaw"]
        R["yaw"] += d * math.radians(10)
        blocked = hit()
        R["yaw"] = y0
        if blocked or h.turned >= abs(h.g.target_yaw):
            NAV.pop("h")
            h.res.resolve(types.SimpleNamespace(status=6 if blocked else 4))
            return (0.0, 0.0)
        h.turned += 0.35 * 0.1
        return (0.0, 0.35 * d)
    p = h.g.pose.pose.position
    dx, dy = p.x - R["x"], p.y - R["y"]
    if math.hypot(dx, dy) < 0.06:
        NAV.pop("h")
        h.res.resolve(types.SimpleNamespace(status=4))
        return (0.0, 0.0)
    e = math.atan2(math.sin(math.atan2(dy, dx) - R["yaw"]), math.cos(math.atan2(dy, dx) - R["yaw"]))
    return (0.05 if abs(e) < 0.5 else 0.0, max(-0.4, min(0.4, 2 * e)))


mod("rclpy", init=lambda **k: None, create_node=lambda n: Node(), try_shutdown=lambda: None)
mod("rclpy.signals", SignalHandlerOptions=types.SimpleNamespace(NO=0))
mod("rclpy.executors", SingleThreadedExecutor=Ex)
mod("rclpy.qos", qos_profile_sensor_data=None)
mod("rclpy.action", ActionClient=AC)
mod("geometry_msgs")
mod("geometry_msgs.msg", Twist=Twist)
mod("sensor_msgs")
mod("sensor_msgs.msg", LaserScan=object)
mod("nav_msgs")
mod("nav_msgs.msg", Odometry=object)


class NTP:
    Goal = Auto


mod("nav2_msgs")
mod("nav2_msgs.action", NavigateToPose=NTP, Spin=NTP)
mod("libcamera", Transform=lambda **k: None)
CUR = [None]


class Cam:
    def create_video_configuration(s, **k):
        return None

    def configure(s, c):
        pass

    def start(s):
        pass

    def stop(s):
        pass

    def capture_array(s):
        world_step()
        d, img = dets_and_frame()
        CUR[0] = d
        return img


def world_step():
    if True:
        dt = 0.1
        R["yaw"] += CMD[1] * dt
        R["x"] += CMD[0] * dt * math.cos(R["yaw"])
        R["y"] += CMD[0] * dt * math.sin(R["yaw"])
        SIM_T[0] += dt
        CLK[0] += dt
        if hit():
            HITS.append(round(SIM_T[0], 1))
        q = types.SimpleNamespace(x=0.0, y=0.0, z=math.sin(R["yaw"] / 2), w=math.cos(R["yaw"] / 2))
        oo = ODOM_OFF[0]
        if not (oo and oo[0] <= SIM_T[0] < oo[1]):
            SUBS["/odom"](
                types.SimpleNamespace(
                    pose=types.SimpleNamespace(
                        pose=types.SimpleNamespace(position=types.SimpleNamespace(x=R["x"], y=R["y"]), orientation=q)
                    )
                )
            )
        off = SCAN_OFF[0]
        if not (off and off[0] <= SIM_T[0] < off[1]):
            legs = []
            for f, *_ in PEOPLE:
                p = f(SIM_T[0])
                if p and not PHOTO:
                    legs.append((p[0] - 0.1, p[1], p[0] + 0.1, p[1]))
            ranges = []
            for i in range(360):
                la = -math.pi + i * 2 * math.pi / 360
                ranges.append(ray(R["x"], R["y"], R["yaw"] + la + math.pi, legs + LOW))
            SUBS["/scan"](
                types.SimpleNamespace(
                    angle_min=-math.pi, angle_increment=2 * math.pi / 360, range_min=0.05, range_max=12.0, ranges=ranges
                )
            )
        nc = fake_nav_cmd()
        if nc is not None and "/cmd_vel_nav_out" in SUBS:
            t = Twist()
            t.linear.x, t.angular.z = nc
            SUBS["/cmd_vel_nav_out"](t)


mod("picamera2", Picamera2=Cam)


class Model:
    def __init__(s, *a, **k):
        pass

    def detect(s, frame, confidence=0.25):
        if SC.startswith("fuzz") and rnd.random() < 0.03:
            CLK[0] += 0.35
        return [d for d in CUR[0] if d["confidence"] >= confidence]


mod("ncnn_adapter", DirectNCNN=Model)
# ---------- run
sys.path.insert(0, CODE)
args = ["x", "--drive", "--seconds", str(STEPS * 0.1 - 0.05)]
if (SC.startswith("fuzz") and SEED % 7 == 0) or SC == "photo_nav":
    args = ["x", "--dry-run", "--seconds", str(STEPS * 0.1 - 0.05)]  # dry run
args += os.environ.get("SIM_ARGS", "").split()  # extra options for experiments (not used by run_tests.sh)
sys.argv = args
sys.modules["run_log"] = None  # no CSV/snapshot files from tests
if FMS:  # fake FM server: the AI sees only the true target (PEOPLE[0]), every 0.2 s
    args += ["--fms", "12"]
    mod("std_msgs")
    mod("std_msgs.msg", String=lambda data="": types.SimpleNamespace(data=data))
    FC = types.SimpleNamespace(
        START=1,
        UPDATE=2,
        PAUSE=3,
        STOP=4,
        REASON_NONE=0,
        REASON_LOST=1,
        REASON_PAUSED=2,
        REASON_FOUND=3,
        REASON_RESUMED=4,
    )
    mod("farmmate_msgs")
    mod("farmmate_msgs.msg", FollowCommand=FC)
    mod(
        "rclpy.qos",
        qos_profile_sensor_data=None,
        QoSProfile=lambda **k: None,
        ReliabilityPolicy=types.SimpleNamespace(RELIABLE=1),
    )
    LAT, SRV = float(os.environ.get("FMS_LAT", "0")), dict(tick=0, started=False, last=(0.0, 0.0), q=[])

    def sight():
        f, top, bot = PEOPLE[0]
        p = f(SIM_T[0])
        if p is None or not visible(*p):
            return None
        d = math.hypot(p[0] - R["x"], p[1] - R["y"])
        b = math.atan2(p[1] - R["y"], p[0] - R["x"]) - R["yaw"]
        b = math.atan2(math.sin(b), math.cos(b))
        return None if abs(b) > math.radians(26.5) or d < 0.05 else (math.degrees(b), d)

    import fms_link

    _hold = fms_link.FmsLink.hold

    def hold(self, now):
        world_step()
        if SRV["tick"] % 2 == 0:
            st = sight()
            if st or SRV["started"]:
                SRV["last"] = st or SRV["last"]
                act = 2 if SRV["started"] else 1
                SRV["started"] = True
                SRV["q"].append((SIM_T[0] + LAT, act, 0 if st else 1, *SRV["last"], round(CLK[0] * 1e9)))
        SRV["tick"] += 1
        while SRV["q"] and SRV["q"][0][0] <= SIM_T[0] + 1e-9:
            _, act, why, th, d, stamp = SRV["q"].pop(0)
            self.on_cmd(
                types.SimpleNamespace(
                    robot_id=12,
                    action=act,
                    reason=why,
                    theta_deg=th,
                    distance_m=d,
                    person_id="fixture-card",
                    stamp=types.SimpleNamespace(sec=stamp // 10**9, nanosec=stamp % 10**9),
                )
            )
        return _hold(self, now)

    fms_link.FmsLink.hold = hold
buf, ROWS = io.StringIO(), []
import fsm  # noqa: E402 - load only after simulated ROS and camera are installed.

_step = fsm.FSM.step


def step(self, frame, dets, now, t0):  # record every frame (state, command, reason, pose, goal, boxes)
    r = _step(self, frame, dets, now, t0)
    p = self.sensors.pose
    ROWS.append(
        f"{SIM_T[0]:.1f} {self.state} {r[0]:.3f} {r[1]:.3f} {r[2]} | "
        f"{[round(v, 3) for v in p] if p else None} {self.goal and [round(v, 3) for v in self.goal]} "
        f'{[[round(v, 2) for v in d["bbox_xyxy"]] for d in dets]}'
    )
    return r


fsm.FSM.step = step
with contextlib.redirect_stdout(buf):
    import main

    main.main(sys.argv[1:] + (["--mode", "photo"] if PHOTO else []))
print(buf.getvalue())
print("PUB", PUB)
print("ROWS")
print("\n".join(ROWS))
print("FINAL", R)
print("HIT", len(HITS), HITS[:20])
if FMS:
    print("STATUS")
    print("\n".join(STATUS))
