"""Run the same graph and action-order scenarios against 017 or this checkout."""

import argparse
import math
import os
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock

HERE = Path(__file__).resolve().parent
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--original", nargs="?", type=Path, metavar="017_ROOT",
                    const=HERE.parent / "017_fms_graph_followpath_Codex",
                    help="use 017 in the adjacent folder, or pass its checkout path")
parser.add_argument("--field", action="store_true", help="use the calculated 1 cm field graph")
args = parser.parse_args()
if args.field and args.original:
    parser.error("--field and --original are separate test configurations")
original = args.original is not None
root = (args.original or HERE).resolve()
if not (root / "Servers" / "FM" / "test_fms_017.py").is_file():
    parser.error(f"FMS checkout with the 017 test fixtures not found: {root}")
sys.path.insert(0, str(root / "Servers" / "FM"))
os.environ["FM_NAV"] = "follow"
os.environ["FM_PLANNER"] = "reserve"

from rpp_replay import replay_rpp
from test_fms_017 import Fms017IntegrationTests
from manager import FmError
from navgraph import load_testbed
from rpp_replay import OccupancyMap1cm

ACTOR = {"user": 1, "role": "admin", "user_name": "비교 시험"}
CASE = Fms017IntegrationTests()
CASE.setUpClass()
if args.field:
    map_dir = HERE / "Shared/Config/farm1cm_field"
    CASE.g, CASE.data = load_testbed(map_dir / "course_graph.json")
    CASE.occ = OccupancyMap1cm.from_map_dir(map_dir, CASE.data["map_meta"])


def request(mgr, rid=4):
    return mgr.create_task({**ACTOR, "type": "follow", "robot_id": rid, "location_id": "M_A"})


def corner_start(angle, other_at=None):
    if other_at is None:
        mgr, driver, clock = CASE._make_env((4,))
    else:
        node = CASE.g.nodes[other_at]
        mgr, driver, clock = CASE._make_env((3, 4), {3: (node.x, node.y, math.pi / 2)})
    task = request(mgr)
    motion = driver.active[4]
    robot = mgr.robots[4]
    replay = replay_rpp(motion["poses"], mgr._live_pose(robot), robot.nav_cfg, CASE.occ)
    assert replay.ok
    for pose in replay.trajectory:
        clock.advance(0.05)
        for rid in mgr.robots:
            mgr.on_battery(rid, 90)
        mgr.on_tf_pose(4, *pose, stamp_ns=int(clock() * 1e9))
        mgr.tick()
        if pose[2] < -math.radians(angle):
            break
    assert robot.cmd == motion["no"]
    return mgr, driver, clock, task, motion["poses"], pose


def advance(mgr, driver, clock, done, *, check_geometry=False):
    """Replay poses in order so Manager sees intermediate node passes and goal replacements."""
    active_no = None
    index = 0
    segments = []
    for _ in range(6000):
        if done():
            return segments
        clock.advance(0.05)
        for rid in mgr.robots:
            mgr.on_battery(rid, 90)
        current = driver.active.get(4)
        stamp = int(clock() * 1e9)
        if current is not None:
            if current["no"] != active_no:
                active_no = current["no"]
                segments.append(tuple(current["raw_nodes"]) or ("reverse escape" if current["reverse"] else "custom path",))
                robot = mgr.robots[4]
                if check_geometry:
                    field = mgr.g.map_meta["field_validation"]
                    padding = robot.nav_cfg["footprint_padding"] + field["extra_padding_m"]
                    CASE.occ.check_static_poses(current["poses"], robot.nav_cfg["footprint"], padding=padding,
                                                sample_step=field["sample_step_m"])
                result = replay_rpp(current["poses"], mgr._live_pose(robot), robot.nav_cfg, CASE.occ, reverse_mode=current["reverse"])
                assert result.ok, (current["raw_nodes"], result.reason)
                if check_geometry:
                    CASE.occ.check_static_poses(result.trajectory, robot.nav_cfg["footprint"], padding=padding,
                                                sample_step=field["sample_step_m"])
                index = 0
            mgr.on_tf_pose(4, *result.trajectory[index], stamp_ns=stamp)
            index += 1
            if index >= len(result.trajectory):
                del driver.active[4]
                mgr.nav_result(4, active_no, True, actual_pose=result.final_pose, tf_stamp_ns=stamp)
        mgr.tick()
    raise AssertionError((mgr.robots[4].state, mgr.robots[4].node))


def reservation_test():
    mgr, driver, clock, task, _, pose = corner_start(45, "M_I")
    mgr.stop_task(task["id"], ACTOR)
    driver.acknowledge_cancel(4, clock, stop_pose=pose)
    request(mgr)
    assert "M_A" in mgr.robots[4].segment
    request(mgr, 3)
    owner = mgr.tm.node_holder.get("M_A")
    assert owner == (3 if original else 4)
    assert (3 in driver.active) == original
    print(f"Stopped and recalled: M_A owner mate{owner}; mate3 goal sent = {3 in driver.active}")


def return_test():
    mgr, driver, clock, task, path, pose = corner_start(25)
    started = clock()
    mgr.stop_task(task["id"], {**ACTOR, "return_home": True})
    cancels = len(driver.cancel_requests)
    if args.original:
        assert cancels == 1
        driver.acknowledge_cancel(4, clock, stop_pose=pose)
        assert driver.active[4]["reverse"]
    else:
        assert cancels == 0
        joined = driver.active[4]["poses"]
        assert joined[:len(path) - path.index(joined[0])] == path[path.index(joined[0]):]
        assert len(joined) > len(path) - path.index(joined[0])
        assert not driver.active[4]["reverse"]
    print(f"Return during curve: cancel calls = {cancels}; early reverse = {driver.active[4]['reverse']}; next path points = {len(driver.active[4]['poses'])}")
    try:
        mgr.stop_task(task["id"], ACTOR)
    except FmError as exc:
        assert exc.code == 409
    else:
        raise AssertionError("ended task ID was accepted")
    segments = advance(mgr, driver, clock, lambda: mgr.robots[4].node == mgr.robots[4].charger and 4 not in driver.active)
    print(f"Return finished in simulated {clock() - started:.1f}s")
    print("Return action nodes =", " → ".join("/".join(segment) for segment in segments))

    if not args.original:
        mgr, driver, clock, task, _, _ = corner_start(25)
        mgr.stop_task(task["id"], {**ACTOR, "return_home": True})
        assert mgr.stop_return(4, ACTOR)["canceling"]
        driver.acknowledge_cancel(4, clock)
        assert mgr.robots[4].state == "IDLE" and 4 not in driver.active
        print("Robot-level return stop: cancel confirmed")


def blocked_extension_test():
    if args.original:
        return
    mgr, driver, clock, task, _, _ = corner_start(25, "M_I")
    old_no = driver.active[4]["no"]
    mgr.stop_task(task["id"], {**ACTOR, "return_home": True})
    assert mgr.robots[4].handoff is not None and driver.active[4]["no"] == old_no
    assert not driver.cancel_requests
    advance(mgr, driver, clock, lambda: mgr.robots[4].wait is not None)
    assert mgr.robots[4].node == "M_A" and 4 not in driver.active
    print("Blocked extension: previous reserved curve finished; waited at M_A")


def replacement_test():
    mgr, driver, clock, old, path, pose = corner_start(25)
    new = mgr.create_task({**ACTOR, "type": "follow", "robot_id": 4, "location_id": "M_I", "replace": True})
    if args.original:
        assert len(driver.cancel_requests) == 1
        driver.acknowledge_cancel(4, clock, stop_pose=pose)
    else:
        assert not driver.cancel_requests
        joined = driver.active[4]["poses"]
        prefix = path[path.index(joined[0]):]
        assert joined[:len(prefix)] == prefix and len(joined) > len(prefix)
        assert not driver.active[4]["reverse"]
    assert mgr.tasks[old["id"]].cancel_kind == "replaced"
    assert mgr.robots[4].task.id == new["id"]
    advance(mgr, driver, clock, lambda: mgr.robots[4].node == "M_I" and 4 not in driver.active)
    print(f"Replacement to M_I: cancel calls = {len(driver.cancel_requests)}; arrived = True")


def field_calls():
    passed, failures = [], {}
    for location in CASE.data["locations"]:
        if "call" not in location["uses"]:
            continue
        nid = location["id"]
        mgr, driver, clock = CASE._make_env((4,))
        robot = mgr.robots[4]
        task = mgr.create_task({**ACTOR, "type": "follow", "robot_id": 4, "location_id": nid})
        try:
            advance(mgr, driver, clock, lambda: robot.state == "REGISTERING", check_geometry=True)
            mgr.follow(task["id"], {**ACTOR, "action": "done"})
            advance(mgr, driver, clock, lambda: robot.node == robot.charger and 4 not in driver.active, check_geometry=True)
        except (AssertionError, ValueError) as exc:
            failures[nid] = {"state": robot.state, "path": list(robot.path), "error": str(exc)}
        else:
            passed.append(nid)
    print(f"Registered call and park, passed {len(passed)}: {', '.join(passed)}")
    if failures:
        raise AssertionError(failures)


def ros_callback_test():
    try:
        from action_msgs.msg import GoalStatus
        from ros_driver import RosDriver
    except ImportError:
        print("ROS callback test skipped: source Jazzy and a built farmmate_msgs workspace")
        return

    from scan_monitor import ScanPathMonitor
    monitor = ScanPathMonitor(4, [(-.15, -.055), (-.15, .055), (.055, .055), (.055, -.055)])
    monitor.track_path([(0., 0., 0.), (.2, 0., 0.)])
    driver = SimpleNamespace(m=Mock(), _refresh_tf_pose=lambda b: (b.pose, 1))
    driver.m.is_scan_waiting.return_value = False
    if not args.original:
        driver._queue_nav_result = lambda *a, **kw: RosDriver._queue_nav_result(driver, *a, **kw)
    old, new = Mock(), Mock()
    bot = SimpleNamespace(id=4, no=2, active_no=2, active_handle=new, scan_monitor=monitor,
                          pose=(0., 0., 0.), cmd_sign_flips=0, nav_goals={1: old, 2: new},
                          nav_finish=None, pending_cancel_no=None)
    canceled = Mock()
    canceled.result.return_value = SimpleNamespace(status=GoalStatus.STATUS_CANCELED, result=None)
    RosDriver._nav_finished(driver, bot, 1, canceled)
    assert (monitor.cursor is not None) != args.original
    print(f"Late old action result: new scan tracking kept = {monitor.cursor is not None}")

    if not args.original:
        bot.nav_goals[1] = old
        RosDriver._cancel(driver, bot, 2)
        old.cancel_goal_async.assert_called_once()
        new.cancel_goal_async.assert_called_once()
        RosDriver._nav_finished(driver, bot, 2, canceled)
        driver.m.nav_result.assert_not_called()
        RosDriver._nav_finished(driver, bot, 1, canceled)
        assert driver.m.nav_result.call_args.args[:3] == (4, 2, False)
        print("Stop during goal overlap: waited for both actions to terminate")

        driver.m.reset_mock()
        old.reset_mock()
        new.reset_mock()
        bot.active_no, bot.active_handle = 4, new
        bot.no, bot.nav_goals = 4, {3: None, 4: new}
        accepted = Mock()
        accepted.result.return_value = old
        RosDriver._nav_accepted(driver, bot, 3, accepted)
        old.cancel_goal_async.assert_called_once()
        driver.m.nav_accepted.assert_not_called()
        assert bot.active_no == 4 and bot.active_handle is new

        old.reset_mock()
        RosDriver._nav_accepted(driver, bot, 4, Mock(**{"result.return_value": None}))
        old.cancel_goal_async.assert_called_once()
        driver.m.nav_result.assert_not_called()
        RosDriver._nav_finished(driver, bot, 3, canceled)
        assert driver.m.nav_result.call_args.kwargs["status"] == "REJECTED"
        print("Late acceptance and rejected successor: stopped older goal before reporting rejection")


print("===", root.name, "===")
reservation_test()
return_test()
blocked_extension_test()
replacement_test()
ros_callback_test()
if args.field:
    field_calls()
