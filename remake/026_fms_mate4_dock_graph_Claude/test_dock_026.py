"""026 도킹 흐름 시험: 그래프로 칸 앞까지 → 로봇 dock.py 로 칸 도킹 → 상하차 → 칸에서 나와 다음 칸 → 충전소 후진 주차 → 충전 V 도킹.

로봇 쪽 도킹은 흉내만 낸다 (dock_link 약속은 아래 dock_link_test 에서 도킹 노드 상태 문자열로 따로 확인).
    python3 test_dock_026.py
"""

import math
import os
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "Servers" / "FM"))
os.environ["FM_NAV"] = "follow"
os.environ["FM_PLANNER"] = "reserve"

from dock_link import DockJob  # noqa: E402
from navgraph import load_testbed  # noqa: E402
from rpp_replay import OccupancyMap1cm, replay_rpp  # noqa: E402
from test_fms_017 import Fms017IntegrationTests, MockFollowDriver  # noqa: E402

ACTOR = {"user": 1, "role": "admin", "user_name": "도킹 시험"}
MAP_DIR = HERE / "Shared/Config/farm1cm_field"
BAYS = {}
for line in (HERE / "mate4/feat/dock/bays_024.yaml").read_text().splitlines():
    if line.strip()[:1].isdigit():
        name = line.split(":")[0].strip()
        BAYS[name] = float(line.split("open_yaw:")[1].split("}")[0])


class DockDriver(MockFollowDriver):
    def __init__(self, *a):
        super().__init__(*a)
        self.docks = []

    def dock(self, rid, no, direction, slot, out_heading_deg=None):
        self.docks.append({"no": no, "direction": direction, "slot": slot, "heading": out_heading_deg})
        self.m.dock_accepted(rid, no)

    def charger_dock(self, rid, no):
        self.docks.append({"no": no, "direction": "CHARGE", "slot": None, "heading": None})


def env():
    case = Fms017IntegrationTests()
    case.setUpClass()
    case.g, case.data = load_testbed(MAP_DIR / "course_graph.json")
    case.occ = OccupancyMap1cm.from_map_dir(MAP_DIR, case.data["map_meta"])
    import test_fms_017
    old = test_fms_017.MockFollowDriver
    test_fms_017.MockFollowDriver = DockDriver
    try:
        mgr, drv, clock = case._make_env((4,))
    finally:
        test_fms_017.MockFollowDriver = old
    return case, mgr, drv, clock


def run_until(case, mgr, drv, clock, done, limit=8000):
    """FollowPath 는 RPP 재생으로 끝까지 보내고, 도킹 명령이 오면 멈춰서 시험에 넘긴다."""
    active_no, traj, index = None, [], 0
    robot = mgr.robots[4]
    for _ in range(limit):
        if done():
            return
        clock.advance(0.05)
        mgr.on_battery(4, 90)
        cur = drv.active.get(4)
        stamp = int(clock() * 1e9)
        if cur is not None:
            if cur["no"] != active_no:
                active_no = cur["no"]
                field = mgr.g.map_meta["field_validation"]
                pad = robot.nav_cfg["footprint_padding"] + field["extra_padding_m"]
                case.occ.check_static_poses(cur["poses"], robot.nav_cfg["footprint"], padding=pad,
                                            sample_step=field["sample_step_m"])
                rep = replay_rpp(cur["poses"], mgr._live_pose(robot), robot.nav_cfg, case.occ, reverse_mode=cur["reverse"])
                assert rep.ok, (cur["raw_nodes"], rep.reason)
                traj, index = rep.trajectory, 0
            mgr.on_tf_pose(4, *traj[index], stamp_ns=stamp)
            index += 1
            if index >= len(traj):
                del drv.active[4]
                mgr.nav_result(4, active_no, True, actual_pose=traj[-1], tf_stamp_ns=stamp)
        mgr.tick()
    raise AssertionError((robot.state, robot.node, list(robot.path)))


def finish_dock(mgr, clock, d, pose, ok=True, msg=""):
    clock.advance(10)
    mgr.on_tf_pose(4, *pose, stamp_ns=int(clock() * 1e9))
    mgr.dock_result(4, d["no"], ok, msg)
    mgr.tick()


def bay_pose(g, slot):
    n = g.nodes[slot]
    return (n.x, n.y, BAYS[slot])


def flow_test():
    case, mgr, drv, clock = env()
    g, robot = mgr.g, mgr.robots[4]
    route = [("1-1", "load"), ("4-4", "unload"), ("2-3", "unload")]
    task = mgr.create_task({**ACTOR, "type": "load", "robot_id": 4,
                            "stops": [{"location_id": s, "kind": k} for s, k in route]})
    approach = {"1-1": "B_1", "4-4": "A_3", "2-3": "B_3"}
    prev_slot = None
    for slot, _ in route:
        run_until(case, mgr, drv, clock, lambda: drv.docks and drv.docks[-1]["direction"] == "IN")
        d = drv.docks[-1]
        assert d["slot"] == slot and robot.node == approach[slot] and robot.state == "DOCKING", (d, robot.node, robot.state)
        before = mgr._live_pose(robot)
        aisle = math.degrees(before[2])
        finish_dock(mgr, clock, d, bay_pose(g, slot))
        assert robot.state == "LOAD_WAIT" and robot.node == slot, (robot.state, robot.node)
        print(f"{slot}: {prev_slot or '충전소'} → {approach[slot]} 그래프 주행, 칸 앞 방향 {aisle:.0f}°, 칸 도킹 → 상하차 대기")
        mgr.stop_done(task["id"], {**ACTOR, "robot_no": 4})
        out = drv.docks[-1]
        assert out["direction"] == "OUT" and out["slot"] == slot, out
        a = g.nodes[approach[slot]]
        nxt = robot.path[2] if len(robot.path) > 2 else None
        want = round(math.degrees(g.edge_heading(approach[slot], nxt)), 1) if nxt else None
        assert out["heading"] == want, (out, want)
        finish_dock(mgr, clock, out, (a.x, a.y, math.radians(out["heading"] if out["heading"] is not None else 0)))
        print(f"   칸에서 나오기 '{slot}@out:{out['heading']:.0f}' → {approach[slot]} 에서 {nxt} 쪽으로 계속")
        prev_slot = slot
    run_until(case, mgr, drv, clock, lambda: drv.docks[-1]["direction"] == "CHARGE")
    assert robot.state == "DOCKING" and robot.node == robot.charger, (robot.state, robot.node)
    finish_dock(mgr, clock, drv.docks[-1], mgr._live_pose(robot))
    status = mgr.tasks[task["id"]].status
    # 배터리 90% 라 충전 중 → 바로 대기로 넘어간다
    assert robot.state in ("CHARGING", "IDLE") and robot.docking is None and status == "COMPLETED", (robot.state, status)
    print("복귀: 후진 주차 → 충전 V 도킹 → 충전 중, 작업 완료")


def charger_dock_fail_test():
    case, mgr, drv, clock = env()
    robot = mgr.robots[4]
    task = mgr.create_task({**ACTOR, "type": "follow", "robot_id": 4, "location_id": "M_A"})
    run_until(case, mgr, drv, clock, lambda: robot.state == "REGISTERING")
    mgr.follow(task["id"], {**ACTOR, "action": "done"})
    run_until(case, mgr, drv, clock, lambda: drv.docks and drv.docks[-1]["direction"] == "CHARGE")
    finish_dock(mgr, clock, drv.docks[-1], mgr._live_pose(robot), ok=False, msg="V 못 찾음")
    alerts = [e for e in mgr._events if e["kind"] == "ALERT" and "충전 V" in e["text"]]
    assert robot.state in ("CHARGING", "IDLE") and robot.docking is None and alerts, (robot.state, alerts)
    print(f"충전 V 도킹 실패: 주차 자리에서 충전 상태로 두고 알림 '{alerts[-1]['text']}'")


def stop_during_dock_test():
    case, mgr, drv, clock = env()
    robot = mgr.robots[4]
    task = mgr.create_task({**ACTOR, "type": "load", "robot_id": 4, "stops": [{"location_id": "3-2", "kind": "load"}]})
    run_until(case, mgr, drv, clock, lambda: drv.docks and drv.docks[-1]["direction"] == "IN")
    no = drv.docks[-1]["no"]
    mgr.stop_task(task["id"], {**ACTOR})
    assert drv.cancel_requests and drv.cancel_requests[-1] == (4, no), drv.cancel_requests
    mgr.dock_result(4, no, True)            # 늦게 온 완료는 무시되어야 함
    assert robot.state != "LOAD_WAIT"
    mgr.nav_result(4, no, False, status="CANCELED")
    mgr.tick()
    print(f"도킹 중 정지: 취소 전달, 늦은 완료 무시, 정지 후 상태 {robot.state} · 노드 {robot.node}")


def retry_alert_test():
    """칸 도킹 실패: 2번까지는 알림 없이 다시, 3번째에 실패 알림, 그 뒤 성공하면 '다시 시도해 성공' 알림."""
    case, mgr, drv, clock = env()
    robot = mgr.robots[4]
    mgr.create_task({**ACTOR, "type": "load", "robot_id": 4, "stops": [{"location_id": "3-2", "kind": "load"}]})
    run_until(case, mgr, drv, clock, lambda: drv.docks and drv.docks[-1]["direction"] == "IN")

    def alerts():
        return [e["text"] for e in mgr._events if e["kind"] == "ALERT"]
    for n in range(3):
        d = drv.docks[-1]
        mgr.dock_result(4, d["no"], False, "회전 공간 부족")
        quiet = not alerts()
        assert quiet == (n < 2), (n, alerts())
        run_until(case, mgr, drv, clock, lambda: drv.docks[-1]["no"] != d["no"])
    assert alerts() == ["로봇 4번 도킹 실패 · 다시 시도"], alerts()
    finish_dock(mgr, clock, drv.docks[-1], bay_pose(mgr.g, "3-2"))
    assert robot.state == "LOAD_WAIT" and alerts()[-1] == "로봇 4번 도킹 다시 시도해 성공", alerts()
    retries = [e["text"] for e in mgr._events if e["data"].get("reason") == "dock_retry"]
    print(f"칸 도킹 실패 알림: 조용히 {len(retries)}번 다시 → 실패 알림 → 성공 알림 {alerts()}")


def undock_heading_test():
    """12-15 현장 1-4: 나오기 DONE 인데 로봇이 칸 바깥(북)을 본 채 → 관제가 출발 못 하고 반복. 나오기를 다시 시켜야 한다."""
    case, mgr, drv, clock = env()
    robot = mgr.robots[4]
    mgr.create_task({**ACTOR, "type": "load", "robot_id": 4,
                     "stops": [{"location_id": "1-4", "kind": "load"}, {"location_id": "3-3", "kind": "unload"}]})
    run_until(case, mgr, drv, clock, lambda: drv.docks and drv.docks[-1]["direction"] == "IN")
    finish_dock(mgr, clock, drv.docks[-1], bay_pose(mgr.g, "1-4"))
    task = next(iter(mgr.tasks.values()))
    mgr.stop_done(task.id, {**ACTOR, "robot_no": 4})
    run_until(case, mgr, drv, clock, lambda: drv.docks[-1]["direction"] == "OUT")
    first = drv.docks[-1]
    finish_dock(mgr, clock, first, (0.934, -1.523, math.radians(84.5)))          # 현장 값: 돌지 않음
    run_until(case, mgr, drv, clock, lambda: drv.docks[-1]["no"] != first["no"])
    again = drv.docks[-1]
    assert again["direction"] == "OUT" and again["slot"] == "1-4", again
    assert not any(e["kind"] == "ALERT" for e in mgr._events), [e["text"] for e in mgr._events]
    finish_dock(mgr, clock, again, (0.934, -1.45, 0.0))                           # 통로 방향(동)으로 섬
    run_until(case, mgr, drv, clock, lambda: robot.node in ("B_E", "I_E") or (drv.docks[-1]["slot"] == "3-3"))
    print("칸 나오기 방향 검사: 북쪽을 본 채 DONE → 나오기 다시 → 동쪽으로 서자 B_E 로 출발")


def dock_link_test():
    """도킹 노드 상태 문자열 순서대로 DockJob 이 보내는 값을 확인."""
    j = DockJob(topic="dock", bay="1-1", started=0.0)
    s = j.tick(0.0, "IDLE req=4 run=9 bay=- |", 0.1)
    assert s.enable is False and s.bay == "1-1"
    s = j.tick(0.1, "IDLE req=4 run=9 bay=- |", 0.1)
    assert s.enable is None and s.bay == "1-1"
    s = j.tick(0.2, "IDLE req=4 run=9 bay=1-1 |", 0.1)
    assert s.enable is True
    s = j.tick(0.3, "IDLE req=4 run=9 bay=1-1 |", 0.1)
    assert s.enable is True and s.result is None
    s = j.tick(0.5, "TURN90 req=5 run=10 bay=1-1 dist=30 |", 0.1)
    assert s.enable is True and s.result is None
    s = j.tick(9.0, "DONE req=5 run=10 bay=1-1 | 도킹 완료", 0.1)
    assert s.result == (True, "도킹 완료") and s.enable is False
    bad = DockJob(topic="dock", bay="9-9", started=0.0)
    bad.tick(0.0, "IDLE req=1 bay=- |", 0.1)
    s = bad.tick(2.5, "IDLE req=1 bay=!9-9 |", 0.1)
    assert s.result and not s.result[0] and "9-9" in s.result[1], s
    gone = DockJob(topic="cdock", bay=None, started=0.0)
    s = gone.tick(2.0, None, 1e9)
    assert s.result and not s.result[0] and "cdock" in s.result[1]
    c = DockJob(topic="cdock", bay=None, started=0.0)
    c.tick(0.0, "IDLE req=2 |", 0.1)
    s = c.tick(0.1, "IDLE req=2 |", 0.1)
    assert s.enable is True
    s = c.tick(3.0, "IDLE req=2 |", 0.1)
    assert s.result and "요청을 받지 않음" in s.result[1]
    lost = DockJob(topic="cdock", bay=None, started=0.0)
    lost.tick(0.0, "IDLE req=2 |", 0.1)
    lost.tick(0.1, "APPROACH req=3 |", 0.1)
    s = lost.tick(3.0, "APPROACH req=3 |", 2.5)
    assert s.result and "끊김" in s.result[1]
    print("도킹 노드 약속: 칸 알림 → 확인 → 하트비트 → DONE, 없는 칸·노드 꺼짐·요청 무시·응답 끊김 실패 처리")


if __name__ == "__main__":
    dock_link_test()
    flow_test()
    charger_dock_fail_test()
    stop_during_dock_test()
    retry_alert_test()
    undock_heading_test()
    print("026 도킹 시험 통과")
