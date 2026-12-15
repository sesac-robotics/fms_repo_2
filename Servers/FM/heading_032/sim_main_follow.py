"""main 관제(이 저장소 Servers/FM, 바구니형 꺾임 제한 포함) + 로봇 주행을 FollowPath(RPP, mate4 현장 값)로 한 2대 모의시연.

관제: main 그대로 (FM_PLANNER=mapf CBS, 통로 규칙 aisle.py, main 그래프 · 충전소 C1~C4).
연결: main 에 이미 있는 FM_LINK=nav2 + FM_NAV=follow — 관제가 구간 노드를 2cm 점 경로(graph_path.dense_path,
      main ros_driver._follow_path 와 같은 규칙)로 만들어 FollowPath 로 보냄.
로봇: rpp_replay.py (Nav2 Jazzy RPP 운동학 재생) + mate4 현장 값(nav_cfg_mate4.json = feat SECOND_B) + 바구니 외형,
      main 1cm 지도에서 외형 충돌 검사. 창고 · 재배지에서는 제자리 회전 없음.
도킹(칸 · 충전소): 운전팀 dock.py 몫이라 3초 모의 응답.
      OUT 은 dock.py 가 다음 길 방향(out_heading)으로 돌아 선 자세로 끝냄.
  python3 -B sim_main_follow.py --runs 3 --out 결과/main_follow
"""
import argparse
import asyncio
import json
import math
import os
import sys
from pathlib import Path

import httpx

HERE = Path(__file__).resolve().parent
FMS = Path(os.environ["SIM_FMS"]).resolve() if os.environ.get("SIM_FMS") else HERE.parents[2]   # 기본: 이 저장소 (heading_032 → FM → Servers → 루트)
MAP_DIR = FMS / "Servers" / "FM" / "map"
os.environ.update(MAP_DIR=str(MAP_DIR), FM_HOME_ANY="1", FM_LINK="nav2", FM_NAV="follow",
                  FM_GRAPH=str(MAP_DIR / "course_graph.json"))
os.environ.setdefault("FM_PLANNER", "mapf")
sys.path[:0] = [str(HERE), *(str(FMS / "Servers" / n) for n in ("FM", "Web"))]

import footprint                                   # noqa: E402
import graph_path                                  # noqa: E402
from api import make_app as make_fm_app            # noqa: E402
from manager import Manager                        # noqa: E402
from navgraph import load_testbed                  # noqa: E402
from rpp_replay import OccupancyMap1cm, replay_rpp  # noqa: E402
from server import make_app as make_web_app        # noqa: E402

from demo_common import Clock, Recorder, run_scenario   # noqa: E402

TICK = 0.1
REPLAY_DT = 0.05
ROBOTS = (2, 4)
AISLE = "aisle_E"
NAV_CFG = json.loads((HERE / "nav_cfg_mate4.json").read_text())
FOOTPRINT = [tuple(p) for p in NAV_CFG["footprint"]]
RETRACE = os.environ.get("SIM_RETRACE", "1") == "1"   # 026 곧게 후진 되돌아가기 (0 = 끔)
ROTATE = os.environ.get("SIM_ROTATE", "1") == "1"     # 돌아도 바구니가 벽에 안 닿는 자리에서만 제자리 회전 (0 = 끔, 026 현장 값)
ROT_AREA = os.environ.get("SIM_ROT_AREA", "aisle")     # aisle = 중앙통로(창고 · 재배지 구역이 아닌 노드 곁)에서만 · all = 어디서나
ROT_W = 0.6                                           # rad/s (nav_cfg rotate_speed)
CLEAR = json.loads((MAP_DIR / "course_graph.json").read_text()).get("clearance_cm", {})


def corner_radius(node):
    """main ros_driver._corner_radius 와 같음"""
    return 0.05 if node is not None and CLEAR.get(node, 99) < 15 else 0.18


def follow_path_points(pose, poses, prev):
    """main ros_driver._follow_path 와 같은 경로점 (로봇에 보내기 직전, 지도 좌표)"""
    pts = [(x, y) for _, x, y, _ in poses]
    names = [n for n, *_ in poses]
    if prev is not None and pose:
        pn, px, py = prev
        if math.hypot(pose[0] - px, pose[1] - py) > 0.02 and \
                math.hypot(pose[0] - pts[0][0], pose[1] - pts[0][1]) > math.hypot(px - pts[0][0], py - pts[0][1]) - 0.01:
            pts, names = [(px, py)] + pts, [pn] + names
    if pose and math.hypot(pose[0] - pts[0][0], pose[1] - pts[0][1]) > 0.03:
        pts, names = [pose[:2]] + pts, [None] + names
    dense = graph_path.dense_path(pts, radii=[corner_radius(n) for n in names])
    return [(x, y, yaw) for (x, y), yaw in zip(dense, graph_path.yaws(dense))]


class Bot:
    def __init__(self, pose):
        self.pose, self.motion, self.docking = pose, None, None


class Driver:
    def __init__(self, clock, poses, occ):
        self.clock, self.occ = clock, occ
        self.bots = {rid: Bot(p) for rid, p in poses.items()}
        self.manager = None
        self.fails = []
        self.rotations = 0
        self.rot_denied = []
        self.retraces = []

    def navigate(self, rid, no, poses, prev=None):
        b = self.bots[rid]
        res = self._retrace_then_follow(b.pose, poses) if RETRACE else None
        if res is None:
            res = self._rotate_then_follow(b.pose, poses, prev)
        if not res.ok:
            self.fails.append({"t": round(self.clock(), 1), "robot": rid, "nodes": [n for n, *_ in poses],
                               "code": res.code, "reason": res.reason, "at": [round(v, 3) for v in res.final_pose]})
            if self.manager.on_trace:
                self.manager.on_trace({"what": "FP_FAIL", **self.fails[-1]})
        b.motion = {"no": no, "res": res, "step": 0}
        self.manager.nav_accepted(rid, no)

    def _retrace_then_follow(self, pose, poses):
        """026 retrace: 첫 노드가 등 뒤(120° 넘게)면 후진(FollowPathReverse)으로 간다. 아니면 None.
        후진은 회전이 허용된 노드(중앙통로)에 닿을 때까지 경로를 따라 이어 간다(꺾이는 곳은 둥글게, 최대 3노드).
        거기서 돌아 나머지를 앞으로. 창고 · 재배지에서는 돌지 않는다."""
        _, nx, ny, _ = poses[0]
        d = math.hypot(nx - pose[0], ny - pose[1])
        if d < 0.05 or abs(math.remainder(math.atan2(ny - pose[1], nx - pose[0]) - pose[2], math.tau)) < 2.1:
            return None
        g = self.manager.g
        k = 1
        if ROT_AREA != "all":
            while k < min(len(poses), 3) and poses[k - 1][0] in g.area:
                k += 1
        pts = [pose[:2]] + [(x, y) for _, x, y, _ in poses[:k]]
        dense = graph_path.dense_path(pts, radii=[0.18] * len(pts))
        back = [(x, y, math.remainder(yaw + math.pi, math.tau)) for (x, y), yaw in zip(dense, graph_path.yaws(dense))]
        r1 = replay_rpp(back, start_pose=pose, cfg=NAV_CFG, occ_map=self.occ, reverse_mode=True, dt=REPLAY_DT)
        self.retraces.append({"t": round(self.clock(), 1), "nodes": [n for n, *_ in poses[:k]], "ok": r1.ok})
        if not r1.ok or len(poses) == k:
            return r1
        p1 = tuple(r1.trajectory[-1]) if r1.trajectory else pose
        r2 = self._rotate_then_follow(p1, poses[k:], (poses[k - 1][0], poses[k - 1][1], poses[k - 1][2]))
        r2.trajectory = list(r1.trajectory) + list(r2.trajectory)
        return r2

    def _rot_area_ok(self, pose):
        """가장 가까운 노드가 창고(warehouse) · 재배지(farm) 구역이면 회전 금지 (사용자 규칙 12-15)"""
        if ROT_AREA == "all":
            return True
        g = self.manager.g
        near = min(g.nodes.values(), key=lambda n: math.hypot(n.x - pose[0], n.y - pose[1]))
        ok = near.id not in g.area
        if not ok:
            self.rot_denied.append({"t": round(self.clock(), 1), "node": near.id, "area": g.area[near.id]})
        return ok

    def _rotate_then_follow(self, pose, poses, prev):
        """경로 첫 방향이 몸과 46° 넘게 다르고, 그 자리에서 도는 동안 외형이 벽에 안 닿으면 먼저 제자리 회전."""
        path = follow_path_points(pose, poses, prev)
        rot = []
        if ROTATE:
            tgt = next((p for p in path if math.hypot(p[0] - pose[0], p[1] - pose[1]) > 0.06), None)
            if tgt is not None:
                diff = math.remainder(math.atan2(tgt[1] - pose[1], tgt[0] - pose[0]) - pose[2], math.tau)
                if abs(diff) > 0.8 and self._rot_area_ok(pose):
                    n = max(1, int(abs(diff) / (ROT_W * REPLAY_DT)))
                    sweep = [(pose[0], pose[1], pose[2] + diff * i / n) for i in range(1, n + 1)]
                    try:
                        self.occ.check_static_poses(sweep, NAV_CFG["footprint"], padding=NAV_CFG.get("footprint_padding", 0.005))
                        rot = sweep
                        self.rotations += 1
                    except ValueError:
                        rot = []
        start = rot[-1] if rot else pose
        if rot:
            path = follow_path_points(start, poses, prev)
        res = replay_rpp(path, start_pose=start, cfg=NAV_CFG, occ_map=self.occ, dt=REPLAY_DT)
        res.trajectory = rot + list(res.trajectory)
        return res

    def dock(self, rid, no, direction, slot, way=None):
        g, b = self.manager.g, self.bots[rid]
        approach = next(iter(g.adj[slot]))
        s, a = g.nodes[slot], g.nodes[approach]
        if direction == "IN":
            end = (s.x, s.y, math.atan2(a.y - s.y, a.x - s.x))
        else:
            # 026 dock_link 과 같이: dock.py 가 칸에서 나와 다음 길 방향(out_heading)으로 돌아 섬 (현장 OUT 11/11)
            yaw = math.atan2(a.y - s.y, a.x - s.x)
            path = list(getattr(self.manager.robots[rid], "path", []) or [])
            if not slot.startswith("C") and approach in path and path.index(approach) + 1 < len(path):   # 충전소는 돌지 않고 곧게 나옴
                nx = g.nodes[path[path.index(approach) + 1]]
                yaw = math.atan2(nx.y - a.y, nx.x - a.x)
            end = (a.x, a.y, yaw)
        b.docking = (no, self.clock() + 3.0, end)
        self.manager.dock_accepted(rid, no)

    def display(self, rid, text):
        pass

    def follow(self, *a, **k):
        pass

    def show_mapf(self, *a, **k):
        pass

    def step(self, rid):
        m, b = self.manager, self.bots[rid]
        m.on_battery(rid, 90.0)
        if b.docking is not None and self.clock() >= b.docking[1]:
            no, _, b.pose = b.docking
            b.docking = None
            m.on_pose(rid, True, *b.pose)
            m.dock_result(rid, no, True)
        mo = b.motion
        if mo is not None and mo["res"].trajectory:
            last = len(mo["res"].trajectory) - 1
            mo["step"] = min(last, mo["step"] + round(TICK / REPLAY_DT))
            b.pose = tuple(mo["res"].trajectory[mo["step"]])
        m.on_pose(rid, True, *b.pose)
        if mo is not None and (not mo["res"].trajectory or mo["step"] >= len(mo["res"].trajectory) - 1):
            b.motion = None
            m.nav_result(rid, mo["no"], mo["res"].ok)


def build():
    clock = Clock()
    g, data = load_testbed(MAP_DIR / "course_graph.json")
    g.fit = footprint.load(str(MAP_DIR))
    homes = {int(k): v for k, v in (x.split(":") for x in os.environ.get("SIM_HOMES", "2:C2,4:C4").split(","))}
    hy = data.get("home_yaw", {})
    poses = {rid: (g.nodes[h].x, g.nodes[h].y, hy.get(h, 0.0)) for rid, h in homes.items()}
    occ = OccupancyMap1cm(MAP_DIR / "map_farm_1cm.pgm", MAP_DIR / "map_farm_1cm.yaml")
    drv = Driver(clock, poses, occ)
    m = Manager(g, data, drv, homes, clock=clock)
    drv.manager = m
    web = make_web_app(":memory:", "farm-2026", transport=httpx.ASGITransport(app=make_fm_app(m, data)))
    return clock, m, drv, web, homes


async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", type=int, default=3)
    ap.add_argument("--out", default="결과/main_follow")
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    summary = []
    for i in range(1, a.runs + 1):
        clock, m, drv, web, homes = build()
        rec = Recorder(out / f"run{i}", clock, m, drv, ROBOTS, homes,
                       zone_fn=lambda: {AISLE: sorted(m.tm.zone_holder.get(AISLE, set()))}, aisle=AISLE,
                       footprint=lambda rid: FOOTPRINT,
                       meta={"version": "main+026주행", "fms": str(FMS), "no_rotate": os.environ.get("FM_NO_ROTATE", "2,4"), "map_dir": str(MAP_DIR), "link": "nav2/follow",
                             "planner": os.environ["FM_PLANNER"]})
        m.on_trace = rec.trace
        res = await run_scenario(clock, m, lambda rid: drv.step(rid), web, ROBOTS, rec, tick=TICK, limit=240.0)
        res["run"] = i
        res["follow_fails"] = drv.fails
        res["rotations"] = drv.rotations
        res["rot_denied"] = drv.rot_denied[:20]
        res["retraces"] = drv.retraces
        summary.append(res)
        print(json.dumps(res, ensure_ascii=False))
    (out / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    asyncio.run(main())
