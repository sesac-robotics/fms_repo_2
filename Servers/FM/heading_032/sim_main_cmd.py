"""main 관제를 팀 기본 연결(FM_LINK=cmd, 로봇 move_node)로 돌리는 2대 모의시연 (비교 기준). 칸 조합은 SIM_PAIR.
모의 로봇 = move_node 흉내: 받은 노드를 차례로 곧게 이동(0.09 m/s), 노드를 지나면 PASSED, 끝나면 ARRIVED.
도킹은 3초 뒤 칸 안(IN) · 나와 설 노드(OUT). 충돌 · 회전 시간 검사는 없음 (이상화).
수정 전 main 과 같게 보려면 FM_NO_ROTATE= (빈 값)
  python3 -B sim_main_cmd.py --runs 3 --out 결과/main_cmd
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
os.environ.update(MAP_DIR=str(MAP_DIR), FM_HOME_ANY="1")
os.environ.setdefault("FM_LINK", "cmd")
os.environ.setdefault("FM_PLANNER", "mapf")
sys.path[:0] = [str(FMS / "Servers" / n) for n in ("FM", "Web")]

import footprint                                   # noqa: E402
from api import make_app as make_fm_app            # noqa: E402
from manager import Manager                        # noqa: E402
from navgraph import load_testbed                  # noqa: E402
from server import make_app as make_web_app        # noqa: E402

from demo_common import Clock, Recorder, run_scenario   # noqa: E402

TICK = 0.1
SPEED = 0.09            # m/s (026 현장 노드 사이 속도 중간값 9.6 ~ 9.8 cm/s)
ROBOTS = (2, 4)
AISLE = "aisle_E"       # main 그래프에서 3-2 · 3-3 이 붙은 통로 (E1 ~ E3, EB), 정원 2
FOOTPRINT = [(-0.155, -0.04), (-0.155, 0.04), (-0.055, 0.04), (-0.055, 0.055), (0.055, 0.055),
             (0.055, -0.055), (-0.055, -0.055), (-0.055, -0.04)]


class Bot:
    def __init__(self, pose):
        self.pose, self.motion, self.docking = pose, None, None


class Driver:
    def __init__(self, clock, poses):
        self.clock = clock
        self.bots = {rid: Bot(p) for rid, p in poses.items()}
        self.manager = None

    def navigate(self, rid, no, poses, prev=None):
        b = self.bots[rid]
        b.motion = {"no": no, "pts": [(n, x, y, yaw) for n, x, y, yaw in poses], "i": 0}
        self.manager.nav_accepted(rid, no)

    def dock(self, rid, no, direction, slot, way):
        g, b = self.manager.g, self.bots[rid]
        way = list(way)
        if direction == "IN":
            approach = next(iter(g.adj[slot]))
            s, a = g.nodes[slot], g.nodes[approach]
            end = (s.x, s.y, math.atan2(a.y - s.y, a.x - s.x))
            # 접근 노드까지 주행이 같이 오면(cmd: 접근 노드 + 칸 한 명령) 그 거리만큼 시간을 더함
            d = 0.0
            x0, y0 = b.pose[0], b.pose[1]
            for n, x, y, _ in way[:-1]:
                d += math.dist((x0, y0), (x, y))
                x0, y0 = x, y
            b.docking = {"no": no, "end_t": self.clock() + d / SPEED + 3.0, "end": end, "pass": [n for n, *_ in way[:-1]]}
        else:
            n, x, y, yaw = way[-1]
            b.docking = {"no": no, "end_t": self.clock() + 3.0, "end": (x, y, yaw), "pass": []}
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
        if b.docking is not None and self.clock() >= b.docking["end_t"]:
            dk = b.docking
            b.docking = None
            for n in dk["pass"]:
                m.node_passed(rid, dk["no"], n)
            b.pose = dk["end"]
            m.on_pose(rid, True, *b.pose)
            m.dock_result(rid, dk["no"], True)
        mo = b.motion
        if mo is not None:
            left = SPEED * TICK
            while left > 1e-9 and mo["i"] < len(mo["pts"]):
                n, x, y, yaw = mo["pts"][mo["i"]]
                d = math.dist(b.pose[:2], (x, y))
                if d <= left:
                    b.pose = (x, y, yaw if mo["i"] == len(mo["pts"]) - 1 else math.atan2(y - b.pose[1], x - b.pose[0]) if d > 1e-6 else b.pose[2])
                    left -= d
                    m.node_passed(rid, mo["no"], n)
                    mo["i"] += 1
                else:
                    h = math.atan2(y - b.pose[1], x - b.pose[0])
                    b.pose = (b.pose[0] + left * math.cos(h), b.pose[1] + left * math.sin(h), h)
                    left = 0
        m.on_pose(rid, True, *b.pose)
        if mo is not None and mo["i"] >= len(mo["pts"]):
            b.motion = None
            m.nav_result(rid, mo["no"], True, trust=True)


def build():
    clock = Clock()
    g, data = load_testbed(MAP_DIR / "course_graph.json")
    g.fit = footprint.load(str(MAP_DIR))
    homes = {int(k): v for k, v in (x.split(":") for x in os.environ.get("SIM_HOMES", "2:C2,4:C4").split(","))}
    hy = data.get("home_yaw", {})
    poses = {rid: (g.nodes[h].x, g.nodes[h].y, hy.get(h, 0.0)) for rid, h in homes.items()}
    drv = Driver(clock, poses)
    m = Manager(g, data, drv, homes, clock=clock)
    drv.manager = m
    web = make_web_app(":memory:", "farm-2026", transport=httpx.ASGITransport(app=make_fm_app(m, data)))
    return clock, m, drv, web, homes


async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", type=int, default=3)
    ap.add_argument("--out", default="결과/main_cmd")
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    summary = []
    for i in range(1, a.runs + 1):
        clock, m, drv, web, homes = build()
        rec = Recorder(out / f"run{i}", clock, m, drv, ROBOTS, homes,
                       zone_fn=lambda: {AISLE: sorted(m.tm.zone_holder.get(AISLE, set()))}, aisle=AISLE,
                       footprint=lambda rid: FOOTPRINT,
                       meta={"version": "main", "map_dir": str(MAP_DIR), "link": os.environ["FM_LINK"], "planner": os.environ["FM_PLANNER"]})
        m.on_trace = rec.trace
        res = await run_scenario(clock, m, lambda rid: drv.step(rid), web, ROBOTS, rec, tick=TICK, limit=180.0)
        res["run"] = i
        summary.append(res)
        print(json.dumps(res, ensure_ascii=False))
    (out / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    asyncio.run(main())
