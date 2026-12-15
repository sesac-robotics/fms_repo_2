"""Run the 026 planner (graph driving + robot docking) and web console with simulated mate4."""

import argparse
import asyncio
import os
import sys
import math
import time
from contextlib import asynccontextmanager, suppress
from dataclasses import dataclass
from pathlib import Path

import httpx
import uvicorn

FMS = Path(__file__).resolve().parent
MAP_DIR = Path(os.environ.get("MAP_DIR") or FMS / "Shared" / "Config" / "farm1cm_field").resolve()
os.environ["FM_NAV"] = "follow"
os.environ["FM_PLANNER"] = "reserve"
os.environ["MAP_DIR"] = str(MAP_DIR)
sys.path[:0] = [str(FMS / "Servers" / name) for name in ("FM", "Web")]

from api import make_app as make_fm_app
from call_planner import build_segment_poses
from manager import Manager
from navgraph import load_testbed, resolve_robot_homes
from rpp_replay import OccupancyMap1cm, ReplayResult, replay_rpp
from server import make_app as make_web_app
from trace_log import Trace

ROBOT_ID = 4
TICK_SECONDS = 0.1
REPLAY_STEP_SECONDS = 0.05
Pose = tuple[float, float, float]


@dataclass
class Motion:
    command: int
    result: ReplayResult
    step: int = 0
    canceled: bool = False


class SimulatedDriver:
    def __init__(self, pose: Pose):
        self.pose = pose
        self.motion: Motion | None = None
        self.manager: Manager
        self.docking: tuple[int, float, Pose] | None = None   # 026: (명령 번호, 끝날 시각, 끝난 자세)

    def dock(self, rid, no, direction, slot, out_heading_deg=None):
        """026: 로봇 dock.py 대신 3초 뒤 칸 안(IN) 또는 접근 노드(OUT)로 옮겨 놓는다."""
        g = self.manager.g
        if direction == "IN":
            approach = next(iter(g.adj[slot]))
            end = (g.nodes[slot].x, g.nodes[slot].y, g.edge_heading(slot, approach))
        else:
            approach = next(iter(g.adj[slot]))
            yaw = math.radians(out_heading_deg) if out_heading_deg is not None else self.pose[2]
            end = (g.nodes[approach].x, g.nodes[approach].y, yaw)
        self.docking = (no, time.monotonic() + 3.0, end)
        self.manager.dock_accepted(rid, no)

    def charger_dock(self, rid, no):
        x, y, yaw = self.pose
        self.docking = (no, time.monotonic() + 2.0, (x - 0.04 * math.cos(yaw), y - 0.04 * math.sin(yaw), yaw))

    def navigate(self, rid, no, poses, prev=None, *, prebuilt_poses=None, reverse=False):
        if prebuilt_poses is None:
            path, reverse = build_segment_poses(
                self.manager.g, rid, [name for name, *_ in poses],
                current_pose=self.pose, prev_node=prev,
            )
        else:
            path = list(prebuilt_poses)
        result = replay_rpp(
            path, start_pose=self.pose, cfg=self.manager.robots[rid].nav_cfg,
            occ_map=self.manager.occ_map, reverse_mode=reverse, dt=REPLAY_STEP_SECONDS,
        )
        self.motion = Motion(no, result)
        self.manager.nav_accepted(rid, no)

    def cancel_nav(self, rid, no):
        if self.docking is not None and self.docking[0] == no:
            self.docking = None
            self.manager.nav_result(rid, no, False, status="CANCELED", actual_pose=self.pose, tf_stamp_ns=time.time_ns())
            return
        if self.motion is not None and self.motion.command == no:
            self.motion.canceled = True

    def display(self, rid, text):
        """The browser presents the robot state instead of an LCD."""

    def step(self):
        self.manager.on_battery(ROBOT_ID, 90.0)
        if self.docking is not None and time.monotonic() >= self.docking[1]:
            no, _, self.pose = self.docking
            self.docking = None
            self.manager.on_tf_pose(ROBOT_ID, *self.pose, stamp_ns=time.time_ns())
            self.manager.dock_result(ROBOT_ID, no, True)
        motion = self.motion
        if motion is not None and not motion.canceled and motion.result.trajectory:
            last = len(motion.result.trajectory) - 1
            motion.step = min(last, motion.step + round(TICK_SECONDS / REPLAY_STEP_SECONDS))
            self.pose = motion.result.trajectory[motion.step]

        stamp = time.time_ns()
        self.manager.on_tf_pose(ROBOT_ID, *self.pose, stamp_ns=stamp)
        if motion is None:
            return
        if not motion.canceled and motion.step < len(motion.result.trajectory) - 1:
            return

        self.motion = None
        result = motion.result
        status = "CANCELED" if motion.canceled else ("SUCCEEDED" if result.ok else "ABORTED")
        self.manager.nav_result(
            ROBOT_ID, motion.command, status == "SUCCEEDED", status=status,
            error_code=0 if motion.canceled else result.code,
            error_msg="" if motion.canceled or result.ok else result.reason,
            actual_pose=self.pose, tf_stamp_ns=stamp, cmd_sign_flips=result.sign_flips,
        )


def create_app():
    graph, data = load_testbed(MAP_DIR / "course_graph.json")
    homes = resolve_robot_homes(graph, data, [ROBOT_ID])
    home = graph.nodes[homes[ROBOT_ID]]
    driver = SimulatedDriver((home.x, home.y, graph.home_yaw[home.id]))
    occ_map = OccupancyMap1cm.from_map_dir(MAP_DIR, data["map_meta"])
    manager = Manager(graph, data, driver, homes, occ_map=occ_map)
    manager.on_trace = Trace()
    driver.manager = manager
    driver.step()
    manager.tick()

    async def drive_loop():
        while True:
            await asyncio.sleep(TICK_SECONDS)
            with manager.lock:
                driver.step()
                manager.tick()

    fm_app = make_fm_app(manager, data)
    web_app = make_web_app(
        ":memory:", os.environ.get("ADMIN_KEY", "farm-2026"),
        transport=httpx.ASGITransport(app=fm_app),
    )

    @asynccontextmanager
    async def lifespan(app):
        loop = asyncio.create_task(drive_loop())
        try:
            yield
        finally:
            loop.cancel()
            with suppress(asyncio.CancelledError):
                await loop

    web_app.router.lifespan_context = lifespan
    return web_app


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8002)
    args = parser.parse_args()
    print(f"026 주행 시뮬레이션   http://{args.host}:{args.port}/index.html?server=1#admin", flush=True)
    uvicorn.run(create_app(), host=args.host, port=args.port)
