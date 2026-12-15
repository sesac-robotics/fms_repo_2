"""FM 서버 켜기. 보통은 Deploy/start.sh 또는 ./run.sh 가 켠다."""
from __future__ import annotations

import os
import threading
import time
import traceback

import uvicorn

from api import make_app
from manager import Manager
from navgraph import load_testbed, resolve_robot_homes
from ros_driver import RosDriver
from rpp_replay import OccupancyMap1cm
from trace_log import Trace

DT = 0.1


def main():
    g, data = load_testbed()
    try:
        ids = sorted({int(x) for x in os.environ.get("ROBOTS", "2").split(",")})
    except ValueError:
        ids = []
    if not ids or not set(ids) <= {1, 2, 3, 4}:
        raise SystemExit("ROBOTS 는 1 ~ 4 (예: ROBOTS=2 또는 ROBOTS=2,3)")

    robots = resolve_robot_homes(g, data, ids, os.environ.get("FM_HOMES"))
    occ_map = OccupancyMap1cm.from_map_dir(os.environ["MAP_DIR"], data.get("map_meta")) if os.environ.get("MAP_DIR") else None
    driver = RosDriver(g, robots, data.get("home_yaw"), occ_map=occ_map, graph_data=data)
    m = Manager(g, data, driver, robots, ai=None, occ_map=occ_map)
    m.on_trace = Trace(os.environ.get("TRACE"))
    driver.bind(m)
    driver.start()

    def loop():
        while True:
            t = time.monotonic()
            try:
                with m.lock:
                    m.tick()
            except Exception:
                traceback.print_exc()
            time.sleep(max(0.0, DT - (time.monotonic() - t)))

    threading.Thread(target=loop, daemon=True).start()
    try:
        uvicorn.run(make_app(m, data), host="127.0.0.1", port=int(os.environ.get("FM_PORT", 8100)), log_level="warning")
    finally:
        driver.stop()


if __name__ == "__main__":
    main()
