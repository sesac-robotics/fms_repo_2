"""FM 서버 켜기. 보통은 Deploy/start.sh 가 켠다. 환경 변수는 README.md"""
from __future__ import annotations

import os
import threading
import time
import traceback

import uvicorn

from navgraph import load_testbed

from api import make_app
from manager import Manager
from ros_driver import RosDriver
from trace_log import Trace

DT = 0.1


def main():
    g, data = load_testbed()
    try:
        ids = sorted({int(x) for x in os.environ.get("ROBOTS", "1").split(",")})
    except ValueError:
        ids = []
    if not ids or not set(ids) <= {1, 2, 3, 4}:
        raise SystemExit("ROBOTS 는 1 ~ 4 (예: ROBOTS=1,2)")
    robots = {i: f"PAD_{i}" for i in ids}               # 로봇 N 의 집 = 충전소 C{N}
    driver = RosDriver(g, robots, data.get("home_yaw"))   # 충전소 방향: 그래프 파일에 있으면 (실제 코스 · farm 지도)
    m = Manager(g, data, driver, robots, ai=None)
    m.on_trace = Trace(os.environ.get("TRACE"))          # 오간 것을 화면에 한 줄씩, TRACE=파일 이면 파일에도
    driver.bind(m)
    driver.start()

    def loop():
        while True:
            t = time.monotonic()
            try:
                with m.lock:
                    m.tick()
            except Exception:
                traceback.print_exc()                    # 한 번 잘못돼도 서버는 계속
            time.sleep(max(0.0, DT - (time.monotonic() - t)))

    threading.Thread(target=loop, daemon=True).start()
    try:
        uvicorn.run(make_app(m, data), host="127.0.0.1", port=int(os.environ.get("FM_PORT", 8100)), log_level="warning")
    finally:
        driver.stop()


if __name__ == "__main__":
    main()
