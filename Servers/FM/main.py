"""FM 서버 켜기. 보통은 Servers/FM/fms.sh 가 켠다. 환경 변수는 README.md"""
from __future__ import annotations

import os
import sys
import threading
import time
import traceback

import uvicorn

from navgraph import load_testbed

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))   # 저장소 맨 위 (strawberry_transport · Servers.AI)

from ai_client import AiClient
from api import make_app
from camera import Cameras
from db import Db
from manager import Manager
from ros_driver import RosDriver
from trace_log import Trace

DT = 0.1


def main():
    g, data = load_testbed()
    if os.environ.get("MAP_DIR"):
        import footprint
        g.fit = footprint.load(os.environ["MAP_DIR"])         # 모퉁이에서 서는 방향이 벽에 닿으면 들어오던 방향으로 (navgraph.poses)
    try:
        ids = sorted({int(x) for x in os.environ.get("ROBOTS", "1").split(",")})
    except ValueError:
        ids = []
    if not ids or not all(1 <= i <= 9 for i in ids):
        raise SystemExit("ROBOTS 는 1 ~ 9 (예: ROBOTS=1,2)")
    # 로봇 N 의 집 = 충전소 C{N}. 다르게 하려면 HOMES=5:C1,4:C4 (12-11 mate5 를 C1 에서)
    try:
        homes = {int(k): v.strip() for k, v in (x.split(":") for x in os.environ.get("HOMES", "").split(",") if x.strip())}
    except ValueError:
        raise SystemExit("HOMES 는 로봇:충전소 (예: HOMES=5:C1)")
    robots = {i: homes.get(i, f"C{i}") for i in ids}
    bad = [f"mate{i} → {n}" for i, n in robots.items() if n not in g.nodes]
    if bad or len(set(robots.values())) < len(robots):
        raise SystemExit(f"집 충전소가 그래프에 없거나 겹침: {robots} {bad}  (HOMES=5:C1 처럼 정해 주세요)")
    print("로봇 집: " + " · ".join(f"mate{i}={n}" for i, n in robots.items()), flush=True)
    driver = RosDriver(g, robots, data.get("home_yaw"))   # 충전소 방향: 그래프 파일에 있으면 (실제 코스 · farm 지도)
    cams = Cameras(int(os.environ.get("CAM_PORT", 5000)))   # VF (UDP)
    cams.start()
    url = os.environ.get("AI_URL")                         # AR · AT · AN, 없으면 AI 없이
    ai = AiClient(url, cams, float(os.environ.get("AI_TIMEOUT", 1.0))) if url else None
    path = os.environ.get("FM_DB") or os.path.join(os.path.dirname(os.path.abspath(__file__)), "run", "FM.db")
    db = Db(path, robots, old_web_db=os.environ.get("WEB_DB"))    # 처음 켤 때 예전 웹 계정(web.db)을 옮겨 옴
    print(f"DB: {path}" + (f" (끝나지 않은 작업 {db.left}개 = 지난번 관제가 꺼져서 취소로)" if db.left else ""), flush=True)
    m = Manager(g, data, driver, robots, ai=ai, db=db)
    from site_io import Site                               # 재배지 IO · CCTV 알림 (12-18)
    site = Site(path, cams)
    driver.attach_site(site)
    site.bind(m)
    if ai:
        ai.bind(m)
        ai.start()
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
        from strawberry_archive import StrawberryArchive          # 딸기 검사 결과 (DB 에 저장된 것 읽기, feature/strawberry_edit)
        archive = StrawberryArchive(db) if db else None
        uvicorn.run(make_app(m, data, cams, ai, site, strawberry=None, strawberry_archive=archive), host="127.0.0.1", port=int(os.environ.get("FM_PORT", 8100)), log_level="warning")
    finally:
        driver.stop()


if __name__ == "__main__":
    main()
