"""FM 서버 켜기. 보통은 Servers/FM/fms.sh 가 켠다. 환경 변수는 README.md"""
from __future__ import annotations

import os
import json
import threading
import time
import traceback
from pathlib import Path
from urllib.parse import urlparse

import uvicorn

from navgraph import DEFAULT_GRAPH, load_testbed

from ai_client import AiClient
from api import make_app
from camera import Cameras
from db import Db
from manager import Manager
from ros_driver import RosDriver
from strawberry_service import StrawberryService
from strawberry_archive import StrawberryArchive
from strawberry_patrol import StrawberryPatrol
from strawberry_transport.inspection_map import InspectionMap
from trace_log import Trace

DT = 0.1


def inspection_layout(data, bots):
    path = Path(os.environ.get("FM_STRAWBERRY_MAP") or DEFAULT_GRAPH.with_name("strawberry_inspection.json"))
    if not path.is_file():
        return None
    layout = json.loads(path.read_text(encoding="utf-8"))
    edges = {frozenset(edge) for edge in data["edges"] + data.get("oneway", [])}
    farm = set(data.get("areas", {}).get("farm", []))
    for lane in layout["lanes"]:
        nodes = lane["nodes"]
        if len(nodes) < 2 or set(nodes) - farm or any(frozenset(edge) not in edges for edge in zip(nodes, nodes[1:])):
            raise ValueError(f"Inspection lane must follow the farm graph: {nodes}")
        lane["points"] = [data["nodes"][node] for node in nodes]
    layout["transforms"] = {str(rid): {"inverse": bot.Ai, "offset": bot.t}
                            for rid, bot in bots.items() if bot.A}
    InspectionMap(layout)
    return layout


def main():
    try:
        strawberry_speed_percent = int(os.environ.get("STRAWBERRY_SPEED_PERCENT", "0"))
        if not 0 <= strawberry_speed_percent <= 100:
            raise ValueError
    except ValueError:
        raise SystemExit("STRAWBERRY_SPEED_PERCENT는 0~100 사이의 정수여야 합니다 (0은 사용 안 함)") from None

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
    strawberry = None
    if strawberry_url := os.environ.get("STRAWBERRY_AI_URL"):
        strawberry = StrawberryService(
            strawberry_url,
            os.environ.get("STRAWBERRY_RELAY_BIND", "0.0.0.0"),
            int(os.environ.get("STRAWBERRY_RELAY_PORT", "5100")),
            os.environ.get("STRAWBERRY_AI_HOST") or urlparse(strawberry_url).hostname or "127.0.0.1",
            int(os.environ.get("STRAWBERRY_AI_PORT", "5101")),
        )
        strawberry.start()
    path = os.environ.get("FM_DB") or os.path.join(os.path.dirname(os.path.abspath(__file__)), "run", "FM.db")
    db = Db(path, robots, old_web_db=os.environ.get("WEB_DB"))    # 처음 켤 때 예전 웹 계정(web.db)을 옮겨 옴
    print(f"DB: {path}" + (f" (끝나지 않은 작업 {db.left}개 = 지난번 관제가 꺼져서 취소로)" if db.left else ""), flush=True)
    archive = StrawberryArchive(db)
    layout = None
    if strawberry:
        try:
            layout = inspection_layout(data, driver.bots)
        except (OSError, TypeError, ValueError, KeyError) as exc:
            print(f"딸기 검사 위치 설정 확인 필요: {exc}", flush=True)
    patrol = StrawberryPatrol(strawberry, archive, driver.set_strawberry_camera, layout) if strawberry else None
    m = Manager(g, data, driver, robots, ai=ai, db=db)
    if ai:
        ai.bind(m)
        ai.start()
    m.on_trace = Trace(os.environ.get("TRACE"))          # 오간 것을 화면에 한 줄씩, TRACE=파일 이면 파일에도
    driver.bind(m)
    driver.start()
    if patrol:
        patrol.start()
    loop_stop = threading.Event()

    def loop():
        while not loop_stop.is_set():
            t = time.monotonic()
            try:
                with m.lock:
                    m.tick()
                    if patrol or strawberry_speed_percent:
                        inside = [r for r in m.robots.values() if r.task and r.task.type == "patrol"
                                  and r.task.status == "IN_PROGRESS"
                                  and g.area.get(r.node) == "farm"]
                        if strawberry_speed_percent:
                            driver.update_strawberry_speed_limits({r.id for r in inside}, strawberry_speed_percent)
                        if patrol:
                            patrol.observe(((r.task.id, r.id, "farm") for r in inside),
                                           ((r.task.id, r.id, "farm") for r in inside if m._online(r) and not r.stuck))
            except Exception:
                traceback.print_exc()                    # 한 번 잘못돼도 서버는 계속
            time.sleep(max(0.0, DT - (time.monotonic() - t)))

    loop_thread = threading.Thread(target=loop, daemon=True)
    loop_thread.start()
    try:
        uvicorn.run(make_app(m, data, cams, ai, strawberry=strawberry, strawberry_archive=archive), host="127.0.0.1", port=int(os.environ.get("FM_PORT", 8100)), log_level="warning")
    finally:
        loop_stop.set()
        loop_thread.join()
        if patrol:
            patrol.close()
        driver.stop()


if __name__ == "__main__":
    main()
