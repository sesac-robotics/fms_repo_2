"""FM 의 HTTP 입구 (정의서 v5: CF · TK · TC · SD · FL · ST · LQ + 017 확장: TS 실행 중 정지 · AP 온보드 025 비켜 가기)."""
from __future__ import annotations

from fastapi import Body, FastAPI, Query
from fastapi.exceptions import RequestValidationError
from fastapi.responses import JSONResponse

from manager import FmError, Manager


def make_app(m: Manager, data: dict) -> FastAPI:
    app = FastAPI(title="FarmMate FM")

    @app.exception_handler(FmError)
    async def _fm_error(_, e: FmError):
        return JSONResponse({"detail": e.detail}, status_code=e.code)

    @app.exception_handler(RequestValidationError)
    async def _bad(_, e):
        return JSONResponse({"detail": "요청 모양이 잘못되었습니다"}, status_code=400)

    @app.get("/config")                                  # CF
    def config():
        return {
            "map": {
                "width_m": data["size_m"][0],
                "height_m": data["size_m"][1],
                "version": m.map_version,
                **data.get("map_meta", {}),
            },
            "locations": data["locations"],
            "routes": data["routes"],
            "robots": [{"id": i, "name": f"mate{i}", "profile": m.g.profile_of(i), "home": r.charger} for i, r in m.robots.items()],
            "farms": [],
            "cctvs": [],
            "battery": {"low": 30, "full": 80},
        }

    @app.post("/tasks", status_code=201)                 # TK (등록 지점 및 자유 좌표 x, y · 대체 호출 지원)
    def create(b: dict = Body(...)):
        return m.create_task(b)

    @app.delete("/tasks/{tid}")                          # TC (배정 대기 WAITING 취소 전용)
    def cancel(tid: int, user: int | None = None, role: str | None = None):
        return m.cancel(tid, {"user": user, "role": role})

    @app.post("/tasks/{tid}/stop")                       # TS (실행 중 ASSIGNED/IN_PROGRESS 작업 정지/취소)
    def stop_task(tid: int, b: dict = Body(...)):
        return m.stop_task(tid, b)

    @app.post("/robots/{rid}/stop_return")
    def stop_return(rid: int, b: dict = Body(...)):
        return m.stop_return(rid, b)

    @app.post("/tasks/{tid}/stop_done")                  # SD
    def stop_done(tid: int, b: dict = Body(...)):
        return m.stop_done(tid, b)

    @app.post("/tasks/{tid}/follow")                     # FL
    def follow(tid: int, b: dict = Body(...)):
        return m.follow(tid, b)

    @app.post("/robots/{rid}/aisle_pass")                # AP (온보드 025 좁은길 비켜 가기 허가/취소)
    def aisle_pass(rid: int, b: dict = Body(...)):
        return m.control_aisle_pass(rid, b)

    @app.get("/state")                                   # ST
    def state(after: int = 0):
        return m.state(after)

    @app.get("/logs")                                    # LQ
    def logs(
        robot_id: int | None = None,
        task_id: int | None = None,
        event_type: str | None = None,
        before: int | None = None,
        since: str | None = Query(None, alias="from"),
        until: str | None = Query(None, alias="to"),
    ):
        return m.log_list(robot_id, task_id, event_type, since, until, before)

    return app
