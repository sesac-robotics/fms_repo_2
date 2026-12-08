"""FM 의 HTTP 입구 (정의서 v5: CF · TK · TC · SD · FL · ST · LQ). Web 서버만 부른다. 판단은 모두 Manager 가 한다."""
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

    @app.get("/config")                                  # CF (지도 그림은 아직 없음)
    def config():
        return {"map": {"width_m": data["size_m"][0], "height_m": data["size_m"][1]}, "locations": data["locations"], "routes": data["routes"],
                "robots": [{"id": i, "name": f"mate{i}"} for i in m.robots], "farms": [], "cctvs": [], "battery": {"low": 30, "full": 80}}

    @app.post("/tasks", status_code=201)                 # TK
    def create(b: dict = Body(...)):
        return m.create_task(b)

    @app.delete("/tasks/{tid}")                          # TC (본문이 없어 사람은 주소 뒤에)
    def cancel(tid: int, user: int | None = None, role: str | None = None):
        return m.cancel(tid, {"user": user, "role": role})

    @app.post("/tasks/{tid}/stop_done")                  # SD
    def stop_done(tid: int, b: dict = Body(...)):
        return m.stop_done(tid, b)

    @app.post("/tasks/{tid}/follow")                     # FL
    def follow(tid: int, b: dict = Body(...)):
        return m.follow(tid, b)

    @app.get("/state")                                   # ST
    def state(after: int = 0):
        return m.state(after)

    @app.get("/logs")                                    # LQ
    def logs(robot_id: int | None = None, task_id: int | None = None, event_type: str | None = None, before: int | None = None,
             since: str | None = Query(None, alias="from"), until: str | None = Query(None, alias="to")):
        return m.log_list(robot_id, task_id, event_type, since, until, before)

    return app
