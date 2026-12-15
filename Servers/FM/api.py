"""FM 의 HTTP 입구 (정의서 v5: CF · TK · TC · SD · FL · ST · LQ · CM). Web 서버만 부른다. 판단은 모두 Manager 가 한다."""
from __future__ import annotations

import asyncio

from fastapi import Body, FastAPI, Query
from fastapi.exceptions import RequestValidationError
from fastapi.responses import JSONResponse, Response, StreamingResponse

from manager import FmError, Manager


def make_app(m: Manager, data: dict, cams=None, ai=None, strawberry=None) -> FastAPI:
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

    @app.post("/robots/{rid}/home")                      # RC 충전소로 복귀 (관리자) [시험용 TEST-RECALL, 시험 끝나면 지우기]
    def home(rid: int, b: dict = Body(...)):
        return m.recall(rid, b)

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

    @app.get("/ai")                                      # AI 서버에 보낸 수 · 실패 수 · 마지막 오류 · 걸린 시간
    def ai_status():
        return ai.status() if ai else {"url": None, "ok": None, "detail": "AI_URL 없이 켬"}

    @app.get("/cameras")                                 # 카메라마다 받은 장수 · 버린 장수 · 마지막 사진 나이
    def cameras():
        return {"port": cams.port if cams else None, "cameras": cams.status() if cams else []}

    def _cam(kind, cid):
        if cams is None or kind not in ("robot", "side", "cctv"):
            return None
        return cams.get(kind, cid)

    @app.get("/camera/{kind}/{cid}/latest.jpg")          # 마지막 사진 한 장
    def latest(kind: str, cid: int):
        got = _cam(kind, cid)
        if got is None:
            return JSONResponse({"detail": "받은 영상이 없습니다"}, status_code=404)
        return Response(got[0], media_type="image/jpeg", headers={"Cache-Control": "no-store"})

    @app.get("/camera/{kind}/{cid}")                     # CM: MJPEG, 2초 동안 새 사진이 없으면 닫음
    async def stream(kind: str, cid: int):
        got = _cam(kind, cid)
        if got is None or got[2] > 2.0:
            return JSONResponse({"detail": "받은 영상이 없습니다"}, status_code=404)

        async def frames():
            last, idle = None, 0.0
            yield b"--frame\r\n"
            while idle < 2.0:
                got = _cam(kind, cid)
                if got and got[1] != last:
                    last, idle = got[1], 0.0           # 사진 뒤에 바로 경계를 붙여야 브라우저가 다음 사진을 기다리지 않고 그린다
                    yield b"Content-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(got[0]) + got[0] + b"\r\n--frame\r\n"
                await asyncio.sleep(0.05)
                idle += 0.05

        return StreamingResponse(frames(), media_type="multipart/x-mixed-replace; boundary=frame")

    @app.post('/strawberry/session/start')
    def strawberry_start(payload: dict = Body(...)):
        if strawberry is None: return JSONResponse({'detail':'strawberry service not configured'},status_code=503)
        try: return strawberry.start_session(payload)
        except Exception as exc: return JSONResponse({'detail':str(exc)},status_code=502)

    @app.post('/strawberry/session/stop')
    def strawberry_stop():
        if strawberry is None: return JSONResponse({'detail':'strawberry service not configured'},status_code=503)
        try: return strawberry.stop_session()
        except Exception as exc: return JSONResponse({'detail':str(exc)},status_code=502)

    @app.get('/strawberry/sessions')
    def strawberry_sessions():
        if strawberry is None: return JSONResponse({'detail':'strawberry service not configured'},status_code=503)
        try: return strawberry.sessions()
        except Exception as exc: return JSONResponse({'detail':str(exc)},status_code=502)

    @app.get('/strawberry/sessions/{session}/results')
    def strawberry_results(session: str, limit: int = 100, offset: int = 0):
        if strawberry is None: return JSONResponse({'detail':'strawberry service not configured'},status_code=503)
        try: return strawberry.results(session,limit,offset)
        except Exception as exc: return JSONResponse({'detail':str(exc)},status_code=502)

    return app
