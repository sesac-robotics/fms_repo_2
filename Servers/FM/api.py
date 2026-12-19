"""FM 의 HTTP 입구 (정의서 v5: CF · TK · TC · SD · FL · ST · LQ · CM). Web 서버만 부른다. 판단은 모두 Manager 가 한다."""
from __future__ import annotations

import asyncio
import json
from typing import Annotated, Literal
import re
import sqlite3

import httpx
from fastapi import Body, FastAPI, HTTPException, Path, Query
from starlette.background import BackgroundTask
from fastapi.exceptions import RequestValidationError
from fastapi.responses import JSONResponse, Response, StreamingResponse

from manager import FmError, Manager


SessionKey = Annotated[str, Path(pattern=r"^run_(active|[a-fA-F0-9-]{1,64})$")]   # 딸기 (feature/strawberry_edit)
ObservationKey = Annotated[str, Path(pattern=r"^[a-fA-F0-9]{32}$")]


def make_app(m: Manager, data: dict, cams=None, ai=None, site=None, strawberry=None, strawberry_archive=None) -> FastAPI:
    app = FastAPI(title="FarmMate FM")

    @app.exception_handler(FmError)
    async def _fm_error(_, e: FmError):
        return JSONResponse({"detail": e.detail}, status_code=e.code)

    @app.exception_handler(RequestValidationError)
    async def _bad(_, e):
        return JSONResponse({"detail": "요청 모양이 잘못되었습니다"}, status_code=400)

    @app.get("/config")                                  # CF (지도 그림은 아직 없음)
    def config():
        return {"map": {"width_m": data["size_m"][0], "height_m": data["size_m"][1]}, "locations": data["locations"], "routes": data["routes"], "areas": data.get("areas", {}),
                "robots": [{"id": i, "name": f"mate{i}"} for i in m.robots], "farms": [], "cctvs": [], "battery": {"low": 30, "full": 80}} | (site.config() if site else {})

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
        s = m.state(after)
        if site:
            s["farm"] = site.farm_list()                 # 재배지 온습도 · 지붕 · 에어컨 · 히터 (12-18)
        return s

    @app.post("/farm/{fid}/control")                     # FA: 지붕 · 에어컨 · 히터 수동/자동, 조명 · 서보는 → FC (관리자)
    def farm_control(fid: int, b: dict = Body(...)):
        if b.get("role") != "admin":
            raise FmError(403, "관리자만 할 수 있습니다")
        if not site or fid not in site.farms:
            raise FmError(404, "그런 재배지가 없습니다")
        target, value = b.get("target"), b.get("value")
        if target in ("roof", "ac", "heater"):
            if value not in ("auto", "on", "off"):
                raise FmError(400, "value 는 auto · on · off")
            site.control(fid, target, value, b.get("user_name") or "관리자")
            return {"ok": True}
        if target not in ("light", "servo1", "servo2") or type(value) is not int or not (0 <= value <= (1 if target == "light" else 180)):
            raise FmError(400, "target 은 roof · ac · heater (auto · on · off) · light (0 · 1) · servo1 · servo2 (0 ~ 180)")
        m.driver.farm_command(fid, target, value)
        return {"ok": True}

    @app.get("/logs")                                    # LQ
    def logs(robot_id: int | None = None, task_id: int | None = None, event_type: str | None = None, before: int | None = None,
             since: str | None = Query(None, alias="from"), until: str | None = Query(None, alias="to")):
        return m.log_list(robot_id, task_id, event_type, since, until, before)

    # ---------- 계정 (UserInfo, 웹 서버만 부름. 로그인 확인 · 관리자 화면 작업자 관리) ----------
    BIRTH = re.compile(r"\d{6}")

    def _db():
        if m.db is None:
            raise FmError(503, "DB 없이 켰습니다 (FM_DB)")
        return m.db

    def _name_birth(b, need_both=True):
        name = b.get("nick_name").strip() if isinstance(b.get("nick_name"), str) else ""
        birth = b.get("birth").strip() if isinstance(b.get("birth"), str) else ""
        if need_both and (not name or not BIRTH.fullmatch(birth)):
            raise FmError(400, "이름과 생년월일 6자리를 입력하세요")
        return name, birth

    @app.post("/users/login")                            # 작업자 로그인 확인 (이름 + 생년월일)
    def user_login(b: dict = Body(...)):
        u = _db().login(*_name_birth(b))
        if u is None:
            raise FmError(401, "등록된 작업자가 아닙니다. 관리자에게 등록을 부탁하세요")
        return u

    @app.get("/users")                                   # UL
    def user_list():
        return {"users": _db().users()}

    def _find(uid):
        u = _db().user(uid)
        if u is None:
            raise FmError(404, "없는 작업자입니다")
        return u

    @app.post("/users", status_code=201)                 # UA
    def user_add(b: dict = Body(...)):
        try:
            return _db().add_user(*_name_birth(b))
        except sqlite3.IntegrityError:
            raise FmError(409, "같은 이름 · 생년월일인 작업자가 이미 있습니다")

    @app.patch("/users/{uid}")                           # UM
    def user_change(uid: int, b: dict = Body(...)):
        u = _find(uid)
        name, birth = _name_birth(b, need_both=False)
        if not name and not birth:
            raise FmError(400, "바꿀 값이 없습니다")
        name, birth = name or u["nick_name"], birth or u["birth"]
        if not BIRTH.fullmatch(birth):
            raise FmError(400, "생년월일은 6자리 숫자입니다 (예: 880412)")
        try:
            return _db().change_user(uid, name, birth)
        except sqlite3.IntegrityError:
            raise FmError(409, "같은 이름 · 생년월일인 작업자가 이미 있습니다")

    @app.delete("/users/{uid}", status_code=204)         # UD (기록은 남기고 지운 표시만)
    def user_remove(uid: int):
        _find(uid)
        _db().remove_user(uid)
        return Response(status_code=204)

    @app.get("/history")                                 # 지난 작업 (DB, 최신순)
    def history(limit: int = 50, before: int | None = None):
        return {"tasks": _db().tasks(max(1, min(limit, 200)), before)}

    @app.get("/ai")                                      # AI 서버에 보낸 수 · 실패 수 · 마지막 오류 · 걸린 시간
    def ai_status():
        return ai.status() if ai else {"url": None, "ok": None, "detail": "AI_URL 없이 켬"}

    # ---------- 딸기 검사 (feature/strawberry_edit 12-17 그대로. strawberry = AI 세션 서비스, 12-18 은 아직 None → 저장된 결과 읽기만) ----------
    @app.post('/strawberry/session/start')
    def strawberry_start(payload: dict = Body(...)):
        if strawberry is None: return JSONResponse({'detail':'strawberry service not configured'},status_code=503)
        try: return strawberry.start_session(payload)
        except Exception as exc: return JSONResponse({'detail':str(exc)},status_code=502)

    @app.post('/strawberry/session/stop')
    def strawberry_stop(session_id: str | None = None):
        if strawberry is None: return JSONResponse({'detail':'strawberry service not configured'},status_code=503)
        try: return strawberry.stop_session(session_id) if session_id else strawberry.stop_session()
        except Exception as exc: return JSONResponse({'detail':str(exc)},status_code=502)

    def archived(session):
        return strawberry_archive.get(session) if strawberry_archive else None

    def require_stored(row):
        if row["phase"] != "STORED":
            raise HTTPException(409, "FM에 확정 결과를 저장하는 중입니다")

    @app.get("/strawberry/report")
    def strawberry_report(task_id: int):
        if strawberry_archive is None:
            raise HTTPException(404, "딸기 검사 보고서가 없습니다")
        return strawberry_archive.report(task_id)

    @app.get("/strawberry/report/objects")
    def strawberry_report_objects(task_id: int, limit: Annotated[int, Query(ge=1, le=100)] = 20,
                                  offset: Annotated[int, Query(ge=0)] = 0, rack: str | None = None,
                                  face: str | None = None, unclassified: bool = False, disease: bool = False):
        if strawberry_archive is None:
            raise HTTPException(404, "딸기 검사 보고서가 없습니다")
        return strawberry_archive.report_objects(task_id, limit, offset, rack, face, unclassified, disease)

    @app.get('/strawberry/sessions')
    def strawberry_sessions(task_id: str | None = None):
        local = []
        if strawberry_archive:
            rows = (strawberry_archive.rows("WHERE task_id=?", (task_id,))
                    if task_id is not None else strawberry_archive.rows())
            local = [strawberry_archive.metadata(row) for row in rows]
            if local:
                return {"sessions": local}
        if strawberry is None:
            return {"sessions": []} if strawberry_archive else JSONResponse(
                {'detail': 'strawberry service not configured'}, status_code=503)
        try:
            return strawberry.sessions() if task_id is None else strawberry.sessions(task_id)
        except httpx.HTTPError as exc:
            raise HTTPException(502, "딸기 AI 세션을 조회할 수 없습니다") from exc

    @app.get('/strawberry/sessions/{session}/results')
    def strawberry_results(session: SessionKey, limit: int = 100, offset: int = 0):
        row = archived(session)
        if row:
            require_stored(row)
            try:
                return {"session": session, "results": strawberry_archive.results(row["session_id"], limit, offset)}
            except ValueError as exc:
                raise HTTPException(400, str(exc)) from exc
        if strawberry is None: return JSONResponse({'detail':'strawberry service not configured'},status_code=503)
        try: return strawberry.results(session,limit,offset)
        except Exception as exc: return JSONResponse({'detail':str(exc)},status_code=502)

    def strawberry_read(path, *, media=False, params=None):
        if strawberry is None:
            raise HTTPException(503, "딸기 AI 서버 주소가 설정되지 않았습니다")
        try:
            return strawberry.open_media(path) if media else strawberry.read(path, params=params)
        except httpx.HTTPStatusError as exc:
            status = exc.response.status_code
            if status == 404:
                raise HTTPException(404, "검사 데이터가 아직 없습니다") from exc
            raise HTTPException(502, "딸기 AI 조회에 실패했습니다") from exc
        except (httpx.RequestError, ValueError) as exc:
            raise HTTPException(503, "딸기 AI 서버에 연결할 수 없습니다") from exc

    def strawberry_media(path):
        response = strawberry_read(path, media=True)
        return StreamingResponse(response.iter_raw(), media_type=response.headers.get("content-type"),
                                 headers={"Cache-Control": response.headers.get("cache-control", "no-store")},
                                 background=BackgroundTask(response.close))

    @app.get("/strawberry/health")
    def strawberry_health():
        return strawberry_read("/health")

    @app.get("/strawberry/sessions/{session}/monitor")
    def strawberry_monitor(session: SessionKey, view: Literal["video", "summary"] | None = None):
        row = archived(session)
        if row and view != "video":
            payload = {"session": strawberry_archive.metadata(row),
                       "summary": json.loads(row["summary"]) if row["phase"] == "STORED" else None}
            if view is None:
                payload.update(video={"available": False, "live": False}, recent=[], tracking_count=None)
            return payload
        return strawberry_read(f"/strawberry/sessions/{session}/monitor", params={"view": view} if view else None)

    @app.get("/strawberry/sessions/{session}/objects/{object_uuid}")
    def strawberry_object(session: SessionKey, object_uuid: ObservationKey):
        row = archived(session)
        if row:
            require_stored(row)
            result = strawberry_archive.object(row["session_id"], object_uuid)
            if result is None:
                raise HTTPException(404, "검사 객체가 없습니다")
            return result
        return strawberry_read(f"/strawberry/sessions/{session}/objects/{object_uuid}")

    @app.get("/strawberry/sessions/{session}/preview.mjpg")
    def strawberry_video(session: SessionKey):
        return strawberry_media(f"/strawberry/sessions/{session}/preview.mjpg")

    @app.get("/strawberry/sessions/{session}/crops/{object_uuid}/{observation_id}")
    def strawberry_crop(session: SessionKey, object_uuid: ObservationKey, observation_id: ObservationKey):
        row = archived(session)
        if row:
            require_stored(row)
            png = strawberry_archive.image(row["session_id"], object_uuid, observation_id)
            if png is None:
                raise HTTPException(404, "관측 이미지가 없습니다")
            return Response(png, media_type="image/png", headers={"Cache-Control": "private, max-age=3600"})
        return strawberry_media(f"/strawberry/sessions/{session}/crops/{object_uuid}/{observation_id}")

    # ---------- CCTV 탐지 기록 (CctvEvent, 12-18) ----------
    @app.get("/cctv/alerts")
    def cctv_alerts(limit: int = Query(50, ge=1, le=200), before: int | None = None, camera_id: int | None = None):
        if site is None:
            return {"events": [], "next_before": None}
        try:
            return site.alert_list(limit, before, camera_id)
        except sqlite3.Error:
            return {"events": [], "next_before": None}

    @app.get("/cctv/alerts/{no}/image")
    def cctv_alert_image(no: int):
        img = site.alert_image(no) if site else None
        if img is None:
            return JSONResponse({"detail": "사진이 없습니다"}, status_code=404)
        return Response(img, media_type="image/jpeg", headers={"Cache-Control": "no-cache"})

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

    return app
