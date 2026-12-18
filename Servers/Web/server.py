#!/usr/bin/env python3
"""Web 서버: 화면 파일 · 로그인과 계정 · /api 를 FM 에 중계. 자세한 것은 README.md"""
import hashlib
import json
import os
import re
import secrets
import sqlite3
import threading
import time
from pathlib import Path
from typing import Annotated, Literal

import httpx
from fastapi import FastAPI, Path as RoutePath, Request
from fastapi.responses import FileResponse, JSONResponse, RedirectResponse, Response, StreamingResponse
from starlette.background import BackgroundTask

_HERE = Path(__file__).resolve().parent
if (_HERE.parent / "gui_v4").is_dir():                       # 예전 배치 (gui_v4 한 폴더)
    PAGES, ASSETS = [_HERE.parent / "gui_v4"], _HERE.parent / "gui_v4"
else:                                                        # GUI/Admin · GUI/User 화면, GUI/common 공용
    _G = Path(os.environ.get("GUI_DIR") or _HERE.parents[1] / "GUI")
    PAGES, ASSETS = [_G / "Admin", _G / "User"], _G / "common"
MAP_DIR = Path(os.environ["MAP_DIR"]) if os.environ.get("MAP_DIR") else None   # 다른 지도: farm_data.js · 지도 그림 (예: 실제 코스)
BIRTH = re.compile(r"[0-9]{6}")
DAYS30, HOURS12 = 30 * 86400, 12 * 3600
NO_CAMERA = ('<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 640 480"><rect width="640" height="480" fill="#eef1ef"/>'
             '<text x="320" y="250" font-size="28" text-anchor="middle" fill="#6b756f" font-family="sans-serif">영상 없음</text></svg>')


SESSION_KEY = Annotated[str, RoutePath(pattern=r"^run_(active|[a-fA-F0-9-]{1,64})$")]   # 딸기 (feature/strawberry_edit)
OBSERVATION_KEY = Annotated[str, RoutePath(pattern=r"^[a-fA-F0-9]{32}$")]


class WebError(Exception):
    def __init__(self, code, detail):
        self.code, self.detail = code, detail


class Accounts:
    """로그인 기록(출입증)만. 작업자 계정은 관제 DB(UserInfo)에 있고 FM 에 묻는다 (12-16). 출입증은 값 그대로가 아니라 해시로 저장한다."""

    def __init__(self, path):
        self.lock = threading.Lock()
        self.db = sqlite3.connect(path, check_same_thread=False)
        self.db.executescript("""
          CREATE TABLE IF NOT EXISTS session(sid TEXT PRIMARY KEY, user_id INTEGER NOT NULL, nick_name TEXT NOT NULL, role TEXT NOT NULL, until REAL NOT NULL);""")
        self.db.commit()                                 # (예전 user 표가 남아 있으면 FM 이 처음 켤 때 관제 DB 로 옮겨 감)

    def q(self, sql, *a):
        with self.lock:
            cur = self.db.execute(sql, a)
            rows = cur.fetchall()
            self.db.commit()
            return rows, cur

    @staticmethod
    def _h(sid):
        return hashlib.sha256(sid.encode()).hexdigest()

    def open(self, uid, name, role, seconds):
        sid = secrets.token_urlsafe(32)
        self.q("DELETE FROM session WHERE until < ?", time.time())
        self.q("INSERT INTO session VALUES(?,?,?,?,?)", self._h(sid), uid, name, role, time.time() + seconds)
        return sid

    def who(self, sid):
        rows, _ = self.q("SELECT user_id, nick_name, role FROM session WHERE sid = ? AND until > ?", self._h(sid or ""), time.time())
        return dict(zip(("user_id", "nick_name", "role"), rows[0])) if rows else None

    def close(self, sid):
        self.q("DELETE FROM session WHERE sid = ?", self._h(sid or ""))


def make_app(db_path, admin_key, transport=None, fm_port=8100):
    acc = Accounts(db_path)
    fm = httpx.AsyncClient(base_url=f"http://127.0.0.1:{fm_port}", timeout=5.0, transport=transport)
    app = FastAPI(title="FarmMate Web", docs_url=None, redoc_url=None, openapi_url=None)

    @app.exception_handler(WebError)
    async def _err(_, e):
        return JSONResponse({"detail": e.detail}, e.code)

    def need(req, admin=False):
        me = acc.who(req.cookies.get("sid"))
        if me is None:
            raise WebError(401, "먼저 로그인하세요")
        if admin and me["role"] != "admin":
            raise WebError(403, "관리자만 할 수 있습니다")
        return me

    async def body(req):
        if req.headers.get("content-type", "").split(";")[0].strip() != "application/json":    # 다른 사이트의 폼이 몰래 보내는 것을 막음
            raise WebError(400, "JSON 으로 보내세요")
        try:
            b = json.loads(await req.body())
        except ValueError:
            b = None
        if not isinstance(b, dict):
            raise WebError(400, "요청 모양이 잘못되었습니다")
        return b

    def text(b, k):
        return b[k].strip() if isinstance(b.get(k), str) else ""

    def let_in(uid, name, role, seconds, keep):
        r = JSONResponse({"user_id": uid, "nick_name": name, "role": role})
        r.set_cookie("sid", acc.open(uid, name, role, seconds), max_age=seconds if keep else None, httponly=True, samesite="lax", path="/")
        return r

    # ---------- 로그인 ----------
    @app.post("/login")                                  # LG
    async def login(req: Request):
        b = await body(req)
        name, birth = text(b, "nick_name"), text(b, "birth")
        if not name or not BIRTH.fullmatch(birth):
            raise WebError(400, "이름과 생년월일 6자리를 입력하세요")
        u = await ask("POST", "/users/login", {"nick_name": name, "birth": birth})
        return let_in(u["user_id"], u["nick_name"], "worker", DAYS30 if b.get("remember") is True else HOURS12, b.get("remember") is True)

    @app.post("/login/admin")                            # LA
    async def login_admin(req: Request):
        b = await body(req)
        name, key = text(b, "nick_name"), b.get("key")
        if not name or not isinstance(key, str) or not key:
            raise WebError(400, "이름과 관리자 키를 입력하세요")
        if not secrets.compare_digest(key.encode(), admin_key.encode()):
            raise WebError(401, "관리자 키가 틀립니다")
        return let_in(1, name, "admin", HOURS12, True)

    @app.post("/logout", status_code=204)                # LO
    async def logout(req: Request):
        await body(req)
        acc.close(req.cookies.get("sid"))
        r = Response(status_code=204)
        r.delete_cookie("sid", path="/")
        return r

    @app.get("/me")                                      # MI
    async def me(req: Request):
        return need(req)

    # ---------- 작업자 계정 (관리자) → 관제 DB (FM /users) ----------
    async def ask(method, path, data=None):
        """FM 에 물어 JSON 을 돌려줌. FM 이 거절하면 그 이유 그대로 (WebError)"""
        try:
            r = await fm.request(method, path, json=data)
        except httpx.HTTPError:
            raise WebError(503, "관제 서버(FM)에 연결할 수 없습니다")
        if r.status_code == 204:
            return None
        try:
            out = r.json()
        except ValueError:
            raise WebError(502, "관제 서버(FM) 답이 이상합니다")
        if r.status_code >= 400:
            raise WebError(r.status_code, out.get("detail", "관제 서버(FM) 오류") if isinstance(out, dict) else "관제 서버(FM) 오류")
        return out

    @app.get("/users")                                   # UL
    async def users(req: Request):
        need(req, admin=True)
        return await ask("GET", "/users")

    @app.post("/users", status_code=201)                 # UA
    async def add(req: Request):
        need(req, admin=True)
        b = await body(req)
        return await ask("POST", "/users", {"nick_name": text(b, "nick_name"), "birth": text(b, "birth")})

    @app.patch("/users/{uid}")                           # UM
    async def change(uid: int, req: Request):
        need(req, admin=True)
        b = await body(req)
        return await ask("PATCH", f"/users/{uid}", {"nick_name": text(b, "nick_name"), "birth": text(b, "birth")})

    @app.delete("/users/{uid}", status_code=204)         # UD
    async def remove(uid: int, req: Request):
        need(req, admin=True)
        await ask("DELETE", f"/users/{uid}")
        acc.q("DELETE FROM session WHERE user_id = ?", uid)
        return Response(status_code=204)

    @app.get("/api/history")                             # 지난 작업 (관리자, 관제 DB)
    async def history(req: Request, limit: int = 50, before: int | None = None):
        need(req, admin=True)
        return await relay("GET", "/history", params={"limit": limit, **({"before": before} if before else {})})

    # ---------- FM 에 중계 ----------
    async def relay(method, path, params=None, data=None, extra=None):
        try:
            r = await fm.request(method, path, params=params, json=data)
            out = r.json()
        except (httpx.HTTPError, ValueError):
            return JSONResponse({"detail": "관제 서버(FM)에 연결할 수 없습니다", "fm_ok": False}, 503)
        return JSONResponse({**out, **extra} if extra and r.status_code == 200 else out, r.status_code)

    def person(me):
        return {"user": me["user_id"], "user_name": me["nick_name"], "role": me["role"]}

    @app.get("/api/config")                              # CF
    async def config(req: Request):
        need(req)
        return await relay("GET", "/config")

    @app.get("/api/state")                               # ST
    async def state(req: Request, after: int = 0):
        need(req)
        return await relay("GET", "/state", {"after": after}, extra={"fm_ok": True})

    @app.get("/api/logs")                                # LQ
    async def logs(req: Request):
        need(req, admin=True)
        return await relay("GET", "/logs", dict(req.query_params))

    async def send(req, path):
        me = need(req)
        return await relay("POST", path, data={**await body(req), **person(me)})       # 브라우저가 보낸 사람 · 역할은 덮어쓴다

    @app.post("/api/tasks")                              # TK
    async def tk(req: Request):
        return await send(req, "/tasks")

    @app.post("/api/robots/{rid}/home")                  # RC 충전소로 복귀 (관리자) [시험용 TEST-RECALL, 시험 끝나면 지우기]
    async def rc(rid: int, req: Request):
        return await send(req, f"/robots/{rid}/home")

    @app.post("/api/tasks/{tid}/stop_done")              # SD
    async def sd(tid: int, req: Request):
        return await send(req, f"/tasks/{tid}/stop_done")

    @app.post("/api/tasks/{tid}/follow")                 # FL
    async def fl(tid: int, req: Request):
        return await send(req, f"/tasks/{tid}/follow")

    @app.post("/api/farm/{fid}/control")                 # FA 재배지 지붕 · 에어컨 · 히터 수동/자동 · 조명 · 서보 (관리자)
    async def fa(fid: int, req: Request):
        me = need(req, admin=True)
        return await relay("POST", f"/farm/{fid}/control", data={**await body(req), **person(me)})

    @app.delete("/api/tasks/{tid}")                      # TC
    async def tc(tid: int, req: Request):
        me = need(req)
        return await relay("DELETE", f"/tasks/{tid}", {"user": me["user_id"], "role": me["role"]})

    # ---------- 딸기 검사 (feature/strawberry_edit 12-17 그대로) ----------
    @app.get("/api/strawberry/{view}")
    async def strawberry_listing(view: Literal["health", "sessions", "report"], req: Request):
        need(req, admin=True)
        return await relay("GET", f"/strawberry/{view}", dict(req.query_params))

    @app.get("/api/strawberry/report/objects")
    async def strawberry_report_objects(req: Request):
        need(req, admin=True)
        return await relay("GET", "/strawberry/report/objects", dict(req.query_params))

    @app.get("/api/strawberry/sessions/{session}/{view}")
    async def strawberry_session(req: Request, view: Literal["monitor", "results", "preview.mjpg"],
                                 session: SESSION_KEY):
        need(req, admin=True)
        path = f"/strawberry/sessions/{session}/{view}"
        if view == "preview.mjpg":
            return await strawberry_media(path)
        return await relay("GET", path, dict(req.query_params))

    @app.get("/api/strawberry/sessions/{session}/objects/{object_uuid}")
    async def strawberry_object(req: Request, session: SESSION_KEY, object_uuid: OBSERVATION_KEY):
        need(req, admin=True)
        return await relay("GET", f"/strawberry/sessions/{session}/objects/{object_uuid}")

    @app.get("/api/strawberry/sessions/{session}/crops/{object_uuid}/{observation_id}")
    async def strawberry_crop(req: Request, session: SESSION_KEY, object_uuid: OBSERVATION_KEY,
                              observation_id: OBSERVATION_KEY):
        need(req, admin=True)
        return await strawberry_media(f"/strawberry/sessions/{session}/crops/{object_uuid}/{observation_id}")

    async def strawberry_media(path):
        try:
            response = await fm.send(fm.build_request("GET", path, timeout=httpx.Timeout(6.0)), stream=True)
        except httpx.RequestError as exc:
            raise WebError(503, "딸기 영상에 연결할 수 없습니다") from exc
        if response.status_code != 200:
            await response.aclose()
            raise WebError(response.status_code, "딸기 영상이나 크롭을 조회할 수 없습니다")
        return StreamingResponse(response.aiter_raw(), media_type=response.headers.get("content-type"),
                                 headers={"Cache-Control": response.headers.get("cache-control", "no-store")},
                                 background=BackgroundTask(response.aclose))

    @app.get("/api/cctv/alerts")                         # CCTV 탐지 기록 (관리자)
    async def cctv_alerts(req: Request):
        need(req, admin=True)
        return await relay("GET", "/cctv/alerts", dict(req.query_params))

    @app.get("/api/cctv/alerts/{no}/image")              # 탐지 순간 사진 (관리자)
    async def cctv_alert_image(no: int, req: Request):
        need(req, admin=True)
        try:
            r = await fm.get(f"/cctv/alerts/{no}/image")
        except httpx.HTTPError:
            return JSONResponse({"detail": "관제 서버(FM)에 연결할 수 없습니다"}, 503)
        if r.status_code != 200:
            return JSONResponse({"detail": "사진이 없습니다"}, r.status_code)
        return Response(r.content, media_type="image/jpeg", headers={"Cache-Control": "no-cache"})

    @app.get("/camera/{kind}/{cid}")                     # CM: FM 의 MJPEG 를 그대로 흘려보냄, 영상이 없으면 안내 그림
    async def camera(kind: str, cid: int, req: Request):
        need(req)
        try:
            r = await fm.send(fm.build_request("GET", f"/camera/{kind}/{cid}", timeout=httpx.Timeout(5.0, read=5.0)), stream=True)
        except httpx.HTTPError:
            r = None
        if r is None or r.status_code != 200:
            if r is not None:
                await r.aclose()
            return Response(NO_CAMERA, media_type="image/svg+xml", headers={"Cache-Control": "no-store"})
        return StreamingResponse(r.aiter_raw(), media_type=r.headers.get("content-type"), background=BackgroundTask(r.aclose))

    # ---------- 화면 파일 ----------
    @app.get("/")
    async def root():
        return RedirectResponse("/index.html?server=1")

    @app.get("/{path:path}")
    async def page(path: str):
        if MAP_DIR and (path == "js/farm_data.js" or path.startswith("map/")):
            f = (MAP_DIR / ("farm_data.js" if path.startswith("js/") else path[4:])).resolve()
            if f.is_file() and f.parent == MAP_DIR.resolve():
                return FileResponse(f, headers={"Cache-Control": "no-cache"})
        for f in [(d / path).resolve() for d in PAGES] + [(ASSETS / path).resolve()]:
            page_ok = f.suffix == ".html" and f.parent in PAGES
            asset_ok = f.is_relative_to(ASSETS) and f.relative_to(ASSETS).parts[0] in ("js", "css", "fonts")
            if f.is_file() and (page_ok or asset_ok):
                return FileResponse(f, headers={"Cache-Control": "no-cache"})
        raise WebError(404, "없는 주소입니다")

    return app


if __name__ == "__main__":
    import uvicorn
    db = os.environ.get("WEB_DB") or str(Path(__file__).resolve().parent / "web.db")
    uvicorn.run(make_app(db, os.environ.get("ADMIN_KEY", "farm-2026"), fm_port=int(os.environ.get("FM_PORT", 8100))),
                host=os.environ.get("WEB_HOST", "127.0.0.1"), port=int(os.environ.get("WEB_PORT", 8000)), log_level="warning")
