"""HTTP boundary from FM Service to local strawberry and remote follow models."""

import asyncio
import base64
import binascii
import json
import secrets
import sqlite3

import cv2
import numpy as np
import os
import sys
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Literal

from fastapi import FastAPI, HTTPException, Request
from fastapi.responses import FileResponse, StreamingResponse
from pydantic import BaseModel, ConfigDict, Field

from .backend import BackendError, call_backend
from . import results as strawberry_results
from . import monitoring
from . import archive_cleanup
from .archive_manifest import TOKEN_HEADER
from .engine_process import EngineProcess

ROOT = Path(__file__).resolve().parents[1]

@asynccontextmanager
async def lifespan(app: FastAPI):
    runs = Path(os.environ.get("STRAWBERRY_RUNS_DIR", str(ROOT / "runs"))).expanduser().resolve()
    status = runs / "engine_status.json"
    os.environ["STRAWBERRY_RUNS_DIR"] = str(runs)
    os.environ["STRAWBERRY_STATUS_FILE"] = str(status)
    python = os.environ.get("STRAWBERRY_PYTHON")
    if not python:
        raise RuntimeError("STRAWBERRY_PYTHON must point to the inference environment Python")
    dynamic = os.getenv('STRAWBERRY_DYNAMIC_SESSIONS', '0' if os.getenv('STRAWBERRY_INPUT') else '1')
    worker = 'session_worker.py' if dynamic == '1' else 'strawberry_worker.py'
    engine = EngineProcess([python, str(ROOT / 'app' / worker)], status, ROOT,
                           timeout=float(os.environ.get("STRAWBERRY_START_TIMEOUT", "120")),
                           shutdown_timeout=float(os.environ.get("STRAWBERRY_SHUTDOWN_TIMEOUT", "45")))
    await asyncio.to_thread(engine.start)
    app.state.engine = engine
    try:
        if os.getenv("STRAWBERRY_ARCHIVE_TOKEN"):
            await asyncio.to_thread(archive_cleanup.resume, runs)
        yield
    finally:
        await asyncio.to_thread(engine.stop)
        app.state.engine = None


app = FastAPI(title="FM AI Service", lifespan=lifespan)


class ImageRequest(BaseModel):
    model_config = ConfigDict(extra="allow")
    robot_id: int = Field(gt=0)
    image: str = Field(min_length=1, description="Base64 encoded JPEG")


class RegisterRequest(ImageRequest):
    task_id: int | str


class TrackRequest(ImageRequest):
    person_id: str = Field(min_length=1)


class InspectRequest(ImageRequest):
    camera: Literal["front", "side"]
    task_id: int | str
    location_id: str | None = None


class InspectDetection(BaseModel):
    target: Literal["crop", "facility"]
    kind: str
    disease: str | None = None
    on_fruit: bool | None = None


class InspectCounts(BaseModel):
    fruits: int
    unripe: int
    half_ripe: int | None
    ripe: int
    undetermined: int | None = None
    yolo_ripe: int | None = None
    yolo_unripe: int | None = None


class InspectResponse(BaseModel):
    detections: list[InspectDetection]
    counts: InspectCounts


def backend_config(service: str) -> tuple[str, float]:
    env_name = "FOLLOW_AI_URL"
    url = os.getenv(env_name, "").rstrip("/")
    if not url:
        raise HTTPException(503, f"{env_name} is not configured")
    if not url.startswith(("http://", "https://")):
        raise HTTPException(503, f"{env_name} must be an HTTP URL")
    try:
        timeout = float(os.getenv("AI_BACKEND_TIMEOUT_SECONDS", "10"))
    except ValueError as exc:
        raise HTTPException(503, "Invalid AI_BACKEND_TIMEOUT_SECONDS") from exc
    if timeout <= 0:
        raise HTTPException(503, "AI_BACKEND_TIMEOUT_SECONDS must be positive")
    return url, timeout


async def forward(service: str, path: str, payload: BaseModel) -> dict:
    url, timeout = backend_config(service)
    try:
        return await call_backend(url, path, payload.model_dump(exclude_none=True), timeout)
    except BackendError as exc:
        raise HTTPException(exc.status_code, exc.detail) from exc


@app.get("/health")
async def health(request: Request) -> dict:
    engine = getattr(request.app.state, "engine", None)
    status = engine.status() if engine else {"state": "unavailable"}
    return {"status": "ok" if status.get("state") == "ready" else "degraded",
            "strawberry_ready": status.get("state") == "ready", "strawberry": status,
            "follow_backend": bool(os.getenv("FOLLOW_AI_URL"))}


@app.get("/strawberry/preview")
def strawberry_preview() -> dict:
    path = _preview_directory() / "preview.json"
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError) as exc:
        raise HTTPException(404, "Preview not available") from exc


@app.get("/strawberry/preview.jpg")
def strawberry_preview_image():
    path = _preview_directory() / "preview.jpg"
    if not path.is_file():
        raise HTTPException(404, "Preview not available")
    return FileResponse(path, media_type="image/jpeg", headers={"Cache-Control": "no-store"})


def _preview_directory() -> Path:
    root = Path(os.environ.get("STRAWBERRY_RUNS_DIR", str(ROOT / "runs")))
    try:
        state = json.loads((root / 'engine_status.json').read_text())
        sid = state.get('session_id') or state.get('last_session')
        if isinstance(sid, str) and sid and all(c in '0123456789abcdefABCDEF-' for c in sid):
            return root / ('run_' + sid)
    except (OSError, ValueError):
        pass
    return root / 'run_active'


class SessionStart(BaseModel):
    robot_id: str
    task_id: str | None = None
    session_id: str | None = None
    location_id: str | None = None
    inspection_map: dict | None = None
    input: str = Field(min_length=1)


def archive_authorized(request):
    token = os.getenv("STRAWBERRY_ARCHIVE_TOKEN")
    return bool(token and secrets.compare_digest(request.headers.get(TOKEN_HEADER, "").encode(), token.encode()))


@app.post("/strawberry/session/start")
async def start_session(payload: SessionStart, request: Request):
    engine = getattr(request.app.state, 'engine', None)
    if not engine: raise HTTPException(503, 'engine unavailable')
    try:
        return await asyncio.to_thread(engine.send_command, {
            'action': 'start', **payload.model_dump(), 'archive_managed': archive_authorized(request),
        })
    except ValueError as exc: raise HTTPException(409, str(exc)) from exc
    except (OSError, RuntimeError) as exc: raise HTTPException(503, str(exc)) from exc


@app.post("/strawberry/session/stop")
async def stop_session(request: Request, session_id: str | None = None):
    engine = getattr(request.app.state, 'engine', None)
    if not engine: raise HTTPException(503, 'engine unavailable')
    try: return await asyncio.to_thread(engine.send_command, {'action': 'stop', **({'session_id': session_id} if session_id else {})})
    except ValueError as exc: raise HTTPException(409, str(exc)) from exc
    except (OSError, RuntimeError) as exc: raise HTTPException(503, str(exc)) from exc


@app.get("/strawberry/sessions")
def strawberry_sessions(task_id: str | None = None) -> dict:
    root = Path(os.getenv("STRAWBERRY_RUNS_DIR", "runs"))
    return {"sessions": strawberry_results.sessions(root, task_id=task_id)}


@app.post("/strawberry/sessions/{session_id}/archive-ack")
def strawberry_archive_ack(session_id: str, archived: dict, request: Request):
    if not archive_authorized(request):
        raise HTTPException(403, "Strawberry archive confirmation is not authorized")
    root = Path(os.environ.get("STRAWBERRY_RUNS_DIR", str(ROOT / "runs")))
    try:
        return archive_cleanup.confirm(root, session_id, archived)
    except FileNotFoundError as exc:
        if exc.filename is None:  # The session directory itself is absent.
            raise HTTPException(404, "Session not found") from exc
        raise HTTPException(409, "AI archive source is incomplete") from exc
    except (ValueError, KeyError, TypeError) as exc:
        raise HTTPException(409, str(exc)) from exc
    except (OSError, sqlite3.Error) as exc:
        raise HTTPException(503, "AI archive cleanup is temporarily unavailable") from exc


@app.get("/strawberry/sessions/{session}/results")
def strawberry_session_results(session: str, limit: int = 100, offset: int = 0) -> dict:
    root = Path(os.getenv("STRAWBERRY_RUNS_DIR", "runs"))
    try:
        return {"session": session, "results": strawberry_results.results(root, session, limit, offset)}
    except FileNotFoundError as exc:
        raise HTTPException(404, "Session not found") from exc
    except ValueError as exc:
        raise HTTPException(400, str(exc)) from exc


def monitor_read(session, reader, *args):
    try:
        root = Path(os.getenv("STRAWBERRY_RUNS_DIR", "runs"))
        return reader(monitoring.session_path(root, session), *args)
    except FileNotFoundError as exc:
        raise HTTPException(404, "Inspection data not available") from exc
    except ValueError as exc:
        raise HTTPException(400, str(exc)) from exc
    except (OSError, sqlite3.Error) as exc:
        raise HTTPException(503, "Inspection data temporarily unavailable") from exc


@app.get("/strawberry/sessions/{session}/monitor")
def strawberry_monitor(session: str, view: Literal["video", "summary"] | None = None):
    return monitor_read(session, monitoring.monitor, view)


@app.get("/strawberry/sessions/{session}/objects/{object_uuid}")
def strawberry_object(session: str, object_uuid: str):
    return monitor_read(session, monitoring.object_observations, object_uuid)


@app.get("/strawberry/sessions/{session}/crops/{object_uuid}/{observation_id}")
def strawberry_crop(session: str, object_uuid: str, observation_id: str):
    path = monitor_read(session, monitoring.crop_path, object_uuid, observation_id)
    return FileResponse(path, media_type="image/png", headers={"Cache-Control": "private, max-age=3600"})


@app.get("/strawberry/sessions/{session}/preview.mjpg")
def strawberry_video(session: str):
    def stream(run):
        if (monitoring.read_json(run / "preview.json").get("preview_overlay") not in monitoring.PREVIEW_OVERLAYS
                or not monitoring.file_version(run / "preview.jpg")):
            raise FileNotFoundError("preview.jpg")
        return StreamingResponse(monitoring.preview_stream(run), media_type="multipart/x-mixed-replace; boundary=frame",
                                 headers={"Cache-Control": "no-store"})

    return monitor_read(session, stream)


@app.post("/follow/register")
async def follow_register(request: RegisterRequest) -> dict:
    return await forward("follow", "/follow/register", request)


@app.post("/follow/track")
async def follow_track(request: TrackRequest) -> dict:
    return await forward("follow", "/follow/track", request)


@app.post("/inspect", response_model_exclude_unset=True)
def inspect(request: InspectRequest, http_request: Request) -> InspectResponse:
    state = http_request.app.state
    pipeline = getattr(state, "pipeline", None)
    if pipeline is None:
        raise HTTPException(503, "Strawberry model is not ready")
    raw = "".join(request.image.split(",", 1)[-1].split())
    try:
        jpg = base64.b64decode(raw, validate=True)
        frame = cv2.imdecode(np.frombuffer(jpg, dtype=np.uint8), cv2.IMREAD_COLOR)
    except (binascii.Error, ValueError) as exc:
        raise HTTPException(400, "Invalid base64 JPEG") from exc
    if frame is None:
        raise HTTPException(400, "Invalid JPEG image")
    lock = state.inference_lock
    if not lock.acquire(timeout=0.2):
        raise HTTPException(429, "Strawberry model is busy")
    try:
        try:
            result = pipeline.inspect(
                frame,
                robot_id=request.robot_id,
                task_id=request.task_id,
                camera=request.camera,
            )
        except ValueError as exc:
            raise HTTPException(400, str(exc)) from exc

        return InspectResponse(
            detections=result["detections"],
            counts=InspectCounts.model_validate({"half_ripe": None, **result["counts"]}),
        )
    finally:
        lock.release()
