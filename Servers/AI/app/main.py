"""HTTP boundary from FM Service to local strawberry and remote follow models."""

import asyncio
import base64
import binascii
import json

import cv2
import numpy as np
import os
import sys
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Literal

from fastapi import FastAPI, HTTPException, Request
from fastapi.responses import FileResponse
from pydantic import BaseModel, ConfigDict, Field

from .backend import BackendError, call_backend
from . import results as strawberry_results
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
    engine = EngineProcess([python, str(ROOT / "app" / "strawberry_worker.py")], status, ROOT,
                           timeout=float(os.environ.get("STRAWBERRY_START_TIMEOUT", "120")),
                           shutdown_timeout=float(os.environ.get("STRAWBERRY_SHUTDOWN_TIMEOUT", "45")))
    await asyncio.to_thread(engine.start)
    app.state.engine = engine
    try:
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
    path = Path(os.environ.get("STRAWBERRY_RUNS_DIR", str(ROOT / "runs"))) / "run_active" / "preview.json"
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError) as exc:
        raise HTTPException(404, "Preview not available") from exc


@app.get("/strawberry/preview.jpg")
def strawberry_preview_image():
    path = Path(os.environ.get("STRAWBERRY_RUNS_DIR", str(ROOT / "runs"))) / "run_active" / "preview.jpg"
    if not path.is_file():
        raise HTTPException(404, "Preview not available")
    return FileResponse(path, media_type="image/jpeg", headers={"Cache-Control": "no-store"})


@app.get("/strawberry/sessions")
def strawberry_sessions() -> dict:
    root = Path(os.getenv("STRAWBERRY_RUNS_DIR", "runs"))
    return {"sessions": strawberry_results.sessions(root)}


@app.get("/strawberry/sessions/{session}/results")
def strawberry_session_results(session: str, limit: int = 100, offset: int = 0) -> dict:
    root = Path(os.getenv("STRAWBERRY_RUNS_DIR", "runs"))
    try:
        return {"session": session, "results": strawberry_results.results(root, session, limit, offset)}
    except FileNotFoundError as exc:
        raise HTTPException(404, "Session not found") from exc
    except ValueError as exc:
        raise HTTPException(400, str(exc)) from exc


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
