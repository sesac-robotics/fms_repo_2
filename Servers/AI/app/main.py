"""HTTP boundary from FM Service to local strawberry and remote follow models."""

import base64
import binascii
import json
import logging
import os
import threading
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Literal

import cv2
import numpy as np
from fastapi import FastAPI, HTTPException, Request
from pydantic import BaseModel, ConfigDict, Field

from .backend import BackendError, call_backend


STRAWBERRY_DIR = Path(__file__).parent / "strawberry"
logger = logging.getLogger("uvicorn.error")


@asynccontextmanager
async def lifespan(app: FastAPI):
    from .strawberry.strawberry_pipeline import StrawberryPipeline

    weights_dir = os.getenv("STRAWBERRY_WEIGHTS_DIR", str(STRAWBERRY_DIR / "weights"))
    config_path = os.getenv("STRAWBERRY_CONFIG", str(STRAWBERRY_DIR / "config_current.json"))
    pipeline = StrawberryPipeline.load(weights_dir, config_path)
    app.state.pipeline = pipeline
    desc = pipeline.describe()
    logger.info(
        "strawberry_pipeline_loaded %s",
        json.dumps(
            {"fruit_model": desc["fruit_model"], "ripeness_model": desc["ripeness_model"], "device": desc["device"]},
            ensure_ascii=False,
        ),
    )
    app.state.inference_lock = threading.Lock()
    try:
        yield
    finally:
        pipeline.close()
        app.state.pipeline = None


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
    """Answer without waiting for the inference lock."""
    return {
        "status": "ok",
        "strawberry_ready": getattr(request.app.state, "pipeline", None) is not None,
        "follow_backend": bool(os.getenv("FOLLOW_AI_URL")),
    }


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
