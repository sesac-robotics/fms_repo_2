"""Local FastAPI transport. A session owns its tracker, target, gallery and observations."""
import asyncio
import base64
from contextlib import asynccontextmanager, contextmanager
import json
import os
from pathlib import Path
import re
import secrets
from threading import Lock, Timer
from time import monotonic
from typing import Literal
from urllib.parse import urlsplit

from fastapi import FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse,HTMLResponse,Response
from pydantic import BaseModel,ConfigDict,Field,model_validator

from .geometry import camera_group
from .pipeline import Models
from .session import Session
from .settings import PACKAGE,RESULTS,ROOT,SOURCE,load_settings,read_yaml
from io_data import DATA,OUT as PHASE4,approved_videos,read_csv


class Register(BaseModel):
    model_config=ConfigDict(extra="forbid")
    source_id: str=Field(min_length=1,max_length=256)
    robot_id: str=Field(pattern=r"^[A-Za-z0-9_-]{1,48}$")
    reuse_seed: bool=False
    managed_by_monitor: bool=False


class Command(BaseModel):
    model_config=ConfigDict(extra="forbid")
    action: Literal["start","pause","step","seek","stop"]
    frame_index: int | None=Field(None,ge=0)


class FollowAction(BaseModel):
    model_config=ConfigDict(extra="forbid")
    action: Literal["start", "stop"]
    expected_sequence: int | None=Field(None,ge=0)


class RobotFollowStatus(BaseModel):
    """Controller state reported in X-Follow-Status on every /follow-input poll.

    operator_sequence is the highest operator_control.sequence the controller has consumed
    (robot_node OperatorControl.sequence). sequence is the earlier name of the same value and
    stays required for controllers that predate operator_sequence; when both are present they
    must agree. Unknown fields and loosely typed values are rejected.
    """
    model_config=ConfigDict(extra="forbid",strict=True)
    instance: str=Field(pattern=r"^[A-Za-z0-9_-]{1,64}$")
    sequence: int=Field(ge=0)
    operator_sequence: int | None=Field(None,ge=0)
    armed: bool
    ready: bool
    reason: str | None=Field(None,max_length=128)
    target_id: int=Field(ge=0)
    lock_generation: int=Field(ge=0)

    @model_validator(mode="after")
    def consistent_sequence(self):
        if self.operator_sequence is None:
            self.operator_sequence=self.sequence
        elif self.operator_sequence!=self.sequence:
            raise ValueError("operator_sequence must equal sequence")
        return self


class DesiredDistance(BaseModel):
    model_config=ConfigDict(extra="forbid")
    desired_distance_m: float=Field(gt=0,allow_inf_nan=False)


class Initialize(BaseModel):
    model_config=ConfigDict(extra="forbid")
    frame_index: int=Field(ge=0)
    detection_index: int=Field(ge=0)


def local_host(host):
    return host.partition(":")[0] in {"127.0.0.1","localhost"}


def local_origin(origin,host):
    return not origin or (urlsplit(origin).scheme in {"http","https"} and urlsplit(origin).netloc==host)


def catalog():
    allowed=approved_videos(DATA/"consented_videos.csv")
    result={}
    for relative in sorted(allowed,key=lambda p:(not p.startswith("dynamic/"),p)):
        path=(SOURCE/relative).resolve()
        if not path.is_relative_to(SOURCE.resolve()) or not path.is_file() or path.suffix!=".mp4":
            continue
        metadata=path.with_suffix(".json")
        group=camera_group(json.loads(metadata.read_text(encoding="utf-8"))) if metadata.is_file() else None
        result[relative]=dict(id=relative,name=relative,mode="offline",value=path,group=group)
    config=os.environ.get("FOLLOW_STREAM_CONFIG")
    if config:
        for source in read_yaml(Path(config)).get("sources",[]):
            identifier=source["id"]
            mode,value=source["mode"],source.get("source")
            if not re.fullmatch(r"[A-Za-z0-9_-]{1,48}",identifier) or identifier in result:
                raise ValueError("Invalid or duplicate configured source ID")
            if mode=="mjpeg_lidar":
                from .sensor_fusion.scan import load_source
                value = load_source(source, Path(config))
            elif mode=="ros":
                names = ("image_topic", "camera_info_topic", "scan_topic", "optical_frame", "base_frame", "scan_frame")
                if any(not isinstance(source.get(name),str) or not source[name] for name in names):
                    raise ValueError("Set all ROS image, CameraInfo, scan and frame identifiers explicitly")
                value = {name:source[name] for name in names}
            elif mode=="usb":
                if type(value) is not int or value<0:
                    raise ValueError("USB source must be a device index")
            else:
                address=urlsplit(value)
                if ((mode=="mjpeg" and address.scheme not in {"http","https"}) or
                        (mode=="rtsp" and address.scheme!="rtsp") or
                        mode not in {"mjpeg","rtsp"} or not address.hostname):
                    raise ValueError("Invalid operator-configured stream")
            result[identifier]=dict(id=identifier,name=source.get("name",identifier),mode=mode,value=value,group=None,
                                    same_camera_profile=source.get("same_camera_profile") is True)
    return result


class Service:
    def __init__(self):
        self.cfg=load_settings()
        self.models=None
        self.lock=Lock()
        self.sessions={}
        self.monitor_connections=set()
        self.follow_controls={}
        reference=PHASE4/"runs"/self.cfg["phase4_run"]/"inputs/target_initialization.csv"
        self.seeds={r["video"]:dict(frame=int(r["initialization_frame"]),bbox=json.loads(r["bbox"]))
                    for r in read_csv(reference)}

    def list_sources(self):
        return [dict(id=s["id"],name=s["name"],mode=s["mode"],reviewed_seed=s["id"] in self.seeds,
                     **({"robot_id":s["value"]["robot_id"]} if s["mode"]=="mjpeg_lidar" else {}))
                for s in catalog().values()]

    def profile(self):
        for manifest in sorted((RESULTS/"runs").glob("*/manifest.json"),reverse=True):
            if json.loads(manifest.read_text())["state"]=="complete":
                path=manifest.parent/"distance_profile.json"
                if path.is_file():
                    return json.loads(path.read_text())
        return None

    def add(self,info):
        source=catalog().get(info.source_id)
        if source is None:
            raise ValueError("Source is outside the operator-configured catalog")
        if source["mode"] in {"ros", "mjpeg_lidar"} and "spatial" not in self.cfg:
            raise ValueError("Select the Phase 8 spatial configuration for sensor input")
        if source["mode"] == "mjpeg_lidar" and source["value"]["robot_id"] != info.robot_id:
            raise ValueError("Robot ID must match the configured sensor source")
        with self.lock:
            if len(self.sessions)>=4 or any(s.robot_id==info.robot_id for s in self.sessions.values()):
                raise ValueError("Stop the previous session or use a different robot ID")
            if self.models is None:
                self.models=Models(self.cfg)
            profile=self.profile()
            group=source["group"]
            compatible=(profile and group and all(group[k]==profile[k] for k in group)) or source.get("same_camera_profile")
            c=dict(self.cfg)
            if not compatible and source["mode"]!="offline":
                c["camera_calibration"]=None
            seed=self.seeds.get(info.source_id) if info.reuse_seed else None
            if c.get("spatial") and source["mode"]!="offline":
                c["camera_calibration"]=None
            if c.get("spatial") and source["mode"]=="offline":
                case = Path(info.source_id).parent.name if info.source_id.startswith("dynamic/") else "negative"
                review = ROOT/"results/person_following/control_interface/loss_review.json"
                source = dict(source, loss_review=json.loads(review.read_text()).get(case, []) if review.is_file() else [])
            key=secrets.token_urlsafe(18)
            session=Session(self.models,c,source,info.robot_id,profile if compatible else None,seed)
            self.sessions[key]=session
            if info.managed_by_monitor:
                deadline=Timer(10, self.remove, args=(key,session), kwargs={"unattached_only":True})
                deadline.daemon=True
                deadline.start()
            return key

    def get(self,key):
        with self.lock:
            if key not in self.sessions:
                raise HTTPException(404,"Unknown session")
            session=self.sessions[key]
        if session.source["mode"]=="offline" and session.source["id"] not in approved_videos(DATA/"consented_videos.csv"):
            self.remove(key,session)
            raise HTTPException(403,"Source consent is no longer active")
        return session

    def attach_monitor(self,key,session):
        with self.lock:
            if self.sessions.get(key) is not session or key in self.monitor_connections:
                return False
            self.monitor_connections.add(key)
            return True

    def remove(self,key,session,*,unattached_only=False):
        with self.lock:
            if self.sessions.get(key) is not session:
                return
            if unattached_only and key in self.monitor_connections:
                return
            if not session.stopped:
                session.command("stop")
            self.sessions.pop(key)
            self.monitor_connections.discard(key)
            self.follow_controls.pop(key,None)


service=Service()
token=secrets.token_urlsafe(32)


@asynccontextmanager
async def lifespan(_app):
    yield
    for key,session in list(service.sessions.items()):
        service.remove(key,session)


app=FastAPI(title="Person Following local monitor",lifespan=lifespan)


@app.middleware("http")
async def authorize(request:Request,call_next):
    host=request.headers.get("host","")
    if not local_host(host) or not local_origin(request.headers.get("origin"),host):
        return Response(status_code=403)
    if request.method not in {"GET","HEAD"} and not secrets.compare_digest(request.headers.get("X-Follow-Token",""),token):
        return Response(status_code=403)
    result=await call_next(request)
    result.headers["Cache-Control"]="no-store"
    result.headers["X-Content-Type-Options"]="nosniff"
    return result


@app.get("/",response_class=HTMLResponse)
def index():
    return (PACKAGE/"monitor.html").read_text(encoding="utf-8").replace("__TOKEN__",token)


@app.get("/monitor.js")
def javascript():
    return Response((PACKAGE/"monitor.js").read_bytes(),media_type="text/javascript")


COMPARISONS = ROOT / "results/reid/event_driven/videos"


def comparison_catalog():
    index = COMPARISONS / "index.json"
    if not index.is_file():
        return {}
    approved = approved_videos(DATA / "consented_videos.csv")
    return {case: item for case, item in json.loads(index.read_text()).items()
            if case in {"crossing", "reappearance"} and item["source"] in approved
            and (COMPARISONS / (case+".mp4")).is_file()}


@app.get("/api/comparisons")
def comparisons():
    return [dict(scenario=case, policy=item["policy"], fps=item["fps"]) for case, item in comparison_catalog().items()]


@app.get("/api/comparisons/{scenario}")
def comparison_video(scenario: str):
    if scenario not in comparison_catalog():
        raise HTTPException(404, "Comparison video is unavailable")
    return FileResponse(COMPARISONS / (scenario+".mp4"), media_type="video/mp4")


@app.get("/health")
def health():
    return {"status":"running","interface":"person-following","api":"FastAPI"}


@app.get("/api/catalog")
def sources():
    return service.list_sources()


@app.post("/api/sessions")
def register(info:Register):
    try:
        return {"session_id":service.add(info)}
    except (ValueError,OSError,RuntimeError) as error:
        raise HTTPException(409,str(error)) from error


@app.post("/api/sessions/{key}/command")
def command(key:str,info:Command):
    s=service.get(key)
    try:
        if info.action=="stop":
            service.remove(key,s)
        else:
            if info.action!="start" and s.source["mode"]=="mjpeg_lidar":
                with follow_barrier(key,s):
                    s.command(info.action,info.frame_index)
            else:
                s.command(info.action,info.frame_index)
    except ValueError as error:
        raise HTTPException(409,str(error)) from error
    return {"accepted":info.action}


@app.post("/api/sessions/{key}/target")
def initialize(key:str,info:Initialize):
    try:
        service.get(key).initialize(info.frame_index,info.detection_index)
    except ValueError as error:
        raise HTTPException(409,str(error)) from error
    return {"accepted":"target"}


@app.get("/api/target-information/schema")
def target_schema():
    path = PACKAGE/"target_information.schema.json"
    return FileResponse(path, media_type="application/schema+json")


@app.post("/api/sessions/{key}/target/reset")
def reset_target(key:str):
    session=service.get(key)
    if session.source["mode"]!="mjpeg_lidar":
        raise HTTPException(409,"Live robot session required")
    try:
        with follow_barrier(key,session):
            session.reset_target()
    except ValueError as error:
        raise HTTPException(409,str(error)) from error
    return {"accepted":"reset_target"}


@app.post("/api/sessions/{key}/settings")
def set_target_distance(key:str, info:DesiredDistance):
    try:
        service.get(key).set_desired_distance(info.desired_distance_m)
    except ValueError as error:
        raise HTTPException(409,str(error)) from error
    return {"desired_distance_m":info.desired_distance_m}


@app.get("/api/sessions/{key}/latest")
def latest(key:str):
    return service.get(key).snapshot()[0]


@app.get("/api/sessions/{key}/follow-input")
def follow_input(key: str, request: Request):
    session = service.get(key)
    if session.source["mode"] != "mjpeg_lidar":
        raise HTTPException(409, "Following requires a live camera–LiDAR session")
    observation = session.snapshot(follow_input=True)
    report = request.headers.get("X-Follow-Status")
    if report:
        try:
            if len(report)>1024:
                raise ValueError("Oversized status")
            status = RobotFollowStatus.model_validate_json(report).model_dump()
        except ValueError as error:
            raise HTTPException(400,"Invalid robot control status") from error
        with service.lock:
            state = follow_control_record(key, session)
            if status["operator_sequence"] > state["sequence"]:
                raise HTTPException(409,"Robot reported an operator request this session never issued")
            previous = state.get("robot")
            if previous and previous["instance"] != status["instance"]:
                state.update(action="stop", sequence=state["sequence"]+1, issued_at=monotonic())
            state.update(robot=status, reported_at=monotonic())
    with service.lock:
        state=follow_control_record(key, session)
        observation["operator_control"] = dict(sequence=state["sequence"], action=state["action"],
            age_ms=(monotonic()-state["issued_at"])*1000,
            instance=state.get("instance"), target_id=state.get("target_id"),
            lock_generation=state.get("lock_generation"))
    return observation


def follow_control_record(key, session):
    # Caller holds service.lock. Requests are session-scoped and start stopped. Only a session that
    # is still registered gets a record: one created after service.remove would outlive it (PF-20).
    if service.sessions.get(key) is not session:
        raise HTTPException(404,"Unknown session")
    return service.follow_controls.setdefault(key,dict(sequence=0,action="stop",issued_at=monotonic(),
                                                       barrier_epoch=0,barriers=0))


@contextmanager
def follow_barrier(key, session):
    """Revoke operator control and refuse start while the target or playback changes (PF-19).

    The stop and the barrier are set in one service.lock section, before the session work that
    waits on pipeline_lock, so no start can be accepted between them. A start must also have taken
    its observation after the last barrier began (see following_action), so a snapshot from before
    a reset can never authorize the robot afterwards.
    """
    with service.lock:
        state=follow_control_record(key, session)
        state.update(sequence=state["sequence"]+1, action="stop", issued_at=monotonic(),
                     barrier_epoch=state["barrier_epoch"]+1, barriers=state["barriers"]+1)
    try:
        yield
    finally:
        with service.lock:
            if service.sessions.get(key) is session and key in service.follow_controls:
                service.follow_controls[key]["barriers"]-=1


def follow_control_view(key, session):
    with service.lock:
        state=follow_control_record(key, session)
        robot=state.get("robot")
        connected=robot is not None and monotonic()-state.get("reported_at",0)<0.5
        return dict(sequence=state["sequence"], requested=state["action"], connected=connected,
                    robot=robot if connected else None,
                    acknowledged=bool(connected and robot["operator_sequence"]==state["sequence"]))


@app.get("/api/sessions/{key}/following")
def following_status(key: str):
    return follow_control_view(key, service.get(key))


@app.post("/api/sessions/{key}/following")
def following_action(key: str, info: FollowAction):
    session=service.get(key)
    if session.source["mode"]!="mjpeg_lidar":
        raise HTTPException(409,"Live robot session required")
    with service.lock:
        state=follow_control_record(key, session)
        if info.action=="start" and state["barriers"]:
            raise HTTPException(409,RESET_IN_PROGRESS)
        epoch=state["barrier_epoch"]
    observation=session.snapshot(follow_input=True)
    with service.lock:
        state=follow_control_record(key, session)
        robot=state.get("robot")
        if info.action=="start":
            if state["barriers"] or state["barrier_epoch"]!=epoch:
                # A reset or pause began after this observation was taken (PF-19).
                raise HTTPException(409,RESET_IN_PROGRESS)
            if info.expected_sequence!=state["sequence"]:
                raise HTTPException(409,"제어 상태가 변경됐습니다. 최신 상태에서 다시 시작하세요.")
            if (robot is None or monotonic()-state.get("reported_at",0)>=0.5
                    or not robot["ready"] or robot["armed"]):
                raise HTTPException(409,"로봇 연결과 안전 준비 상태를 확인하세요.")
            if robot["operator_sequence"]!=state["sequence"]:
                # Re-authorization must follow a request the controller has already consumed.
                raise HTTPException(409,"로봇이 이전 제어 요청을 아직 확인하지 않았습니다.")
            if (not observation.get("target_locked") or not observation.get("target_visible")
                    or observation.get("target_state")!="TRACKING"
                    or observation.get("track_id")!=robot["target_id"]
                    or observation.get("lock_generation")!=robot["lock_generation"]):
                raise HTTPException(409,"현재 잠금 대상과 로봇의 연결 대상을 확인하세요.")
        state.update(sequence=state["sequence"]+1,action=info.action,issued_at=monotonic(),
                     instance=robot["instance"] if robot else None,
                     target_id=observation.get("track_id"),lock_generation=observation.get("lock_generation"))
    return follow_control_view(key, session)


RESET_IN_PROGRESS="대상 재설정 또는 일시정지가 진행 중입니다. 새 대상을 잠근 뒤 다시 시작하세요."


@app.get("/api/sessions/{key}/preview")
def preview(key:str):
    _,jpeg=service.get(key).snapshot()
    return Response(jpeg,media_type="image/jpeg") if jpeg else Response(status_code=204)


@app.websocket("/api/sessions/{key}/ws")
async def telemetry(websocket:WebSocket,key:str):
    host=websocket.headers.get("host","")
    if (not local_host(host) or not local_origin(websocket.headers.get("origin"),host) or
            not secrets.compare_digest(websocket.query_params.get("token",""),token)):
        await websocket.close(code=1008)
        return
    try:
        session=service.get(key)
    except HTTPException:
        await websocket.close(code=1008)
        return
    is_monitor=websocket.query_params.get("monitor")=="1"
    if is_monitor and not service.attach_monitor(key,session):
        await websocket.close(code=1008)
        return
    prior=None
    next_update = 0.
    try:
        await websocket.accept()
        while True:
            snapshot,jpeg=session.snapshot(raw=websocket.query_params.get("raw")=="1")
            if session.source["mode"]=="offline" and session.source["id"] not in approved_videos(DATA/"consented_videos.csv"):
                service.remove(key,session)
                await websocket.close(code=1008)
                return
            observation = snapshot["telemetry"] or {}
            safety = observation.get("vision_safety") or {}
            changes=(safety.get("scan_header_ns"), safety.get("following_intent"), safety.get("safety_reason"),
                     snapshot["revision"],observation.get("stale"),observation.get("distance_valid"),
                     observation.get("control_input_valid"), observation.get("sensor_sync_valid"),
                     observation.get("fusion_reason"))
            now = monotonic()
            if changes!=prior or snapshot["source_mode"]=="mjpeg_lidar" and now >= next_update:
                if changes!=prior and jpeg and websocket.query_params.get("preview")=="1":
                    snapshot["preview_jpeg"]=base64.b64encode(jpeg).decode()
                await websocket.send_json(snapshot)
                prior=changes
                next_update = now+1.
            if snapshot["stopped"]:
                await websocket.close()
                return
            try:
                message=await asyncio.wait_for(websocket.receive(),.025)
                if message["type"]=="websocket.disconnect":
                    return
            except asyncio.TimeoutError:
                continue
    except (WebSocketDisconnect,RuntimeError):
        return
    finally:
        if is_monitor:
            service.remove(key,session)


class DiagnosticROI(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)
    box: tuple[float, float, float, float]
    compare_ai: bool = False
    confidence_sweep: bool = False
    tracking_threshold: float | None = None
    other_box: tuple[float, float, float, float] | None = None
    reference_m: float = Field(default=1.0, gt=0, le=20)


diagnostic_lock = Lock()


def diagnostic_source():
    return next((item["value"] for item in catalog().values()
                 if item["mode"] == "mjpeg_lidar" and item["value"]["robot_id"] == "mate1"), None)


@app.get("/diagnostic", response_class=HTMLResponse)
def diagnostic_page():
    return (PACKAGE/"sensor_fusion/diagnostic.html").read_text(encoding="utf-8").replace("__TOKEN__", token)


@app.get("/diagnostic/frame")
def diagnostic_frame():
    from urllib.request import urlopen
    from .sensor_fusion.mjpeg import parts

    source = diagnostic_source()
    if source is None:
        raise HTTPException(503, "mate1 source unavailable")
    try:
        with urlopen(source["camera_url"], timeout=2) as response:
            _, jpeg = next(parts(response))
    except (OSError, ValueError, StopIteration):
        raise HTTPException(503, "mate1 frame unavailable") from None
    return Response(jpeg, media_type="image/jpeg")


@app.post("/diagnostic/measure")
def diagnostic_measure(roi: DiagnosticROI):
    from .sensor_fusion.diagnostics import measure
    from .sensor_fusion.confidence_sweep import THRESHOLDS, run
    from .sensor_fusion.fusion import Calibration

    source = diagnostic_source()
    if source is None:
        raise HTTPException(503, "mate1 source unavailable")
    calibration = Calibration(source["calibration_yaml"])
    x1, y1, x2, y2 = roi.box
    if not (0 <= x1 < x2 <= calibration.width and 0 <= y1 < y2 <= calibration.height):
        raise HTTPException(422, "ROI outside the calibrated image")
    if roi.other_box is not None:
        ax, ay, bx, by = roi.other_box
        if not (0 <= ax < bx <= calibration.width and 0 <= ay < by <= calibration.height):
            raise HTTPException(422, "Second ROI outside the calibrated image")
    if roi.tracking_threshold is not None and roi.tracking_threshold not in THRESHOLDS:
        raise HTTPException(422, "Unsupported diagnostic confidence")
    if not diagnostic_lock.acquire(blocking=False):
        raise HTTPException(409, "Measurement already running")
    try:
        models = None
        if roi.compare_ai or roi.confidence_sweep:
            with service.lock:
                if service.models is None:
                    service.models = Models(service.cfg)
                models = service.models
        if roi.confidence_sweep:
            return run(source, service.cfg, roi.box, models, roi.tracking_threshold, roi.other_box, roi.reference_m)
        return measure(source, service.cfg, roi.box, models)
    finally:
        diagnostic_lock.release()
