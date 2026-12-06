"""Shared offline/live inference, target lock and frame telemetry."""
import os
from collections import deque
from math import atan2, degrees, hypot
from threading import Lock
from time import monotonic,perf_counter

os.environ.setdefault("OMP_NUM_THREADS","1")
os.environ.setdefault("MKL_NUM_THREADS","1")
os.environ["HF_HUB_OFFLINE"]="1"

import cv2
import numpy as np

from .control import CURRENT, LossAnalyzer, controls
from .lidar import CameraLidarEstimator
from .detector import Detector
from .geometry import Camera,Distance,DistanceEstimator,Motion,loss
from .settings import ROOT,read_yaml
from io_data import tracker_settings
from pipeline import Encoder, Target
from .reid_policy import AppearanceGate, AppearancePolicy, GatedDeepOCSORT
from review_groups import overlap


def fusion_rivals(detections, selected, track_ids):
    if selected is None:
        return []
    target = next(d for d in detections if d["index"] == selected["detection_index"])
    return [d["bbox"] for d in detections if d["index"] != target["index"]
            and (track_ids.get(d["index"]) is not None or overlap(target["bbox"], d["bbox"]) < .95)]


class Models:
    def __init__(self,cfg):
        self.cfg=cfg
        self.lock=Lock()
        self.detector=Detector(cfg["detector"],cfg["device"])
        self.encoder = None
        self.forward_calls = 0
        if AppearancePolicy(**cfg.get("reid_execution", {})).mode == "tracking_only":
            import torch

            torch.backends.cuda.matmul.allow_tf32 = False
            torch.backends.cudnn.allow_tf32 = False
        else:
            self.encoder = Encoder(cfg["reid"], cfg["device"])
            self.encoder.model.register_forward_pre_hook(self.count_forward)

    def count_forward(self, _model, _inputs):
        self.forward_calls += 1

    def detect(self, frame):
        with self.lock:
            return self.detector.frame(frame)

    def encode(self, frame, detections):
        if self.encoder is None or not detections:
            return None, dict(reid_ms=0., reid_forward_ms=0., reid_crops=0, reid_calls=0)
        start = perf_counter()
        with self.lock:
            before = self.forward_calls
            embeddings, network, _ = self.encoder(frame, detections)
            calls = self.forward_calls - before
        return embeddings, dict(reid_ms=(perf_counter()-start)*1000, reid_forward_ms=network,
                                reid_crops=len(detections), reid_calls=calls)

    def infer(self, frame):
        detections, timing = self.detect(frame)
        embeddings, appearance = self.encode(frame, detections)
        timing.update(appearance)
        return detections, embeddings, timing


class Following:
    def __init__(self,models,cfg,robot_id,profile=None,seed=None,source_mode="offline",fusion=None):
        self.models,self.cfg,self.robot_id=models,cfg,robot_id
        if any(tracker_settings().get(k)!=v for k,v in cfg["tracker"].items()):
            raise ValueError("Configured tracker differs from the measured Deep OC-SORT")
        self.reid_policy = AppearancePolicy(**cfg.get("reid_execution", {}))
        self.reid_gate = AppearanceGate(self.reid_policy)
        self.tracker = GatedDeepOCSORT(self.reid_policy)
        self.target = Target(None, cfg["policy"], self.reid_policy.mode != "tracking_only")
        self.reid_calls = self.reid_crops = self.reid_frames = self.reid_opportunities = 0
        self.last_similarity = None
        self.last_similarity_at = None
        calibrated=read_yaml(ROOT/cfg["camera_calibration"]) if cfg.get("camera_calibration") else None
        self.camera=Camera(calibrated)
        self.distance=DistanceEstimator(cfg["distance"],self.camera,profile)
        self.motion=Motion(cfg["motion"])
        self.spatial = cfg.get("spatial")
        self.source_mode = source_mode
        self.fusion = fusion
        self.live_options = (self.spatial or {}).get("live_monitor") if fusion else None
        self.track_streak = {}
        self.selection_candidates = []
        self.last_recovery_reid = None
        if self.live_options:
            self.target.adaptive = deque(maxlen=0)
        self.initial_bbox = None
        self.initial_frame_index = None
        if self.spatial:
            self.loss_analyzer = LossAnalyzer(self.spatial, cfg["loss"])
            self.lidar = CameraLidarEstimator(self.spatial["lidar"])

        self.seed=seed
        self.sample=None
        self.last=None
        self.last_valid_distance=None
        self.loss_info=None
        self.seed_outcome="manual_pending" if seed is None else "pending"

    def select_seed(self,detections,frame):
        if self.seed is None or self.seed_outcome!="pending" or self.target.initial is not None:
            return
        if frame!=self.seed["frame"]:
            return
        ranked=sorted(((overlap(self.seed["bbox"],item["bbox"]),item["index"]) for item in detections),reverse=True)
        if (not ranked or ranked[0][0]<self.cfg["target_seed"]["iou"] or
                len(ranked)>1 and ranked[0][0]-ranked[1][0]<self.cfg["target_seed"]["margin"]):
            self.seed_outcome="unmatched_or_ambiguous"
            return
        # The appearance gate needs the proposed seed before tracker association.
        self.target.initial=(frame,ranked[0][1])

    def process(self,frame, *, detection_result=None):
        start=perf_counter()
        detections, timing = self.models.detect(frame.image) if detection_result is None else detection_result
        self.select_seed(detections, frame.index)
        self.reid_opportunities += bool(detections)
        vectors = None
        telemetry = {}

        def select_appearance(motion, motion_ms):
            nonlocal vectors
            gate_start = perf_counter()
            telemetry.update(self.reid_gate.decide(frame, self.target, detections, motion))
            timing["event_ms"] = motion_ms + (perf_counter() - gate_start) * 1000
            recovery = self.live_options and self.target.state in {"LOST", "RECOVERY_CANDIDATE"}
            crops = detections if telemetry["trigger_reasons"] else []
            if recovery:
                crops = [d for d in crops if d["confidence"] >= self.live_options["selection_confidence"]]
                if not crops:
                    telemetry.update(trigger_reasons=[], recovery_gate="no_eligible_detection",event_active=False)
                elif self.last_recovery_reid is not None and (
                    frame.timestamp-self.last_recovery_reid < self.live_options["recovery_cooldown_s"]
                ):
                    crops = []
                    telemetry.update(trigger_reasons=[], recovery_gate="cooldown",event_active=False)
            vectors, measured = self.models.encode(frame.image, crops)
            aligned = vectors
            if recovery and vectors is not None:
                self.last_recovery_reid = frame.timestamp
                telemetry["recovery_detection_indices"] = [d["index"] for d in crops]
                aligned = np.full((len(detections), vectors.shape[1]), np.nan, dtype=vectors.dtype)
                positions = {d["index"]:i for i,d in enumerate(detections)}
                for d, vector in zip(crops,vectors):
                    aligned[positions[d["index"]]] = vector
            timing.update(measured)
            self.record_appearance(frame, measured)
            return aligned

        tracker_start = perf_counter()
        tracks, private_ids = self.tracker.frame_with_gate(detections, frame.image, self.target, select_appearance)
        if self.live_options:
            self.update_selection(detections, private_ids)
        timing["tracking_ms"] = max(0., (perf_counter()-tracker_start)*1000 - timing["reid_ms"] - timing["event_ms"])
        self.sample = (frame, detections, vectors, tracks, private_ids, timing, telemetry)
        result=self.information(start)
        self.sample_processing=result["processing_latency_ms"]
        return result

    def update_selection(self, detections, private_ids):
        self.track_streak = {i:self.track_streak.get(i,0)+1 for i in set(private_ids.values())}
        self.selection_candidates = []
        for d in sorted(detections, key=lambda d:d["confidence"], reverse=True):
            track_id = private_ids.get(d["index"])
            if (d["confidence"] < self.live_options["selection_confidence"] or
                self.track_streak.get(track_id,0) < self.live_options["selection_confirmations"] or
                any(overlap(d["bbox"], previous["bbox"]) > .85 for previous in self.selection_candidates)):
                continue
            self.selection_candidates.append(dict(d,track_id=track_id))

    def reset_target(self):
        self.target = Target(None, self.cfg["policy"], self.target.appearance)
        if self.live_options:
            self.target.adaptive = deque(maxlen=0)
        self.reid_gate = AppearanceGate(self.reid_policy)
        self.last_recovery_reid = None
        self.seed = self.sample = self.last = self.last_valid_distance = self.loss_info = None
        self.last_similarity = self.last_similarity_at = None
        self.initial_bbox = self.initial_frame_index = None
        self.seed_outcome = "manual_pending"
        self.motion.reset()
        if self.spatial:
            self.loss_analyzer.history.clear()
            self.lidar.reset()
        if self.fusion:
            self.fusion.reset_association()
            self.fusion.last_valid = None

    def record_appearance(self, frame, measured):
        calls = measured["reid_calls"]
        if calls:
            self.reid_gate.last_reid = frame.timestamp
            self.reid_frames += 1
            self.reid_calls += calls
            self.reid_crops += measured["reid_crops"]

    def initialize(self,frame_index,detection_index):
        if self.sample is None or self.sample[0].index!=frame_index:
            raise ValueError("Frame expired. Stop on the latest preview and choose its detection again.")
        if self.target.initial is not None:
            raise ValueError("An existing lock must be reset before choosing another person.")
        if not any(d["index"]==detection_index for d in self.sample[1]):
            raise ValueError("Unknown detection index")
        if self.live_options and not any(d["index"]==detection_index for d in self.selection_candidates):
            raise ValueError("Choose a confirmed detection from the current selection preview.")
        start = perf_counter()
        frame, detections, vectors, tracks, private_ids, timing, telemetry = self.sample
        if private_ids.get(detection_index) is None:
            raise ValueError("Choose a detection with a current track association.")
        if self.target.appearance and vectors is None:
            vectors, measured = self.models.encode(frame.image, detections)
            if vectors is None:
                raise ValueError("The confirmed initialization crop is invalid")
            timing.update(measured)
            self.record_appearance(frame, measured)
            self.sample = (frame, detections, vectors, tracks, private_ids, timing, telemetry)
        if self.target.appearance and "initialization" not in telemetry["trigger_reasons"]:
            telemetry["trigger_reasons"].append("initialization")
        self.target.initial=(frame_index,detection_index)
        self.seed_outcome="manually_selected"
        result=self.information(start)
        result["processing_latency_ms"]+=self.sample_processing
        if self.fusion:
            result["sensor_pipeline_latency_ms"] += self.sample_processing
        if result["capture_utc"] is None:
            result["end_to_end_ms"]+=self.sample_processing
        return result

    def information(self,start):
        frame,detections,vectors,tracks,private_ids,timing,telemetry=self.sample
        info_start=perf_counter()
        resolving_seed = self.seed_outcome == "pending" and self.target.initial is not None
        indices = telemetry.get("recovery_detection_indices")
        if indices is not None:
            by_index = {d["index"]: d for d in detections}
            decision=self.target.step(frame.index,[by_index[i] for i in indices],tracks,private_ids,vectors)
        elif (self.live_options and self.target.appearance and vectors is None
              and self.target.state=="RECOVERY_CANDIDATE"
              and any(t["track_id"]==self.target.candidate_id for t in tracks)):
            # The same candidate may remain visible during a cooldown. Only a new embedding confirms identity.
            candidate = next(t for t in tracks if t["track_id"]==self.target.candidate_id)
            decision=self.target.result(self.target.state,None,candidate,"",None,None)
        else:
            decision=self.target.step(frame.index,detections,tracks,private_ids,vectors)
        if resolving_seed:
            self.seed_outcome = ("matched_by_iou" if decision["event"] == "initialized"
                                 else "matched_without_association")
        if self.live_options and decision["state"]=="TRACKING":
            self.last_recovery_reid = None
        fresh_similarity = decision["similarity"] is not None and vectors is not None
        if fresh_similarity:
            self.last_similarity = decision["similarity"]
            self.last_similarity_at = frame.timestamp
        stamp = self.reid_gate.last_reid
        appearance = dict(telemetry, reid_executed=bool(timing["reid_calls"]),
                          reid_call_count=timing["reid_calls"], reid_crop_count=timing["reid_crops"],
                          reid_calls_total=self.reid_calls, reid_crops_total=self.reid_crops,
                          reid_frame_reduction=1-self.reid_frames/self.reid_opportunities if self.reid_opportunities else None,
                          embedding_age=None if stamp is None else frame.timestamp-stamp,
                          embedding_fresh=vectors is not None,
                          cached_similarity=self.last_similarity if not fresh_similarity else None,
                          cached_similarity_age=None if fresh_similarity or self.last_similarity_at is None else
                              frame.timestamp-self.last_similarity_at,
                          recovery_confirmation_count=(self.cfg["policy"]["confirmation_frames"] if
                              decision["event"]=="recovered" else self.target.confirmations) if self.target.appearance else 0,
                          recovery_verified_by_reid=self.target.appearance and decision["event"]=="recovered")
        selected=decision["target"] if decision["state"]=="TRACKING" else None
        live_fields = {}
        if self.live_options:
            identity = {"UNINITIALIZED":"UNSELECTED", "RECOVERY_CANDIDATE":"RECOVERING"}.get(
                decision["state"],decision["state"])
            if identity=="LOST" and self.last and frame.timestamp-self.last["timestamp"] < self.live_options["loss_confirmation_s"]:
                identity = "TEMP_LOST"
            live_fields = dict(identity_state=identity, locked_track_id=self.target.lock_id,
                               locked_target_id=self.target.target_id,
                               detection_display_confidence=self.live_options["display_confidence"],
                               target_selection_confidence=self.live_options["selection_confidence"],
                               selection_candidates=self.selection_candidates if identity=="UNSELECTED" else [])
        direction,reason,evidence="UNKNOWN","UNKNOWN",None
        current={k:None for k in CURRENT}
        current["distance_valid"]=False
        distance_age_ms = None
        fusion = {}
        if self.fusion is not None:
            rivals = fusion_rivals(detections, selected, private_ids)
            fusion, fusion_timing, distance_age_ms = self.fusion.evaluate(
                frame, selected["bbox"] if selected else None, rivals,
                selected["track_id"] if selected else None, frame.metadata.get("matched") or self.fusion.match(frame))
            timing.update(fusion_timing)
            fusion["camera_bearing_deg"] = None
            current["distance_invalid_reason"] = fusion["fusion_reason"]
        if selected:
            camera, sample = frame.sensor if frame.sensor is not None else (self.camera, None)
            camera = self.fusion.calibration.camera if self.fusion else camera or Camera()
            current.update(camera.position(selected["bbox"],frame.image.shape))
            current["track_id"]=selected["track_id"]
            confidence=next(d["confidence"] for d in detections if d["index"]==selected["detection_index"])
            if self.fusion:
                fusion["camera_bearing_deg"] = current["bearing_deg"]
                fusion["target_detection_confidence"] = confidence
                x, y = fusion["target_x_m"], fusion["target_y_m"]
                current["bearing_deg"] = degrees(atan2(y, x)) if x is not None else None
                estimate = (Distance(hypot(x, y), "camera_lidar_fusion") if x is not None else
                            Distance(reason=fusion["fusion_reason"]))
            elif self.spatial and self.source_mode != "offline":
                rivals = [d["bbox"] for d in detections if d["index"] != selected["detection_index"]]
                estimate = self.lidar.estimate(sample, selected["bbox"], frame.image.shape, rivals,
                                               selected["track_id"])
                if estimate.value is not None:
                    distance_age_ms = max(0., monotonic()-frame.arrival+frame.timestamp-sample.scan_start_s)*1000
                    if distance_age_ms > self.spatial["lidar"]["max_sensor_age_s"]*1000:
                        estimate = Distance(reason="stale_lidar")
                        self.lidar.reset()
            else:
                estimate=self.distance.estimate(selected["bbox"],frame.image.shape,confidence)
            current.update(distance_m=estimate.value,distance_valid=estimate.value is not None,
                           distance_method=estimate.method,distance_invalid_reason=estimate.reason)
            if decision["event"]=="recovered":
                self.motion.reset()
            movement,velocity,rate,trend=self.motion.update(frame.timestamp,current["center_x"],
                                                             current["center_y"],estimate.value)
            current.update(movement_direction=movement,image_velocity=velocity,distance_rate_m_s=rate,range_trend=trend)
            if estimate.value is not None:
                self.last_valid_distance=dict(distance_m=estimate.value,timestamp=frame.timestamp,method=estimate.method)
            self.last=dict(frame_index=frame.index,timestamp=frame.timestamp,**current,
                           last_valid_distance=self.last_valid_distance)
            if self.fusion:
                self.last["camera_bearing_deg"] = fusion["camera_bearing_deg"]
            if self.spatial:
                if self.initial_bbox is None:
                    self.initial_bbox = list(selected["bbox"])
                    self.initial_frame_index = frame.index
                if decision["event"] == "recovered":
                    self.loss_analyzer.history.clear()
                self.loss_analyzer.observe(self.last)
            self.loss_info=None
        elif self.last:
            if self.loss_info is None:
                self.loss_info = (self.loss_analyzer.lost(frame.image.shape[1], frame.timestamp,
                                  self.cfg["motion"]["max_gap_s"]) if self.spatial else
                                  loss(self.last,frame.image.shape,self.cfg["loss"]))
            if self.spatial:
                self.lidar.reset()
            direction,reason,evidence=self.loss_info
            self.motion.reset()
        duration=(perf_counter()-info_start)*1000
        timing=dict(timing,target_information_ms=duration,capture_ms=frame.capture_ms)
        processing=(perf_counter()-start)*1000
        online_age=max(0.,monotonic()-frame.arrival)*1000 if frame.utc is not None else None
        if self.fusion:
            fusion["sensor_pipeline_latency_ms"] = frame.capture_ms + fusion_timing["timestamp_matching_ms"] + processing
        if self.fusion:
            online_age = max(0., fusion["camera_capture_age_ms"]) if fusion["camera_capture_age_ms"] is not None else None
        spatial = {}
        if self.spatial:
            age = max(0.,monotonic()-frame.arrival)*1000 if self.fusion and online_age is None else online_age
            spatial = controls(self.spatial, dict(current, **fusion), visible=selected is not None, source_mode=self.source_mode,
                               data_age_ms=age)
            spatial.update(initial_bbox=self.initial_bbox, initial_frame_index=self.initial_frame_index, distance_age_ms=distance_age_ms,
                           loss_direction_reference="camera_relative")
        return dict(robot_id=self.robot_id,frame_index=frame.index,timestamp=frame.timestamp,capture_utc=frame.utc,
                    timestamp_basis=("ros_header_epoch_s" if self.source_mode=="ros" else
                                     "stream_receipt_elapsed_s" if self.source_mode!="offline" else
                                     "media_frame_index_divided_by_fps_s"),
                    target_state=decision["state"],target_visible=selected is not None,stale=False,**current,
                    reid_similarity=decision["similarity"],similarity_scope="target" if selected else "candidate_or_rejected",
                    lost_direction=direction,loss_reason=reason,loss_evidence=evidence,last_seen=self.last,
                    time_since_last_seen_s=max(0,frame.timestamp-self.last["timestamp"]) if self.last else None,
                    processing_latency_ms=processing,end_to_end_ms=(online_age if frame.utc else frame.capture_ms+processing),
                    reid=appearance,timing=timing,seed_status=self.seed_outcome,event=decision["event"],
                    motion_scope="camera_relative",**spatial,**fusion,**live_fields,
                    detections=detections,tracks=tracks,candidate=decision["candidate"])


def draw(image,data):
    canvas=image.copy()
    def box(bbox,colour,text):
        x,y,r,b=map(int,bbox)
        cv2.rectangle(canvas,(x,y),(r,b),colour,2)
        cv2.putText(canvas,text,(x,max(15,y-4)),cv2.FONT_HERSHEY_SIMPLEX,.43,colour,1,cv2.LINE_AA)
    if "initial_bbox" in data:
        height,width = canvas.shape[:2]
        cv2.line(canvas,(width//2,0),(width//2,height),(225,225,225),1,cv2.LINE_AA)
        if data.get("initial_bbox") and data["frame_index"] == data["initial_frame_index"]:
            box(data["initial_bbox"],(220,140,100),"INITIAL")
        if not data["target_visible"] and (data.get("last_seen") or {}).get("bbox"):
            box(data["last_seen"]["bbox"],(165,165,165),"LAST SEEN")
    tracked={t["detection_index"]:t["track_id"] for t in data["tracks"]}
    for d in data["detections"]:
        tag=f"T{tracked[d['index']]}" if d["index"] in tracked else f"D{d['index']}"
        box(d["bbox"],(120,215,120),tag)
    if data["bbox"]:
        box(data["bbox"],(0,232,255),"TARGET")
    if data["candidate"] and not data["target_visible"]:
        box(data["candidate"]["bbox"],(30,115,255),"CANDIDATE")
    cv2.rectangle(canvas,(0,0),(canvas.shape[1],32),(25,45,38),-1)
    label=f"F{data['frame_index']}  {data['target_state']}  {data['processing_latency_ms']:.1f} ms"
    if data["distance_valid"]:
        label+=f"  {data['distance_m']:.2f} m"
    cv2.putText(canvas,label,(7,21),cv2.FONT_HERSHEY_SIMPLEX,.5,(255,255,255),1,cv2.LINE_AA)
    return canvas
