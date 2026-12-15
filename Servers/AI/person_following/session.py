"""Independent target state and bounded local stream sessions."""
from collections import deque
from datetime import datetime, timezone
from threading import Condition, Lock, Thread
from time import monotonic, time_ns

import cv2

from .control import CURRENT, controls
from .video import LatestVideo,Video


class Session:
    def __init__(self,models,cfg,source,robot_id,profile,seed):
        self.models,self.cfg,self.source,self.robot_id=models,cfg,source,robot_id
        self.profile,self.seed=profile,seed
        self.condition=Condition()
        self.pipeline_lock=Lock()
        self.end=False
        self.stopped=False
        self.play=False
        self.steps=0
        self.seek=None
        self.error=None
        self.data=None
        self.jpeg=None
        self.raw_jpeg=None
        self.fusion_max_camera_age_s=None
        self.fusion_max_scan_age_s=None
        self.revision=0
        self.timeline=deque(maxlen=300)
        self.event_log=deque(maxlen=60)
        self.distance_coverage = deque(maxlen=3600)
        self.stop_since = None
        self.last_ready_deadline = None
        self.desired_distance_m=(cfg.get("spatial") or {}).get("desired_distance_m")
        self.last_capture=None
        self.last_update=None
        self.rate=None
        self.source_frames=None
        self.source_fps=None
        self.pipeline=None
        self.video = None
        self.vision_safety = None
        self.awaiting_live_frame = False
        self.follow_lock_generation = 0
        self.follow_capture_signature = None
        self.worker=Thread(target=self.run,daemon=True)
        self.worker.start()

    def command(self,action,index=None):
        with self.condition:
            if self.stopped:
                raise ValueError("Session is stopped")
            if self.error is not None and action != "stop":
                raise ValueError("Session failed. Create a new session.")
            if action=="start":
                if self.end:
                    raise ValueError("Source ended. Seek or create a new session.")
                if self.source["mode"] == "mjpeg_lidar" and not self.play:
                    self.awaiting_live_frame = True
                self.play=True
                self.steps=0
            elif action=="pause":
                self.play=False
                self.steps=0
            elif action=="step":
                if self.end:
                    raise ValueError("Source ended. Seek to an earlier frame.")
                self.play=False
                self.steps=1
            elif action=="seek":
                if self.source["mode"]!="offline":
                    raise ValueError("Only an offline video can seek")
                if index is None or index<0 or self.source_frames and index>=self.source_frames:
                    raise ValueError("Invalid frame index")
                self.play=False
                self.steps=0
                self.seek=index
                self.end=False
            elif action=="stop":
                self.stopped=True
                self.play=False
                self.steps=0
            self.revision+=1
            self.condition.notify_all()

    def open(self):
        from .pipeline import Following

        mode = self.source["mode"]
        fusion = None
        if mode=="mjpeg_lidar":
            from .sensor_fusion.fusion import FusionVideo
            video = FusionVideo(self.source["value"], self.cfg["spatial"]["lidar"], match_on_read=False)
            fusion = video.fusion
            self.fusion_max_camera_age_s = fusion.cfg["max_camera_age_ms"]/1000
            self.fusion_max_scan_age_s = fusion.cfg["max_scan_age_ms"]/1000
        elif mode=="ros":
            from .ros_source import RosVideo
            video = RosVideo(self.source["value"], self.cfg["spatial"]["lidar"])
        else:
            video = Video(self.source["value"]) if mode=="offline" else LatestVideo(self.source["value"],mode)
        try:
            if fusion and (settings := self.cfg["spatial"].get("vision_safety")):
                from .sensor_fusion.vision_safety import VisionSafety
                self.vision_safety = VisionSafety(video, settings)
            self.pipeline=Following(self.models,self.cfg,self.robot_id,profile=self.profile,seed=self.seed,
                                    source_mode=mode,fusion=fusion)
        except Exception:
            video.close()
            raise
        with self.condition:
            self.video = video
            self.source_frames=getattr(video,"frames",None)
            self.source_fps=getattr(video,"fps",None)
            self.timeline.clear()
            self.data=self.jpeg=self.raw_jpeg=None
            self.last_update=self.last_capture=None
            self.rate=None
        return video

    def store(self,frame,data,preview=True):
        raw=frame.jpeg
        jpeg=raw if self.source["mode"]=="mjpeg_lidar" else None
        if preview and jpeg is None:
            from .pipeline import draw

            ok,encoded=cv2.imencode(".jpg",draw(frame.image,data),[cv2.IMWRITE_JPEG_QUALITY,82])
            if ok:
                jpeg=encoded.tobytes()
        now=monotonic()
        with self.condition:
            if not self.timeline or self.timeline[-1]["state"]!=data["target_state"]:
                self.timeline.append(dict(frame_index=frame.index,state=data["target_state"]))
            if preview:
                if self.last_update is not None and now>self.last_update:
                    rate=1/(now-self.last_update)
                    self.rate=rate if self.rate is None else .3*rate+.7*self.rate
                if self.source["mode"] == "mjpeg_lidar":
                    self.record_coverage(now, data)
                self.data,self.jpeg,self.raw_jpeg=data,jpeg,raw
                self.follow_capture_signature = (frame.metadata or {}).get("capture_signature")
                self.last_update,self.last_capture=now,frame.arrival
                if self.play:
                    self.awaiting_live_frame = False
                self.revision+=1

    def run(self):
        video=None
        try:
            while True:
                with self.condition:
                    self.condition.wait_for(lambda:self.stopped or self.seek is not None or self.play or self.steps)
                    if self.stopped:
                        break
                    destination,self.seek=self.seek,None
                    self.steps=max(0,self.steps-1)
                started=monotonic()
                with self.pipeline_lock:
                    if video is None or destination is not None:
                        if video is not None:
                            previous, video = video, None
                            previous.close()
                        video=self.open()
                    frame=video.read()
                    if destination is not None:
                        while frame is not None and frame.index<destination:
                            if self.stopped:
                                return
                            self.store(frame,self.pipeline.process(frame),preview=False)
                            frame=video.read()
                    if frame is not None:
                        self.store(frame,self.pipeline.process(frame))
                    elif self.source["mode"]=="offline":
                        with self.condition:
                            self.end=True
                            self.play=False
                            self.steps=0
                            self.revision+=1
                if self.play and self.source_fps:
                    with self.condition:
                        self.condition.wait(timeout=max(0,1/self.source_fps-(monotonic()-started)))
        except Exception as error:
            self.record_worker_failure(error)
        finally:
            if video is not None:
                try:
                    video.close()
                except Exception as error:
                    self.record_worker_failure(error)

    def record_worker_failure(self, error):
        with self.condition:
            if self.error is None:
                self.error = f"Session worker failed ({type(error).__name__}). Create a new session."
            self.play = False
            self.end = True
            self.steps = 0
            self.seek = None
            self.revision += 1
            self.condition.notify_all()

    def initialize(self,frame,index):
        with self.pipeline_lock:
            with self.condition:
                if self.stopped or self.error is not None or self.play or self.pipeline is None:
                    raise ValueError("Pause on a processed preview before choosing the target.")
                _, stale, _ = self.preview_freshness(self.data, monotonic())
                if self.data is None or stale:
                    raise ValueError("Preview expired. Pause on a fresh frame before choosing the target.")
            result=self.pipeline.initialize(frame,index)
            sample=self.pipeline.sample[0]
            self.seed=dict(frame=frame,bbox=result["bbox"])
            self.store(sample,result)

    def reset_target(self):
        with self.pipeline_lock:
            with self.condition:
                if self.stopped or self.error is not None or self.pipeline is None or not self.pipeline.live_options:
                    raise ValueError("Live target reset requires an open camera session.")
                self.pipeline.reset_target()
                self.follow_lock_generation += 1
                if self.vision_safety is not None:
                    self.vision_safety.last_bearing = None
                    self.vision_safety.locked_id = None
                self.seed=None
                self.data=self.jpeg=self.raw_jpeg=None
                self.last_update=self.last_capture=None
                self.timeline.clear()
                self.distance_coverage.clear()
                self.stop_since = self.last_ready_deadline = None
                self.revision+=1
                if not self.play:
                    self.steps=1
                self.condition.notify_all()

    def set_desired_distance(self, distance):
        with self.condition:
            if self.desired_distance_m is None or self.stopped:
                raise ValueError("Spatial control settings are unavailable")
            self.desired_distance_m = distance
            self.revision += 1

    def camera_disconnected(self, data):
        if self.video is None:
            return False
        camera = self.video.video
        return (camera.ended or getattr(camera, "disconnected", False)
                or data is not None and data.get("camera_stream_epoch") != getattr(camera, "connection_epoch", None))

    def preview_freshness(self, data, now):
        mode = self.source["mode"]
        fusion = mode == "mjpeg_lidar"
        camera_ended = fusion and self.camera_disconnected(data)
        if data is None:
            return None, False, camera_ended
        age = now-self.last_capture if mode != "offline" else None
        spatial = self.cfg.get("spatial")
        limit = spatial["max_data_age_s"] if spatial else self.cfg["stream_max_age_s"]
        if fusion and self.fusion_max_camera_age_s is not None:
            limit = min(limit, self.fusion_max_camera_age_s)
        stale = self.error is not None or self.stopped or camera_ended or (age is not None and age > limit)
        if fusion and data.get("camera_capture_ns") is not None:
            if "camera_capture_age_ms" in data:
                measured = data["camera_capture_age_ms"]
                measured_at = data.get("observation_evaluated_at")
                advance = (max(0., now-measured_at)*1000 if measured_at is not None else
                           max(0., (age or 0)*1000-(data.get("camera_receive_age_ms") or 0)))
                capture_age = (measured+advance)/1000 if measured is not None else None
            else:
                capture_age = (time_ns()-int(data["camera_capture_ns"]))/1e9
            if capture_age is not None:
                stale = stale or not 0 <= capture_age <= self.fusion_max_camera_age_s
                age = max(0., capture_age)
        return age, stale, camera_ended

    def record_coverage(self, now, data):
        if not self.play or data.get("locked_track_id") is None:
            self.stop_since = self.last_ready_deadline = None
            return
        frame_id = data["frame_index"]
        measured = data["observation_evaluated_at"]
        effective_age = max(0., now-measured)
        lifetime = min(self.fusion_max_camera_age_s-max(data["camera_receive_age_ms"],
                                                       data["camera_capture_age_ms"] or 0.)/1000,
                       self.fusion_max_scan_age_s-max(data["scan_age_ms"] or 0.,
                                                     data["scan_receive_age_ms"] or 0.)/1000)
        valid = data["distance_valid"] and effective_age <= lifetime and not self.camera_disconnected(data)
        scan_stamp = data["observation_scan_ns"] if valid else None
        if not self.distance_coverage or self.distance_coverage[-1][1] != frame_id:
            self.distance_coverage.append((now, frame_id, valid, scan_stamp))
        if valid:
            self.last_ready_deadline = measured+lifetime
            self.stop_since = None
        elif self.stop_since is None:
            self.stop_since = min(now, self.last_ready_deadline or now)
            self.last_ready_deadline = None

    def coverage_snapshot(self, now, data):
        rows = self.distance_coverage
        while rows and rows[0][0] < now-30:
            rows.popleft()
        coverage = {}
        for window in (5, 30):
            recent = [row for row in rows if row[0] >= now-window]
            valid = sum(row[2] for row in recent)
            coverage[str(window)] = dict(valid=valid, total=len(recent),
                                         ratio=valid/len(recent) if recent else None,
                                         distinct_valid_scans=len({row[3] for row in recent if row[2]}))
        stopped_for = None
        if self.play and data.get("locked_track_id") is not None:
            if data["control_state"] == "STOP":
                started = self.stop_since or min(now, self.last_ready_deadline or now)
                stopped_for = max(0., now-started)
            else:
                stopped_for = 0.
        return coverage, stopped_for

    def snapshot(self, *, raw=False, follow_input=False):
        with self.condition:
            data=self.data
            now = monotonic()
            spatial = self.cfg.get("spatial")
            fusion = self.source["mode"] == "mjpeg_lidar"
            age, stale, camera_ended = self.preview_freshness(data, now)
            if stale:
                data=dict(data,**{k:None for k in CURRENT})
                elapsed=data["time_since_last_seen_s"]
                data.update(stale=True,target_visible=False,distance_valid=False,reid_similarity=None,
                            target_state="LOST" if data["last_seen"] else "UNINITIALIZED",
                            similarity_scope="candidate_or_rejected",candidate=None,event="",
                            distance_invalid_reason="stale_camera" if fusion else "stream_stale",lost_direction="UNKNOWN",
                            loss_reason="UNKNOWN",loss_evidence="stale_camera" if fusion else "stream_stale",
                            time_since_last_seen_s=None if elapsed is None else elapsed+(age or 0))
                if "identity_state" in data:
                    # Retain the historical lock for explicit reset, but expire current identity evidence.
                    data["identity_state"] = "LOST" if data["target_state"] == "LOST" else "UNSELECTED"
                    data["selection_candidates"] = []
            if data is not None and spatial:
                data = dict(data)
                distance_age = data.get("distance_age_ms")
                observation_was_valid = bool(self.data.get("distance_valid"))
                evaluated_at = data.pop("observation_evaluated_at", None)
                if fusion and "camera_receive_age_ms" in data:
                    received_age = (now-self.last_capture)*1000
                    advance = (max(0., now-evaluated_at)*1000 if evaluated_at is not None else
                               max(0., received_age-(data.get("camera_receive_age_ms") or 0)))
                    data["camera_receive_age_ms"] = received_age
                    if data.get("camera_capture_age_ms") is not None:
                        data["camera_capture_age_ms"] += advance
                    if data.get("scan_receive_age_ms") is not None:
                        data["scan_receive_age_ms"] += advance
                    if distance_age is not None:
                        distance_age += advance
                        data["scan_age_ms"] = distance_age
                    if data.get("observation_age_ms") is not None:
                        data["observation_age_ms"] += advance
                elif fusion and data.get("scan_header_ns") is not None:
                    distance_age = (time_ns()-int(data["scan_header_ns"]))/1e6
                elif distance_age is not None and age is not None:
                    distance_age += max(0., age*1000-(data.get("data_age_ms") or 0))
                scan_limit = self.fusion_max_scan_age_s if fusion else spatial["lidar"]["max_sensor_age_s"]
                scan_stale = distance_age is not None and not 0 <= distance_age <= scan_limit*1000
                if fusion and data.get("scan_receive_age_ms") is not None:
                    scan_stale = scan_stale or data["scan_receive_age_ms"] > scan_limit*1000
                if stale or scan_stale:
                    reason = (("camera_disconnected" if camera_ended else "stale_camera") if fusion
                              else "stream_stale") if stale else "stale_lidar"
                    data.update(distance_m=None, distance_method=None, distance_valid=False, distance_invalid_reason=reason)
                    if fusion:
                        data.update(target_x_m=None, target_y_m=None, target_frame_id=None,
                                    bearing_deg=None, camera_bearing_deg=None if stale else data["camera_bearing_deg"],
                                    sensor_sync_valid=False, lidar_point_count=0,
                                    projection_debug_only=True, fusion_reason=reason,
                                    observation_expired=observation_was_valid)
                        data["lidar_overlay"] = [[index,x,y,1 if label == 3 else label]
                                                for index,x,y,label in data.get("lidar_overlay",[])]
                        if data.get("projection_counts") is not None:
                            data["projection_counts"] = dict(data["projection_counts"], selected=0)
                data.update(controls(dict(spatial, desired_distance_m=self.desired_distance_m), data,
                                     visible=data["target_visible"], source_mode=self.source["mode"],
                                     data_age_ms=age*1000 if age is not None else None, stale=stale))
                if fusion and (not self.play or self.awaiting_live_frame) and data["control_input_valid"]:
                    data.update(control_state="STOP", control_status="STOP", control_input_valid=False,
                                control_stop_reason="awaiting_live_frame" if self.play else "session_paused")
                data["distance_age_ms"] = None if distance_age is None else max(0., distance_age)
                if fusion and getattr(self,"vision_safety",None) is not None:
                    data["vision_safety"] = self.vision_safety.snapshot(
                        dict(self.data, target_state=data["target_state"],
                             lost_direction=data["lost_direction"]), now, self.last_capture,
                        running=self.play and not self.awaiting_live_frame and not self.stopped and self.error is None,
                        camera_ended=camera_ended)
                if fusion and "identity_state" in data:
                    data["distance_valid_coverage"], data["continuous_stop_s"] = self.coverage_snapshot(now, data)
                    state = data["identity_state"]
                    reason = data.get("fusion_reason") or data.get("event") or data.get("control_stop_reason")
                    status = data["control_state"]
                    last = self.event_log[-1] if self.event_log else {}
                    if (state,status,reason) != (last.get("to"),last.get("control_state"),last.get("reason")):
                        self.event_log.append(dict(at=datetime.now(timezone.utc).isoformat(),
                                                   **{"from":last.get("to"),"to":state},
                                                   control_state=status,reason=reason))
            if follow_input:
                safety = (data or {}).get("vision_safety") or {}
                observation = data or {}
                reid = observation.get("reid") or {}
                fields = ("track_id", "tracker_track_id", "target_locked", "target_visible", "target_state",
                          "target_bearing_deg", "bearing_valid", "camera_valid",
                          "camera_observation_age_ms", "camera_receive_age_ms", "lidar_valid",
                          "following_intent", "decision_reason", "lidar_gates_intent",
                          "vision_following_intent", "vision_decision_reason")
                return dict(
                    robot_id=self.robot_id, source_id=self.source["id"], source_mode=self.source["mode"],
                    lock_generation=self.follow_lock_generation,
                    playing=self.play and not self.stopped and not self.end and self.error is None,
                    camera_capture_ns=(data or {}).get("camera_capture_ns"),
                    camera_clock_domain=(data or {}).get("camera_clock_domain"),
                    camera_capture_signature=self.follow_capture_signature if data is not None else None,
                    detection_confidence=safety.get("detection_confidence"),
                    target_bbox=safety.get("target_bbox"),
                    tracker_event=observation.get("event"),
                    reid_executed=reid.get("reid_executed"),
                    recovery_verified_by_reid=reid.get("recovery_verified_by_reid"),
                    **{key: safety.get(key) for key in fields},
                )
            return (dict(revision=self.revision,telemetry=data,playing=self.play,eof=self.end,stopped=self.stopped,
                         error=self.error,source_mode=self.source["mode"],source_frames=self.source_frames,
                         source_fps=self.source_fps,display_fps=self.rate,timeline=list(self.timeline),
                         loss_review=self.source.get("loss_review", []),
                         **(dict(control_state=(data or {}).get("control_state", "STOP"),
                                 event_log=list(self.event_log) if hasattr(self,"event_log") else [],
                                 initialization_available=bool(self.data and self.data["target_state"] == "UNINITIALIZED"
                                                               and not stale and not self.play and not self.stopped))
                            if fusion else {})),self.raw_jpeg if raw and self.raw_jpeg else self.jpeg)
