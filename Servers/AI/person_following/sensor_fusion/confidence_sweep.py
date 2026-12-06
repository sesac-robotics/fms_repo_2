"""Diagnostic-only comparison of DEIMv2's output score cutoff."""
from collections import Counter
from math import sqrt
from statistics import mean, pstdev
from time import monotonic

import numpy as np

from .bearing import BearingAssociation
from .diagnostics import angular_rivals
from .fusion import Fusion, FusionVideo

THRESHOLDS = (.15, .25, .30, .35, .45)


def filtered(detections, threshold):
    # Native DEIMv2 compares its float32 score tensor against the cutoff.
    cutoff = float(np.float32(threshold))
    return [item for item in detections if item["confidence"] >= cutoff]



def roi_guarded_nms(detections, target_roi, other_roi, overlap):
    """Experimental NMS. Unknown identities and different annotated people stay separate."""
    kept = []
    for candidate in sorted(detections,key=lambda d:d["confidence"],reverse=True):
        a = candidate["bbox"]
        def assignment(box):
            scores = [overlap(target_roi,box), overlap(other_roi,box) if other_roi else 0.]
            if max(scores) < .5 or abs(scores[0]-scores[1]) < .10:
                return None
            return int(scores[1] > scores[0])
        identity = assignment(a)
        if identity is None or not any(
            assignment(item["bbox"]) == identity and overlap(a,item["bbox"]) >= .75 for item in kept
        ):
            kept.append(candidate)
    return kept


def summarize(rows, reference):
    valid = [r for r in rows if r["distance"] is not None]
    used = {r["scan"]:r["distance"] for r in reversed(valid)}
    scans = {r["scan"] for r in rows if r["scan"]}
    errors = [v-reference for v in used.values()]
    previous = start = None
    longest = 0.
    for r in rows:
        now = r["at"]
        if r["distance"] is None:
            start = previous if start is None and previous is not None else (now if start is None else start)
            longest = max(longest, now-start)
        else:
            start = None
        previous = now
    counts = sum(r["count"] for r in rows)
    ids = [r["track"] for r in rows if r.get("track") is not None]
    return dict(frames=len(rows), detections=counts, mean_boxes=counts/len(rows) if rows else None,
                target_detected=sum(r["target"] for r in rows),
                duplicates=sum(r["duplicates"] for r in rows),
                competitor_overlap=sum(r["reason"]=="overlapping_person_bearings" for r in rows),
                valid=len(valid), valid_scans=len(used), scans=len(scans),
                mae_m=mean(map(abs,errors)) if errors else None,
                rmse_m=sqrt(mean(e*e for e in errors)) if errors else None,
                stddev_m=pstdev(used.values()) if errors else None, longest_sampled_stop_s=longest,
                failures=Counter(r["reason"] for r in rows if r["reason"]),
                lock=bool(ids), track_ids=list(dict.fromkeys(ids)),
                lost=sum(r.get("event")=="lost" for r in rows),
                other_roi_tracking_frames=sum(r.get("other_track",False) for r in rows))


def run(source, cfg, roi, models, tracking_threshold=None, other_roi=None, reference=1.):
    from ..pipeline import Following, overlap

    settings = cfg["spatial"]["lidar"]
    video = FusionVideo(source, settings, match_on_read=False)
    engines = {str(t): BearingAssociation(video.fusion.calibration, settings,video.buffer) for t in THRESHOLDS}
    # Always keep an independent manual reference; no AI geometry enters it.
    engines["nms_0.15"] = BearingAssociation(video.fusion.calibration,settings,video.buffer)
    engines["nms_0.35"] = BearingAssociation(video.fusion.calibration,settings,video.buffer)
    engines["manual"] = BearingAssociation(video.fusion.calibration,settings,video.buffer)
    following = None
    if tracking_threshold is not None:
        following = Following(models,cfg,source["robot_id"],source_mode="mjpeg_lidar",
                              fusion=Fusion(source,settings,video.buffer))
        engines["tracking"] = BearingAssociation(video.fusion.calibration,settings,video.buffer)
    samples = {key:[] for key in engines}
    duplicate_examples = []
    tracked_duplicate_examples = []
    candidate_frames = 0
    last_image = None
    last_native = None

    def duplicate_details(detections, target, ids):
        if target is None:
            return []
        a = target["bbox"]
        result = []
        for d in detections:
            if d["index"] == target["index"]:
                continue
            b = d["bbox"]
            iou = overlap(a,b)
            if iou < .50 or other_roi is not None and overlap(other_roi,b) > overlap(roi,b):
                continue
            contained = (a[0] <= b[0] and a[1] <= b[1] and b[2] <= a[2] and b[3] <= a[3])
            result.append(dict(iou=iou, contained=contained, confidence=d["confidence"],
                               target_confidence=target["confidence"], track=ids.get(d["index"]),
                               target_track=ids.get(target["index"])))
        return result

    def record(key, frame, matched, detections, target, at, rivals=(), track=None, event=None, other=False):
        distance, reason = engines[key].observe(frame,target["bbox"] if target else None,matched,rivals,
                                               track if track is not None else 1)
        scan = matched[0]
        dup = duplicate_details(detections,target,{}) if key!="manual" else []
        samples[key].append(dict(distance=distance, reason=reason, scan=str(scan.stamp_ns) if scan else None,
                                 count=len(detections), target=target is not None, duplicates=len(dup),
                                 track=track,event=event,other_track=other,at=at))
        return dup

    end = monotonic()+10
    try:
        while monotonic()<end:
            frame = video.read()
            if frame is None or monotonic()>=end:
                continue
            with models.lock:
                native, timing = models.detector.frame(frame.image,confidence=.15)
            last_image, last_native = frame.image, native
            matched = video.fusion.match(frame)
            at = monotonic()
            record("manual",frame,matched,[],{"bbox":roi},at)
            for t in THRESHOLDS:
                detections = filtered(native,t)
                target = max(detections,key=lambda d:overlap(roi,d["bbox"]),default=None)
                if target is not None and overlap(roi,target["bbox"])<.5:
                    target = None
                # Keep a weak silhouette assigned to the independent second ROI as a competitor.
                rivals = angular_rivals(detections,target,{})
                if other_roi is not None and target is not None:
                    rivals += [d["bbox"] for d in native if d not in detections and
                               overlap(other_roi,d["bbox"])>=.5 and overlap(other_roi,d["bbox"])>overlap(roi,d["bbox"])]
                dup = record(str(t),frame,matched,detections,target,at,rivals)
                if t == .15 and dup and len(duplicate_examples)<25:
                    duplicate_examples.extend(dup[:25-len(duplicate_examples)])
            for t in (.15,.35):
                detections = roi_guarded_nms(filtered(native,t),roi,other_roi,overlap)
                target = max(detections,key=lambda d:overlap(roi,d["bbox"]),default=None)
                if target is not None and overlap(roi,target["bbox"])<.5:
                    target = None
                rivals = angular_rivals(detections,target,{})
                if other_roi is not None and target is not None:
                    rivals += [d["bbox"] for d in native if d not in detections and
                               overlap(other_roi,d["bbox"])>=.5 and overlap(other_roi,d["bbox"])>overlap(roi,d["bbox"])]
                record(f"nms_{t}",frame,matched,detections,target,at,rivals)
            if following is not None:
                with models.lock:
                    tracking_input = models.detector.frame(frame.image,confidence=tracking_threshold)
                frame.metadata["matched"] = matched
                d = following.process(frame,detection_result=tracking_input)
                if d["identity_state"]=="UNSELECTED":
                    ranked = sorted(((overlap(roi,x["bbox"]),x["index"]) for x in d["selection_candidates"]),reverse=True)
                    candidate_frames += bool(ranked)
                    if ranked and ranked[0][0]>=.5 and (len(ranked)==1 or ranked[0][0]-ranked[1][0]>=.1):
                        following.initialize(frame.index,ranked[0][1])
                ids={item["detection_index"]:item["track_id"] for item in d["tracks"]}
                target=next((x for x in d["detections"] if ids.get(x["index"])==d["track_id"]),None) if d["target_visible"] else None
                other = bool(target and other_roi is not None and overlap(other_roi,target["bbox"])>=.5
                             and overlap(other_roi,target["bbox"])>overlap(roi,target["bbox"]))
                # Preserve low-score independently located proposals for the safety check.
                native_target = next((item for item in native if target and item["bbox"]==target["bbox"]
                                      and item["confidence"]==target["confidence"]),None)
                native_ids = {item["index"]:ids.get(tracked["index"]) for item in native
                              for tracked in d["detections"] if item["bbox"]==tracked["bbox"]
                              and item["confidence"]==tracked["confidence"]}
                rivals=angular_rivals(native,native_target,native_ids) if native_target else []
                if native_target and len(tracked_duplicate_examples)<25:
                    tracked_duplicate_examples.extend(
                        duplicate_details(native,native_target,native_ids)[:25-len(tracked_duplicate_examples)])
                record("tracking",frame,matched,tracking_input[0],target if native_target else None,
                       at,rivals,d["locked_track_id"],d["event"],other)
    finally:
        video.close()
    parity = {}
    if last_image is not None:
        with models.lock:
            for t in THRESHOLDS:
                native, _ = models.detector.frame(last_image,confidence=t)
                signature=lambda rows:[(d["bbox"],d["confidence"]) for d in rows]
                parity[str(t)] = signature(native)==signature(filtered(last_native,t))
    return dict(diagnostic_only=True, applied_output_thresholds=THRESHOLDS, tracker=cfg["tracker"],
                tracking_threshold=tracking_threshold, reference_m=reference,
                native_parity_on_sample=parity, tracking_candidate_frames=candidate_frames,
                second_roi_annotated=other_roi is not None, duplicate_examples=duplicate_examples, tracked_duplicate_examples=tracked_duplicate_examples,
                branches={k:summarize(v,reference) for k,v in samples.items()})
