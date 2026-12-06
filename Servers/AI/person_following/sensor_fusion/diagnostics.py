"""Short live comparisons. Diagnostic observations never leave this endpoint as control input."""
from collections import Counter
from math import atan2, cos, hypot, sin
from statistics import median, pstdev
from math import sqrt
from time import monotonic

from .bearing import BearingAssociation
from .fusion import Fusion, FusionVideo


def ray_distance(scan):
    if scan is None:
        return None
    values = [value for i, value in enumerate(scan.ranges)
              if scan.range_min <= value <= scan.range_max
              and abs(atan2(sin(scan.angle_min+i*scan.angle_increment),
                            cos(scan.angle_min+i*scan.angle_increment))) > 3.1067]
    return median(values) if values else None  # mate1 LiDAR faces rear relative to base_link



def angular_rivals(detections, target, track_ids):
    if target is None:
        return []
    a = target["bbox"]
    rivals = []
    for det in detections:
        if det["index"] == target["index"]:
            continue
        b = det["bbox"]
        # Keep any tracked person and any independent low-confidence silhouette.
        # Only an untracked, low-confidence fragment fully inside the target is excluded.
        contained = a[0] <= b[0] and a[1] <= b[1] and b[2] <= a[2] and b[3] <= a[3]
        if (det["confidence"] >= .35 or track_ids.get(det["index"]) is not None or not contained):
            rivals.append(b)
    return rivals

def measure(source, config, roi, models=None):
    from ..pipeline import Following, fusion_rivals, overlap

    association = config["spatial"]["lidar"]
    video = FusionVideo(source, association, match_on_read=False)
    bearing = BearingAssociation(video.fusion.calibration, association, video.buffer)
    detection_bearing = BearingAssociation(video.fusion.calibration, association, video.buffer)
    tracked_bearing = BearingAssociation(video.fusion.calibration, association, video.buffer)
    detector_fusion = Fusion(source, association, video.buffer)
    following = Following(models, config, source["robot_id"], source_mode="mjpeg_lidar",
                          fusion=Fusion(source, association, video.buffer)) if models else None
    rows, detection_stats = [], []
    end = monotonic()+10
    try:
        while monotonic() < end:
            frame = video.read()
            if frame is None or monotonic() >= end:
                continue
            matched = video.fusion.match(frame)
            frame.metadata["matched"] = matched
            scan = matched[0]
            row = {"scan_ns":str(scan.stamp_ns) if scan else None}

            def spatial(engine, box, rivals):
                data, _, _ = engine.evaluate(frame, box, rivals, 1 if box is not None else None, matched)
                x, y = data["target_x_m"], data["target_y_m"]
                return [hypot(x,y) if x is not None else None, data["fusion_reason"]]

            distance = ray_distance(scan)
            row["A"] = [distance, None if distance is not None else matched[2] or "no_forward_return"]
            row["B"] = spatial(video.fusion, roi, [])
            row["bearing_manual"] = bearing.observe(frame, roi, matched)
            row["bearing_deg"] = bearing.bearing_deg
            if following:
                d = following.process(frame)
                if d["identity_state"] == "UNSELECTED":
                    candidates = sorted(((overlap(roi,item["bbox"]),item["index"])
                                         for item in d["selection_candidates"]), reverse=True)
                    if candidates and candidates[0][0] >= .5 and (
                        len(candidates) == 1 or candidates[0][0]-candidates[1][0] >= .10
                    ):
                        following.initialize(frame.index, candidates[0][1])
                detections = d["detections"]
                selected = max(detections, key=lambda item: overlap(roi,item["bbox"]), default=None)
                box = selected["bbox"] if selected and overlap(roi,selected["bbox"]) >= .5 else None
                rivals = fusion_rivals(detections, {"detection_index": selected["index"]} if box else None, {})
                row["C"] = spatial(detector_fusion, box, rivals)
                row["D"] = [d["distance_m"], d["distance_invalid_reason"]]
                row["bearing_detection"] = detection_bearing.observe(
                    frame, box, matched, angular_rivals(detections, selected if box else None, {}))
                tracked = next((item for item in d["tracks"] if item["track_id"] == d["locked_track_id"]), None)
                tracked_det = next((item for item in detections
                                    if tracked and item["index"] == tracked["detection_index"]), None)
                ids = {item["detection_index"]:item["track_id"] for item in d["tracks"]}
                row["bearing_tracked"] = tracked_bearing.observe(
                    frame, d["bbox"] if d["target_visible"] else None, matched,
                    angular_rivals(detections, tracked_det, ids), d["locked_track_id"])
                detection_stats.append(dict(track=d["locked_track_id"], identity=d["identity_state"],
                    event=d["event"], below_display=sum(.15 <= x["confidence"] < .35 for x in detections),
                    rival_below_display=sum(x["bbox"] in rivals and x["confidence"] < .35 for x in detections),
                    counts={str(c):sum(x["confidence"]>=c for x in detections) for c in (.15,.25,.35,.45)},
                    roi_iou=[round(overlap(roi,x["bbox"]),3) for x in detections],
                    target_iou=[round(overlap(box,x["bbox"]),3) for x in detections] if box else []))
            row["at"] = monotonic()
            rows.append(row)
    finally:
        video.close()
    branches = {}
    for name in (["A","B","bearing_manual","C","D","bearing_detection","bearing_tracked"] if following else ["A","B","bearing_manual"]):
        valid = [r[name][0] for r in rows if r[name][0] is not None]
        by_scan = {r["scan_ns"]:r[name][0] for r in reversed(rows) if r[name][0] is not None}
        errors = [v-1.0 for v in by_scan.values()]
        stopped = longest = 0.
        prior = None
        for r in rows:
            elapsed = r["at"] - prior if prior is not None else 0.
            if r[name][0] is None:
                stopped += elapsed
                longest = max(longest, stopped)
            else:
                stopped = 0.
            prior = r["at"]
        branches[name] = dict(frames=len(rows), valid=len(valid),
          mae_vs_1m= sum(map(abs,errors))/len(errors) if errors else None,
          rmse_vs_1m=sqrt(sum(e*e for e in errors)/len(errors)) if errors else None,
          stddev_m=pstdev(by_scan.values()) if errors else None, longest_sampled_stop_s=longest,
          distinct_valid_scans=len({r["scan_ns"] for r in rows if r[name][0] is not None}),
          median_m=median(valid) if valid else None, failures=Counter(r[name][1] for r in rows if r[name][1]))
    angles = [r["bearing_deg"] for r in rows if r["bearing_deg"] is not None]
    branches["bearing_manual"]["median_bearing_deg"] = median(angles) if angles else None
    return dict(diagnostic_only=True, distinct_matched_scans=len({r["scan_ns"] for r in rows if r["scan_ns"]}),
                branches=branches, detection_frames=detection_stats)
