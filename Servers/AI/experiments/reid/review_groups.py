"""Suggest review groups using saved, same-frame tracking associations."""
from collections import Counter, defaultdict
import hashlib
import json
import math

from common import GROUP_FIELDS, read_csv

PRIORITY = ("crossing", "reappearance", "robot_moving")


def overlap(a, b):
    try:
        ax, ay, ar, ab = map(float, a)
        bx, by, br, bb = map(float, b)
    except (TypeError, ValueError):
        return 0.0
    if (not all(map(math.isfinite, (ax, ay, ar, ab, bx, by, br, bb))) or
            min(ar-ax, ab-ay, br-bx, bb-by) <= 0):
        return 0.0
    shared = max(0, min(ar, br)-max(ax, bx)) * max(0, min(ab, bb)-max(ay, by))
    return shared / ((ar-ax)*(ab-ay) + (br-bx)*(bb-by) - shared)


def group_id(crop_id):
    return "G" + hashlib.sha256(crop_id.encode()).hexdigest()[:15]


def suggest(crops, tracking_file, min_iou=.30, max_gap=16, max_group=24):
    tracks = {}
    frames = {(row["video"], int(row["frame_index"])) for row in crops}
    if tracking_file and tracking_file.exists():
        for row in read_csv(tracking_file):
            frame = row["video"], int(row["frame_index"])
            if frame in frames:
                if frame in tracks:
                    raise ValueError(f"Duplicate tracking frame: {frame}")
                tracks[frame] = json.loads(row["tracks"])
    latest = {}
    output = []
    for crop in sorted(crops, key=lambda c: (c["video"], int(c["frame_index"]), int(c["detection_index"]))):
        video, frame = crop["video"], int(crop["frame_index"])
        frame_tracks = tracks.get((video, frame), [])
        matching = [track for track in frame_tracks if track.get("detection_index") == int(crop["detection_index"])]
        track = matching[0] if len(matching) == 1 else None
        tid, score = "", ""
        gid = group_id(crop["crop_id"])
        if track is not None and sum(t.get("track_id") == track["track_id"] for t in frame_tracks) == 1:
            iou = overlap(json.loads(crop["bbox"]), track["bbox"])
            if iou >= min_iou:
                tid, score = str(track["track_id"]), round(iou, 5)
                previous, previous_frame, count = latest.get((video, tid), (gid, -max_gap-1, 0))
                if 0 < frame-previous_frame <= max_gap and count < max_group:
                    gid = previous
                latest[(video, tid)] = gid, frame, count+1 if gid == previous else 1
        output.append(dict(zip(GROUP_FIELDS, (crop["crop_id"], gid, tid, score))))
    return output


def ordered_groups(crops, suggestions, overrides):
    grouped = defaultdict(list)
    for crop in crops:
        key = crop["crop_id"]
        suggestion = suggestions.get(key, {})
        gid = overrides.get(key) or suggestion.get("suggested_group") or group_id(key)
        grouped[gid].append(dict(crop, review_group=gid, tracker_id=suggestion.get("tracker_id", ""),
                                 association_iou=suggestion.get("association_iou", "")))
    groups = [sorted(rows, key=lambda r: (int(r["frame_index"]), int(r["detection_index"])))
              for rows in grouped.values()]
    def sort_key(group):
        row = group[0]
        rank = PRIORITY.index(row["scenario"]) if row["scenario"] in PRIORITY else len(PRIORITY)
        return (rank, row["category"], row["direction"], int(row["distance_cm"] or 0), row["video"],
                int(row["frame_index"]), int(row["detection_index"]))
    return sorted(groups, key=sort_key)


def group_counts(rows):
    counts = Counter(row["suggested_group"] for row in rows)
    return dict(suggested_groups=len(counts), singleton_groups=sum(n == 1 for n in counts.values()),
                tracker_matched_crops=sum(bool(row["tracker_id"]) for row in rows))
