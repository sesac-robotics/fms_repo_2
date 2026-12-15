"""Build crops from the fixed detector CSV using approved videos."""
import argparse
from collections import Counter, defaultdict
import hashlib
import json
import math
from pathlib import Path

from common import (CROP_FIELDS, DATA, DETECTION, GROUP_FIELDS, LABEL_FIELDS, TRACKING, VIDEO,
                    approved_videos, atomic_write, read_csv, sha256, write_csv, write_json)
from review_groups import group_counts, suggest


def clip(box, width, height):
    left, top, right, bottom = map(float, box)
    if not all(map(math.isfinite, (left, top, right, bottom))) or left >= right or top >= bottom:
        raise ValueError("invalid xyxy")
    x1, y1 = max(0, math.floor(left)), max(0, math.floor(top))
    x2, y2 = min(width, math.ceil(right)), min(height, math.ceil(bottom))
    if x2 <= x1 or y2 <= y1:
        raise ValueError("outside image")
    return x1, y1, x2, y2


def plan(detection, config):
    videos = defaultdict(list)
    seen = set()
    for row in read_csv(detection):
        video = row["video"]
        parts = Path(video).parts
        if Path(video).is_absolute() or ".." in parts or len(parts) < 2:
            raise ValueError(f"Unexpected video path: {video!r}")
        category = row["category"]
        scenario = parts[1] if category == "dynamic" else category
        if parts[0] != category or (category == "static" and len(parts) != 4):
            raise ValueError(f"Unexpected video category/path: {video!r}")
        index = int(row["frame_index"])
        if (video, index) in seen or index < 0:
            raise ValueError(f"Duplicate/invalid frame: {video} {index}")
        seen.add((video, index))
        stride = config["scenario_stride"].get(scenario, config["default_stride"])
        for window in config.get("windows", {}).get(video, []):
            if window["start"] <= index <= window["end"]:
                stride = window["stride"]
                break
        if stride < 1:
            raise ValueError("Stride must be positive")
        if index % stride == 0:
            videos[video].append((index, category, scenario, json.loads(row["detections"])))
    return dict(videos), len(seen)


def build(detection, video_root, output, config, approval=None, tracking=None):
    manifest = output / "crop_manifest.csv"
    if approval is None:
        approval = output / "consented_videos.csv"
    videos, frame_count = plan(detection, config)
    approved = approved_videos(approval)
    if unknown := approved - videos.keys():
        raise ValueError(f"Unknown approved videos: {sorted(unknown)}")
    summary_file = output / "dataset_summary.json"
    summary = {"source_frames": frame_count, "source_videos": len(videos),
               "source_sha256": sha256(detection), "sampling": config,
               "approved_videos": len(approved),
               "planned_candidates": sum(len(d) for v in videos.values() for _, _, _, d in v)}
    counts = Counter()
    for sampled in videos.values():
        for _, _, scenario, detections in sampled:
            counts.setdefault(scenario, 0)
            counts[scenario] += len(detections)
    summary["planned_candidates_by_scenario"] = dict(sorted(counts.items()))
    if tracking is not None and not tracking.is_file():
        raise FileNotFoundError(f"Saved tracker CSV unavailable: {tracking}")
    if tracking is not None:
        summary["tracking_source"] = str(tracking)
        summary["tracking_sha256"] = sha256(tracking)
    if manifest.exists():
        existing = json.loads(summary_file.read_text(encoding="utf-8"))
        if any(existing.get(key) != summary.get(key) for key in ("source_sha256", "sampling")):
            raise ValueError("Use a fresh output directory for a different detector CSV or sampling plan")
    else:
        existing = {}
    if not approved:
        summary["status"] = "awaiting_consent_confirmation"
        if not existing:
            write_json(summary_file, summary)
        return summary
    import cv2

    invalid_file = output / "invalid_crops.csv"
    rows = read_csv(manifest) if manifest.exists() else []
    invalid = read_csv(invalid_file) if existing and invalid_file.exists() else []
    processed = set(existing.get("processed_videos", ())) | {row["video"] for row in rows}
    invalid = [row for row in invalid if row["video"] in processed]
    for video in sorted(approved - processed):
        if video not in approved_videos(approval):
            raise ValueError("Video consent changed during crop extraction")
        path = video_root / video
        capture = cv2.VideoCapture(str(path))
        position = -1
        try:
            if not capture.isOpened():
                raise OSError(f"Cannot open {path}")
            for frame, category, scenario, detections in sorted(videos[video]):
                while position < frame:
                    if not capture.grab():
                        raise OSError(f"Cannot decode {video} frame {frame}")
                    position += 1
                if not detections:
                    continue
                ok, image = capture.retrieve()
                if not ok:
                    raise OSError(f"Cannot retrieve {video} frame {frame}")
                parts = Path(video).parts
                for index, detection_row in enumerate(detections):
                    crop_id = hashlib.sha256(f"{video}:{frame}:{index}".encode()).hexdigest()[:24]
                    raw = detection_row.get("bbox")
                    try:
                        x1, y1, x2, y2 = clip(raw, image.shape[1], image.shape[0])
                    except (TypeError, ValueError) as error:
                        invalid.append(dict(crop_id=crop_id, video=video, frame_index=frame,
                                            detection_index=index, bbox=json.dumps(raw), reason=str(error)))
                        continue
                    relative = f"crops/{crop_id}.jpg"
                    destination = output / relative
                    destination.parent.mkdir(parents=True, exist_ok=True)
                    ok, encoded = cv2.imencode(".jpg", image[y1:y2, x1:x2])
                    if not ok:
                        raise OSError(f"Cannot write {destination}")
                    atomic_write(destination, lambda handle: handle.write(encoded.tobytes()), binary=True)
                    rows.append(dict(crop_id=crop_id, video=video, category=category, scenario=scenario,
                                     frame_index=frame, detection_index=index, bbox=json.dumps([x1, y1, x2, y2]),
                                     detection_confidence=detection_row["confidence"], crop_width=x2-x1,
                                     crop_height=y2-y1, person_id="", visibility="", annotation_status="pending",
                                     distance_cm=int(parts[2][:-2]) if category == "static" else "",
                                     direction=parts[1] if category == "static" else "", crop_path=relative))
        finally:
            capture.release()
    write_csv(invalid_file, invalid, ("crop_id", "video", "frame_index", "detection_index", "bbox", "reason"))
    if not (output / "identity_annotations.csv").exists():
        write_csv(output / "identity_annotations.csv", [], LABEL_FIELDS)
    (output / "splits").mkdir(exist_ok=True)
    active_rows = [row for row in rows if row["video"] in approved]
    grouped = suggest(rows, tracking)
    write_csv(output / "review_groups.csv", grouped, GROUP_FIELDS)
    active_ids = {row["crop_id"] for row in active_rows}
    summary.update(status="built", crops=len(active_rows), invalid_crops=sum(row["video"] in approved for row in invalid),
                   processed_videos=sorted(processed | approved),
                   crops_by_scenario=dict(Counter(row["scenario"] for row in active_rows)),
                   **group_counts([row for row in grouped if row["crop_id"] in active_ids]))
    write_csv(manifest, rows, CROP_FIELDS)
    write_json(summary_file, summary)
    return summary


def main():
    import fcntl

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--detection", type=Path, default=DETECTION)
    parser.add_argument("--video-root", type=Path, default=VIDEO)
    parser.add_argument("--output", type=Path, default=DATA)
    parser.add_argument("--consent-list", type=Path, help="CSV columns video,approved. Confirm affirmative consent first.")
    parser.add_argument("--tracking", type=Path, default=TRACKING, help="Saved tracker frame_results.csv")
    parser.add_argument("--sampling", type=Path, default=Path(__file__).parent / "configs/sampling.json")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    with (args.output / ".prepare.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        summary = build(args.detection, args.video_root, args.output, json.loads(args.sampling.read_text()),
                        args.consent_list, args.tracking)
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
