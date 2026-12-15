import csv
import hashlib
import json
from pathlib import Path
from tempfile import NamedTemporaryFile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
DATA = ROOT / "data/reid_dataset"
VIDEO = ROOT / "data/test_dataset"
RESULTS = ROOT / "results/reid"
DETECTION = ROOT / "results/detection/deimv2-pico_imgsz480_conf0.15_20261125_062815/frame_results.csv"
TRACKING = ROOT / ("results/tracking/tuning/final_optimization/experiment_results/"
                   "final_validation/runs/deepocsort_repeat_1/frame_results.csv")
CONSENT = DATA / "consented_videos.csv"
CROP_FIELDS = ("crop_id", "video", "category", "scenario", "frame_index", "detection_index",
               "bbox", "detection_confidence", "crop_width", "crop_height", "person_id",
               "visibility", "annotation_status", "distance_cm", "direction", "crop_path")
LABEL_FIELDS = ("crop_id", "person_id", "visibility", "annotation_status", "reviewer", "reviewed_at",
                "image_quality", "body_coverage")
GROUP_FIELDS = ("crop_id", "suggested_group", "tracker_id", "association_iou")


def approved_videos(path):
    if not path.exists():
        return set()
    approvals = {}
    for row in read_csv(path):
        video, approved = row["video"].strip(), row["approved"].strip().lower()
        if not video or video in approvals or approved not in {"true", "false"}:
            raise ValueError("Consent CSV requires unique video paths and true/false values")
        approvals[video] = approved == "true"
    return {video for video, approved in approvals.items() if approved}


def read_csv(path):
    with path.open(encoding="utf-8-sig", newline="") as handle:
        return list(csv.DictReader(handle))


def atomic_write(path, writer, *, binary=False):
    path.parent.mkdir(parents=True, exist_ok=True)
    options = {} if binary else {"encoding": "utf-8", "newline": ""}
    with NamedTemporaryFile(mode="wb" if binary else "w", dir=path.parent, delete=False, **options) as handle:
        pending = Path(handle.name)
        try:
            with handle:
                writer(handle)
            pending.replace(path)
        finally:
            pending.unlink(missing_ok=True)


def write_csv(path, rows, fields):
    def write(handle):
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    atomic_write(path, write)


def write_json(path, obj):
    atomic_write(path, lambda handle: json.dump(obj, handle, indent=2, ensure_ascii=False, allow_nan=False))


def sha256(path):
    with path.open("rb") as handle:
        return hashlib.file_digest(handle, "sha256").hexdigest()
