"""Shared inputs and validation for the target-only experiment."""
from collections import defaultdict
import json
from pathlib import Path, PurePosixPath
import sys

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from common import DATA, DETECTION, RESULTS, ROOT, VIDEO, approved_videos, atomic_write, read_csv, sha256, write_csv, write_json
from prepare_dataset import clip

OUT = RESULTS / "target_tracking"
REVIEW = OUT / "review"
TRACKER_YAML = ROOT / "results/tracking/tuning/final_optimization/final_configs/deepocsort.yaml"
SETTINGS = HERE / "experiment.yaml"
INIT_FIELDS = ("video", "target_id", "initialization_frame", "detection_index", "bbox")
GT_FIELDS = ("video", "frame_index", "status", "detection_index", "bbox")
EVENT_FIELDS = ("video", "event", "start", "end")
SPLIT_FIELDS = ("video", "role")
STATUSES = ("present", "present_missed", "absent", "uncertain")
EVENTS = ("crossing", "occlusion", "loss", "reappearance", "target_absent", "uncertain")
PRIORITY = ("crossing", "reappearance", "robot_moving")
FIXED = dict(tracker_type="deepocsort", track_buffer=60, match_thresh=.90, track_high_thresh=.30,
             track_low_thresh=.10, new_track_thresh=.70, fuse_score=True, delta_t=3, inertia=.30,
             gmc_method="none", use_byte=False)


def settings():
    return yaml.safe_load(SETTINGS.read_text(encoding="utf-8"))


def tracker_settings():
    args = yaml.safe_load(TRACKER_YAML.read_text(encoding="utf-8"))
    if any(args.get(key) != value for key, value in FIXED.items()) or args.get("with_reid") is not False:
        raise ValueError("최적화된 Deep OC-SORT 설정이 기대한 고정값과 다릅니다.")
    return args


def load_videos(detection=DETECTION, video_root=VIDEO, consent=DATA / "consented_videos.csv"):
    approved = approved_videos(consent)
    videos = {}
    for row in read_csv(detection):
        path, category = row["video"], row["category"]
        parts = PurePosixPath(path).parts
        if path not in approved or category not in {"dynamic", "negative"}:
            continue
        if len(parts) < 2 or parts[0] != category or ".." in parts:
            raise ValueError("Invalid video path")
        item = videos.setdefault(path, dict(category=category, scenario=parts[1] if category=="dynamic" else category,
                                            frames={}))
        index = int(row["frame_index"])
        if index in item["frames"]:
            raise ValueError(f"Repeated frame {path}:{index}")
        item["frames"][index] = json.loads(row["detections"])
    for path, item in videos.items():
        if sorted(item["frames"]) != list(range(len(item["frames"]))):
            raise ValueError(f"Non-contiguous source frames: {path}")
        if not (video_root / path).is_file():
            raise FileNotFoundError(path)
    return dict(sorted(videos.items(), key=lambda p: (
        PRIORITY.index(p[1]["scenario"]) if p[1]["scenario"] in PRIORITY else len(PRIORITY), p[0])))


def file_rows(folder, name):
    path = folder / name
    return read_csv(path) if path.is_file() else []


def records(folder=REVIEW):
    return dict(initialization=file_rows(folder, "target_initialization.csv"),
                ground_truth=file_rows(folder, "target_ground_truth.csv"),
                events=file_rows(folder, "target_events.csv"), splits=file_rows(folder, "video_roles.csv"))


def suggested_frames(item, initialization, events, config):
    start = int(initialization["initialization_frame"])
    last = len(item["frames"])-1
    interval = config["review"]["priority_stride"] if item["scenario"] in PRIORITY else config["review"]["stride"]
    frames = set(range(start, last+1, interval)) | {last}
    for event in events:
        if event["event"] == "uncertain":
            continue
        left, right = int(event["start"]), int(event["end"])
        pad = config["review"]["event_padding"]
        frames.update(range(max(start, left-pad), min(last, right+pad)+1, config["review"]["event_stride"]))
        frames.update({left, right} & set(range(start, last+1)))
    return sorted(frames)


def validate_review(videos, review, config, *, allow_sparse_events=False):
    initial = {r["video"]: r for r in review["initialization"]}
    splits = {r["video"]: r["role"] for r in review["splits"]}
    gt, events = defaultdict(dict), defaultdict(list)
    issues = []
    for row in review["ground_truth"]:
        index = int(row["frame_index"])
        if index in gt[row["video"]] or row["status"] not in STATUSES:
            raise ValueError("Invalid or duplicate ground-truth frame")
        gt[row["video"]][index] = row
    for row in review["events"]:
        events[row["video"]].append(row)
    if len(initial) != len(review["initialization"]) or len(splits) != len(review["splits"]):
        raise ValueError("Duplicate initialization or video role")
    if sum(item["category"] == "dynamic" for item in videos.values()) != 6:
        issues.append("승인된 Dynamic 영상 6개가 필요합니다.")
    for video, item in videos.items():
        if item["category"] == "negative":
            continue
        row = initial.get(video)
        if not row:
            issues.append(f"{item['scenario']}: 최초 대상 지정 필요")
            continue
        frame, index = int(row["initialization_frame"]), int(row["detection_index"])
        if row["target_id"] != "target-1" or frame not in item["frames"] or not 0 <= index < len(item["frames"][frame]):
            raise ValueError(f"Invalid initialization: {video}")
        if json.loads(row["bbox"]) != item["frames"][frame][index]["bbox"]:
            raise ValueError(f"Initialization bbox does not match the frozen detections: {video}")
        for k, label in gt[video].items():
            if k not in item["frames"]:
                raise ValueError(f"Ground truth outside video: {video}:{k}")
            if label["status"] == "present" and label["detection_index"] != "":
                di = int(label["detection_index"])
                if not 0 <= di < len(item["frames"][k]) or json.loads(label["bbox"]) != item["frames"][k][di]["bbox"]:
                    raise ValueError(f"Ground-truth detection mismatch: {video}:{k}")
            if label["status"] == "present" and not label["bbox"]:
                raise ValueError(f"Missing target box: {video}:{k}")
        if frame in gt[video]:
            at_start = gt[video][frame]
            if at_start["status"] != "present" or str(index) != at_start["detection_index"]:
                raise ValueError(f"Initial target and the review frame disagree: {video}")
        for event in events[video]:
            start, end = int(event["start"]), int(event["end"])
            if event["event"] not in EVENTS or not frame <= start <= end < len(item["frames"]):
                raise ValueError(f"Invalid event interval: {video}")
        required = {"crossing"} if item["scenario"] == "crossing" and not allow_sparse_events else (
            {"loss","reappearance"} if item["scenario"] == "reappearance" else set())
        for event in sorted(required - {event["event"] for event in events[video]}):
            issues.append(f"{item['scenario']}: {event} 이벤트 저장 필요")
        scheduled = set(suggested_frames(item, row, events[video], config))
        for event in events[video]:
            if event["event"]=="uncertain":
                left,right = int(event["start"]),int(event["end"])
                for sampled in scheduled:
                    if sampled != frame and left<=sampled<=right:
                        gt[video].setdefault(sampled,dict(status="uncertain",detection_index="",bbox=""))
        gt[video] = {k:label for k,label in gt[video].items() if k in scheduled}
        required_frames = set(suggested_frames(item,row,[],config)) if allow_sparse_events else scheduled
        needed = required_frames - set(gt[video]) - {frame}
        if needed:
            issues.append(f"{item['scenario']}: 추천 프레임 {len(needed)}개 미검토")
        if not any(k > frame and label["status"] in {"present", "present_missed"} for k, label in gt[video].items()):
            issues.append(f"{item['scenario']}: 초기화 이후 대상 존재 확인 필요")
    if any(role not in {"calibration", "test"} for role in splits.values()):
        raise ValueError("Invalid video role")
    active_dynamic = {video for video, item in videos.items() if item["category"] == "dynamic"}
    calibration = {video for video in active_dynamic if splits.get(video)=="calibration"}
    if calibration == active_dynamic and calibration:
        issues.append("최소 한 개의 Test 영상이 필요합니다.")
    return initial, gt, events, calibration, issues


def valid_detections(raw, shape):
    result = []
    for index, row in enumerate(raw):
        try:
            bbox = clip(row["bbox"], shape[1], shape[0])
            score = float(row["confidence"])
            if not 0 <= score <= 1:
                continue
        except (KeyError, ValueError, TypeError):
            continue
        result.append(dict(index=index, bbox=bbox, confidence=score))
    return result
