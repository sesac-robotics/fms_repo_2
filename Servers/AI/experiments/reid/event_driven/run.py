"""Phase 7 offline comparison on the frozen Phase 4 review and Phase 6 pipeline."""
import argparse
from collections import Counter, defaultdict
from dataclasses import asdict
import json
from math import ceil
from pathlib import Path
from statistics import mean, pstdev
import subprocess
import sys
from time import perf_counter

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
from person_following.settings import SOURCE, load_settings
from person_following.pipeline import Following, Models, draw
from person_following.reid_policy import AppearancePolicy, POLICIES
from person_following.video import Frame, Video
from io_data import DATA, OUT as PHASE4, approved_videos, read_csv, sha256, write_json
from analysis import save_rows
from review_groups import overlap

import cv2
import numpy as np
import psutil
import torch

sys.path.insert(0, str(ROOT / "experiments/reid/recovery_optimization"))
from protocol import audit, outcome, recovery_transitions
sys.path.insert(0, str(ROOT / "experiments/person_following"))
from calibrate import camera_group

OUTPUT = ROOT / "results/reid/event_driven"
PROFILE = ROOT / "results/person_following/phase6/runs/20261130T014405374751Z/distance_profile.json"
COUNTS = dict(crossing=545, forward_backward=337, left_right=368, reappearance=503,
              robot_moving=504, rotation=507, negative=822)
SWEEPS = dict(overlap_iou=(.10, .20, .30, .50), center_proximity=(.05, .10, .15, .20),
              hold_s=(.10, .25, .50, 1.), verify_s=(.10, .25, .50, 1.))
VISIBLE = {"present", "present_missed"}


def inputs(cfg):
    prior = PHASE4 / "runs" / cfg["phase4_run"]
    frozen = json.loads((prior / "run_manifest.json").read_text())["inputs"]
    for name, digest in frozen["review"].items():
        if sha256(prior / "inputs" / name) != digest:
            raise ValueError(f"Changed reviewed input: {name}")
    seeds = {row["video"]: dict(frame=int(row["initialization_frame"]), bbox=json.loads(row["bbox"]))
             for row in read_csv(prior / "inputs/target_initialization.csv")}
    labels, annotations = defaultdict(dict), defaultdict(list)
    for row in read_csv(prior / "inputs/target_ground_truth.csv"):
        labels[row["video"]][int(row["frame_index"])] = row
    for row in read_csv(prior / "inputs/target_events.csv"):
        annotations[row["video"]].append(row)
    approved = approved_videos(DATA / "consented_videos.csv")
    clips = {}
    for name, digest in frozen["videos"].items():
        case = name.split("/")[1] if name.startswith("dynamic/") else "negative"
        if name not in approved or sha256(SOURCE / name) != digest or case in clips:
            raise ValueError(f"Unexpected, changed or nonconsented evaluation input: {case}")
        clips[case] = dict(name=name, path=SOURCE / name, seed=seeds.get(name), labels=labels[name],
                           events=annotations[name])
    if set(clips) != set(COUNTS) or len(seeds) != 6:
        raise ValueError("Frozen clip inventory differs from Phase 6")
    manifest = dict(phase4_run=cfg["phase4_run"], inputs=frozen,
                    configs={name: sha256(ROOT / name) for name in (cfg["tracker_config"], cfg["phase5_config"])},
                    phase6_distance_profile_sha256=sha256(PROFILE), expected_frames=COUNTS)
    return clips, manifest


class ReplayModels:
    """Only expose current-frame features after the real policy requests them."""
    def detect(self, _):
        return self.detections, dict(detection_ms=0., detector_forward_ms=0.)

    def encode(self, _, detections):
        crops = len(detections)
        return (self.vectors if crops else None,
                dict(reid_ms=0., reid_forward_ms=0., reid_crops=crops, reid_calls=ceil(crops / 32)))


def result_row(frame, result, case, label, grade, rss, gpu):
    reid = result["reid"]
    timing = result["timing"]
    return dict(scenario=case, frame_index=frame.index, timestamp=frame.timestamp,
                target_state=result["target_state"], target_track_id=result["track_id"], target_bbox=result["bbox"],
                target_similarity=result["reid_similarity"], tracker_event=result["event"], target_visible=result["target_visible"],
                person_detections=len(result["detections"]), manual_status=label["status"] if label else None, grade=grade,
                detection_latency_ms=timing["detection_ms"], tracking_latency_ms=timing["tracking_ms"],
                reid_latency_ms=timing["reid_ms"], event_latency_ms=timing["event_ms"],
                capture_latency_ms=frame.capture_ms, total_latency_ms=result["end_to_end_ms"],
                rss_bytes=rss, gpu_allocated_bytes=torch.cuda.memory_allocated() if gpu else None,
                gpu_reserved_bytes=torch.cuda.memory_reserved() if gpu else None, **reid)


def grade_result(case, frame_index, result, clip):
    if case == "negative":
        return "wrong_absent" if result["target_visible"] else "correct_absent"
    if frame_index <= clip["seed"]["frame"]:
        return None
    label = clip["labels"].get(frame_index)
    if not label or label["status"] == "uncertain":
        return None
    output = result["bbox"]
    if label["status"] == "absent":
        return "wrong_absent" if output else "correct_absent"
    if not label.get("bbox"):
        return "unscorable_present"
    if not output:
        return "miss"
    return "correct" if overlap(output, json.loads(label["bbox"])) >= .50 else "wrong_present"


def analyze_track(rows, clip, fps):
    timeline = [dict(event=row["tracker_event"], state=row["target_state"], target_bbox=json.dumps(row["target_bbox"]) if row["target_bbox"] else "",
                     target_track_id=row["target_track_id"]) for row in rows]
    labels_by_bbox = {index: dict(label, detection_index="") for index, label in clip["labels"].items()}
    transitions = recovery_transitions(timeline, labels_by_bbox)
    episodes, _ = audit(clip["name"], clip["labels"], clip["events"]) if clip["seed"] else ([], [])
    recovery = [outcome(episode, fps, transitions, 2.) for episode in episodes]
    crossings = []
    for event in clip["events"]:
        if event["event"] != "crossing":
            continue
        start, end = int(event["start"]), int(event["end"])
        reviewed = [row["grade"] for row in rows[start:end+1]
                    if row["grade"] in {"correct", "wrong_present", "wrong_absent", "miss"}]
        exits = [row["grade"] for row in rows[end:] if row["manual_status"] in VISIBLE
                 and row["grade"] in {"correct", "miss", "wrong_present"}]
        crossings.append(dict(start=start, end=end, checked=len(reviewed),
                              success=bool(exits and exits[0] == "correct" and
                                           not {"wrong_present", "wrong_absent"}.intersection(reviewed)) if reviewed and exits else None))
    return transitions, recovery, crossings


def accuracy(rows, transitions, recovery, crossings):
    judged = Counter(row["grade"] for row in rows)
    present = judged["correct"] + judged["wrong_present"] + judged["miss"]
    reviewed_absent = judged["wrong_absent"] + judged["correct_absent"]
    total = present + reviewed_absent
    wrong = judged["wrong_present"] + judged["wrong_absent"]
    verified = sum(r["status"] == "verified_within_budget" for r in recovery)
    return dict(present=present, correct=judged["correct"], wrong=wrong, missed=judged["miss"],
                unscorable_present=judged["unscorable_present"], absent=reviewed_absent,
                absent_false_activation=judged["wrong_absent"],
                target_correct_rate=judged["correct"]/present if present else None,
                wrong_target_rate=wrong/total if total else None, target_miss_rate=judged["miss"]/present if present else None,
                coverage=sum(row["target_visible"] for row in rows)/len(rows),
                crossing_success=sum(item["success"] is True for item in crossings),
                crossing_evaluable=sum(item["success"] is not None for item in crossings),
                recovered=len(transitions), recovery_episodes=len(recovery), verified_recovery=verified,
                verified_recovery_rate=verified/len(recovery) if recovery else None,
                false_recovery=sum(r["evidence"] in {"exact_false", "continuity_conflict"} for r in transitions),
                unverified_recovery=sum(r["evidence"] == "unverified" for r in transitions),
                recovery_lower_s_mean=mean(r["recovery_lower_s"] for r in recovery if r["recovery_lower_s"] is not None)
                if any(r["recovery_lower_s"] is not None for r in recovery) else None,
                recovery_upper_s_mean=mean(r["recovery_upper_s"] for r in recovery if r["recovery_upper_s"] is not None)
                if any(r["recovery_upper_s"] is not None for r in recovery) else None)


def summarize(rows, transitions, recovery, crossings, measured):
    output = accuracy(rows, transitions, recovery, crossings)
    calls = sum(row["reid_call_count"] for row in rows)
    executed = sum(row["reid_executed"] for row in rows)
    candidates = sum(bool(row["person_detections"]) for row in rows)
    output.update(frames=len(rows), reid_calls=calls, reid_frames=executed, candidate_frames=candidates,
                  reid_crops=sum(row["reid_crop_count"] for row in rows), reid_frame_rate=executed/len(rows),
                  reid_candidate_rate=executed/candidates if candidates else None)
    if measured:
        for field in ("detection", "tracking", "reid", "event", "capture", "total"):
            array = np.asarray([r[field+"_latency_ms"] for r in rows])
            for name, value in zip(("mean", "p95", "p99"), (array.mean(), *np.percentile(array, (95, 99)))):
                output[field+"_"+name+"_ms"] = float(value)
        total = sum(r["total_latency_ms"] for r in rows)/1000
        output.update(effective_fps=len(rows)/total, processing_s=total,
                      reid_total_ms=sum(r["reid_latency_ms"] for r in rows))
        for field in ("rss_bytes", "gpu_allocated_bytes", "gpu_reserved_bytes"):
            values = [r[field] for r in rows if r[field] is not None]
            if values:
                output[field+"_mean"] = mean(values)
                output[field+"_peak_sampled"] = max(values)
    return output


def prepare_cache(root, cfg, clips):
    folder = root / "cache"
    folder.mkdir(exist_ok=True)
    models = Models(dict(cfg, reid_execution={"mode": "every_frame"}))
    for case, clip in clips.items():
        path = folder / (case+".npz")
        if path.exists():
            continue
        video = Video(clip["path"])
        detections, vectors = [], []
        try:
            while (frame := video.read()) is not None:
                found, features, _ = models.infer(frame.image)
                detections.append(found)
                if features is not None:
                    vectors.extend(features)
                shape = frame.image.shape
        finally:
            video.close()
        if len(detections) != COUNTS[case]:
            raise ValueError(f"{case}: incorrect cache size")
        temp = folder / (case+".part.npz")
        np.savez_compressed(temp, detections=json.dumps(detections), vectors=np.asarray(vectors),
                            shape=shape, fps=video.fps)
        temp.replace(path)
        print("Cached", case, len(detections), flush=True)


def replay(path, models):
    with np.load(path) as data:
        groups = json.loads(str(data["detections"]))
        vectors = data["vectors"]
        image = np.empty(data["shape"], dtype=np.uint8)
        fps = float(data["fps"])
    offset = 0
    for index, detections in enumerate(groups):
        end = offset + len(detections)
        models.detections = detections
        models.vectors = vectors[offset:end]
        offset = end
        yield Frame(index, index/fps, image, 0., 0.), fps


def live_frames(clip):
    video = Video(clip["path"])
    try:
        while (frame := video.read()) is not None:
            yield frame, video.fps
    finally:
        video.close()


def run_policy(root, key, policy, measured, clips, cfg, *, limit=None, annotated=False):
    folder = root / key
    expected = dict(policy=asdict(policy), measured=measured, limit=limit, annotated=annotated)
    marker = folder / "complete.json"
    if marker.exists():
        stored = json.loads(marker.read_text())
        if stored["settings"] != expected:
            raise ValueError(f"Resume settings differ: {folder}")
        return stored["all"]
    folder.mkdir(parents=True, exist_ok=True)
    cfg = dict(cfg, reid_execution=asdict(policy))
    start = perf_counter()
    models = Models(cfg) if measured else ReplayModels()
    loaded_ms = (perf_counter()-start)*1000 if measured else None
    gpu = measured and torch.device(cfg["device"]).type == "cuda"
    if measured:
        warm = Video(clips["crossing"]["path"])
        try:
            frame = warm.read()
            for _ in range(12):
                models.infer(frame.image)
        finally:
            warm.close()
        if gpu:
            torch.cuda.synchronize()
            torch.cuda.reset_peak_memory_stats()
    proc = psutil.Process()
    all_rows, all_transitions, all_recovery, all_crossings, summaries = [], [], [], [], []
    profile = json.loads(PROFILE.read_text())
    for case, clip in clips.items():
        group = camera_group(json.loads(clip["path"].with_suffix(".json").read_text()))
        matched = group and all(group[k] == profile[k] for k in group)
        run = Following(models, cfg, case, seed=clip["seed"], profile=profile if matched else None)
        rows = []
        writer = None
        sequence = live_frames(clip) if measured else replay(root.parent / "cache" / (case+".npz"), models)
        try:
            for frame, fps in sequence:
                if gpu:
                    torch.cuda.synchronize()
                result = run.process(frame)
                label = clip["labels"].get(frame.index)
                grade = grade_result(case, frame.index, result, clip)
                rows.append(result_row(frame, result, case, label, grade, proc.memory_info().rss if measured else None, gpu))
                if annotated and case in {"crossing", "reappearance"}:
                    if writer is None:
                        writer = cv2.VideoWriter(str(folder/(case+".mp4")), cv2.VideoWriter_fourcc(*"mp4v"),
                                                 fps, frame.image.shape[:2][::-1])
                        if not writer.isOpened():
                            raise OSError("Cannot write annotated video")
                    writer.write(draw(frame.image, result))
                if limit and len(rows) == limit:
                    break
        finally:
            sequence.close()
            if writer is not None:
                writer.release()
        if len(rows) != (min(limit, COUNTS[case]) if limit else COUNTS[case]):
            raise ValueError(f"Frame count differs in {case}: {len(rows)}")
        if not limit and clip["seed"] and run.seed_outcome != "matched_by_iou":
            raise ValueError(f"Frozen target could not be seeded in {case}")
        transitions, recovery, crossings = analyze_track(rows, clip, fps) if not limit else ([], [], [])
        for records, destination in ((transitions, all_transitions), (recovery, all_recovery), (crossings, all_crossings)):
            destination.extend(dict(record, scenario=case) for record in records)
        summaries.append(dict(scenario=case, **summarize(rows, transitions, recovery, crossings, measured)))
        all_rows.extend(rows)
    total = summarize(all_rows, all_transitions, all_recovery, all_crossings, measured)
    total["model_load_ms"] = loaded_ms
    if gpu:
        total["gpu_allocated_bytes_peak"] = torch.cuda.max_memory_allocated()
        total["gpu_reserved_bytes_peak"] = torch.cuda.max_memory_reserved()
    save_rows(folder / "frames.csv", all_rows)
    save_rows(folder / "summary.csv", [dict(scenario="all", **total), *summaries])
    for name, records in (("recoveries", all_transitions), ("reappearance", all_recovery), ("crossings", all_crossings)):
        write_json(folder / (name+".json"), records)
    write_json(marker, dict(settings=expected, all=total))
    print(key, len(all_rows), "correct", total["correct"], "wrong", total["wrong"], "calls", total["reid_calls"],
          "ms", total.get("total_mean_ms"), flush=True)
    return total


def rank(result):
    return (result["wrong"], result["false_recovery"], -result["correct"], -result["verified_recovery"],
            result["unverified_recovery"], result["reid_calls"], result["reid_crops"])


def tune(root, cfg, clips):
    choice = {}
    sweep = []
    for mode in POLICIES:
        policy = AppearancePolicy(mode=mode)
        metrics = run_policy(root / "replay", "initial_"+mode, policy, False, clips, cfg)
        sweep.append(dict(stage="initial", parameter="", value=None, **asdict(policy), **metrics))
    evidence = {}
    for mode in ("event_driven", "hybrid"):
        initial_trace = read_csv(root / "replay" / ("initial_"+mode) / "frames.csv")
        gaps = [float(row[field]) for row in initial_trace
                for field in ("motion_cost_gap", "motion_competitor_gap") if row[field] != ""
                and float(row[field]) > 0]
        limit = cfg["tracker"]["match_thresh"]
        headrooms = [limit-float(row["motion_best_cost"]) for row in initial_trace
                     if row["motion_best_cost"] != "" and float(row["motion_best_cost"]) < limit]
        start = AppearancePolicy(mode=mode)
        sweep_values = dict(SWEEPS)
        evidence[mode] = {}
        for field, observations in (("cost_margin", gaps), ("cost_headroom", headrooms)):
            relevant = [value for value in observations if 0 < value <= 1]
            quantiles = [round(float(value), 4) for value in np.percentile(relevant, (10, 25, 50, 90))] if relevant else []
            evidence[mode][field] = dict(samples=len(relevant), quantile_10_25_50_90=quantiles)
            sweep_values[field] = tuple(sorted({getattr(start, field), *quantiles[:3]}))
        winners = {}
        finalists = []
        for field, candidates in sweep_values.items():
            if field == "verify_s" and mode != "hybrid":
                continue
            individual = []
            for value in candidates:
                policy = AppearancePolicy(**dict(asdict(start), **{field: value}))
                metrics = run_policy(root / "replay", f"{mode}_{field}_{value:g}", policy, False, clips, cfg)
                individual.append((policy, metrics))
                sweep.append(dict(stage="individual", parameter=field, value=value, **asdict(policy), **metrics))
            best = min(individual, key=lambda item: rank(item[1]))
            finalists.append(best)
            winners[field] = getattr(best[0], field)
        for index, params in enumerate((winners, {f: winners[f] for f in ("overlap_iou", "center_proximity")})):
            policy = AppearancePolicy(**dict(asdict(start), **params))
            metrics = run_policy(root / "replay", f"{mode}_combined_{index}", policy, False, clips, cfg)
            finalists.append((policy, metrics))
            sweep.append(dict(stage="combination", parameter="", value=None, **asdict(policy), **metrics))
        choice[mode] = asdict(min(finalists, key=lambda item: rank(item[1]))[0])
    write_json(root / "motion_cost_distribution.json", evidence)
    save_rows(root / "sweep.csv", sweep)
    write_json(root / "policies.json", choice)
    return choice


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("stage", choices=("smoke", "cache", "tune", "benchmark", "one"))
    ap.add_argument("--output", type=Path, default=OUTPUT)
    ap.add_argument("--key")
    ap.add_argument("--policy")
    ap.add_argument("--repeat", type=int, default=3)
    args = ap.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    cfg = load_settings()
    clips, manifest = inputs(cfg)
    stamp = args.output / "experiment_manifest.json"
    environment = dict(torch=torch.__version__, cuda=torch.version.cuda, ultralytics=__import__("ultralytics").__version__,
                       device=cfg["device"], gpu=torch.cuda.get_device_name() if torch.cuda.is_available() else None)
    manifest.update(environment=environment, benchmark=dict(warmup_frames=12, warmup_video="crossing",
                    latency="sequential video read plus processing through target information, excluding output serialization and rendering",
                    repetitions=args.repeat, processing="fresh model process per policy and repetition"))
    if stamp.exists() and json.loads(stamp.read_text()) != manifest:
        raise ValueError("Experiment provenance differs from the existing output")
    write_json(stamp, manifest)
    if args.stage == "smoke":
        for mode in ("every_frame", "event_driven", "tracking_only"):
            run_policy(args.output / "smoke", mode, AppearancePolicy(mode=mode), True, clips, cfg, limit=18)
    elif args.stage == "cache":
        prepare_cache(args.output, cfg, clips)
    elif args.stage == "tune":
        tune(args.output, cfg, clips)
    elif args.stage == "one":
        run_policy(args.output / "benchmark", args.key, AppearancePolicy(**json.loads(args.policy)), True, clips, cfg)
    else:
        policies = json.loads((args.output / "policies.json").read_text())
        for repeat in range(args.repeat):
            for mode in POLICIES[repeat:] + POLICIES[:repeat]:
                policy = policies.get(mode, asdict(AppearancePolicy(mode=mode)))
                subprocess.run([sys.executable, __file__, "one", "--output", str(args.output), "--key",
                                f"{mode}_{repeat+1}", "--repeat", str(args.repeat), "--policy", json.dumps(policy)], check=True)


if __name__ == "__main__":
    main()
