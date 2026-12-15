"""Run the existing Hybrid pipeline on the approved offline corpus in a prepared runtime."""

import argparse
from collections import Counter
import json
import os
from pathlib import Path
import sys
from time import perf_counter


HISTORICAL = Path("/root/fms_repo_2/Servers/AI/results")
DETECTION_CACHE = HISTORICAL / "detection/deimv2-pico_imgsz480_conf0.15_20261125_062815/frame_results.csv"


def configure_offline(runtime):
    def owned(path):
        return not isinstance(path, int) and Path(os.fsdecode(path)).resolve().is_relative_to(runtime)

    def guard(event, args):
        if event == "open":
            path, mode, flags = args
            writing = (mode and any(c in mode for c in "wax+")) or (
                flags and flags & (os.O_WRONLY | os.O_RDWR | os.O_CREAT | os.O_TRUNC | os.O_APPEND)
            )
            if writing and not owned(path):
                raise PermissionError(f"Regression write outside its runtime: {path}")
        if event in {"os.mkdir", "os.remove", "os.rmdir", "os.chmod", "os.utime", "os.truncate"} and not owned(args[0]):
            raise PermissionError(f"Regression mutation outside its runtime: {event}")
        if event in {"os.rename", "os.link", "os.symlink"} and not all(owned(path) for path in args[:2]):
            raise PermissionError(f"Regression mutation outside its runtime: {event}")
        if event in {"socket.connect", "socket.bind", "socket.getaddrinfo", "socket.gethostbyname"}:
            raise PermissionError(f"Regression uses only local video files: {event}")

    sys.addaudithook(guard)
    cache = Path(os.environ.get("XDG_CACHE_HOME") or (Path.home() / ".cache"))
    os.environ.setdefault("HF_HOME", str(cache / "huggingface"))
    temporary = runtime / "regression-tmp"
    temporary.mkdir(exist_ok=True)
    os.environ.update(FOLLOW_CONFIG=str(runtime / "person_following/control.yaml"),
                      TMPDIR=str(temporary), XDG_CACHE_HOME=str(temporary),
                      MPLCONFIGDIR=str(temporary / "matplotlib"), YOLO_CONFIG_DIR=str(temporary / "yolo"),
                      TORCH_HOME=str(temporary / "torch"), CUDA_CACHE_DISABLE="1",
                      HF_HUB_OFFLINE="1", YOLO_OFFLINE="true", YOLO_AUTOINSTALL="false")


def inputs(runtime, cfg):
    from io_data import DATA, VIDEO, approved_videos, read_csv, sha256

    consent = DATA / "consented_videos.csv"
    approved = approved_videos(consent)
    indices = {}
    for row in read_csv(DETECTION_CACHE):
        indices.setdefault(row["video"], []).append(int(row["frame_index"]))
    if len(approved) != 25 or set(indices) != approved:
        raise ValueError("Approved videos and historical frame inventory disagree")
    dataset = VIDEO.resolve(strict=True)
    clips = {}
    for key in sorted(approved):
        path = (dataset / key).resolve(strict=True)
        if path.relative_to(dataset).as_posix() != key or path.suffix != ".mp4":
            raise ValueError(f"Invalid video path: {key}")
        if sorted(indices[key]) != list(range(len(indices[key]))):
            raise ValueError(f"Noncontiguous historical frame inventory: {key}")
        clips[key] = dict(frames=len(indices[key]), sha256=sha256(path))
    phase4 = Path("reid/target_tracking/runs") / cfg["phase4_run"] / "inputs"
    seed_file = runtime / "results" / phase4 / "target_initialization.csv"
    truth_file = HISTORICAL / phase4 / "target_ground_truth.csv"
    seeds = {}
    labels = {}
    for row in read_csv(seed_file):
        key, frame = row["video"], int(row["initialization_frame"])
        if key in seeds or key not in clips or not 0 <= frame < clips[key]["frames"]:
            raise ValueError(f"Invalid reviewed seed: {key}:{frame}")
        seeds[key] = dict(frame=frame, bbox=json.loads(row["bbox"]))
    for row in read_csv(truth_file):
        key, frame = row["video"], int(row["frame_index"])
        if key not in seeds or (key, frame) in labels or not 0 <= frame < clips[key]["frames"]:
            raise ValueError(f"Invalid reviewed target label: {key}:{frame}")
        labels[key, frame] = row
    manifest = dict(videos=clips, counts=dict(seeds=len(seeds), target_labels=len(labels)),
                    inputs={name: sha256(path) for name, path in
                            dict(consent=consent, frame_inventory=DETECTION_CACHE,
                                 seed=seed_file, labels=truth_file).items()})
    if manifest["counts"] != dict(seeds=6, target_labels=85):
        raise ValueError("Frozen target review inventory differs")
    return manifest, seeds, labels


def replay(output, cfg, manifest, seeds, labels):
    import numpy as np
    import psutil
    import torch
    from benchmark import score
    from person_following.pipeline import Following, Models
    from person_following.settings import SOURCE
    from person_following.video import Video

    models = Models(cfg)
    manifest["runtime"] = dict(
        python=sys.version.split()[0], torch=str(torch.__version__), cuda=torch.version.cuda,
        accelerator=torch.cuda.get_device_name(cfg["device"]),
        matmul_tf32=torch.backends.cuda.matmul.allow_tf32, cudnn_tf32=torch.backends.cudnn.allow_tf32,
    )
    first_seeded = SOURCE / sorted(seeds)[0]
    warm = Video(first_seeded)
    try:
        frame = warm.read()
        for _ in range(12):
            models.infer(frame.image)
    finally:
        warm.close()

    process = psutil.Process()
    rss_peak = process.memory_info().rss
    gpu = torch.device(cfg["device"])
    torch.cuda.reset_peak_memory_stats(gpu)
    cpu_start = process.cpu_times()
    started = perf_counter()
    timings = {name: [] for name in ("capture_ms", "detection_ms", "tracking_ms", "reid_ms",
                                    "processing_latency_ms", "end_to_end_ms")}
    frame_count = 0
    with (output / "frames.jsonl").open("x", encoding="utf-8") as log:
        for key, clip in manifest["videos"].items():
            seed = seeds.get(key)
            pipeline = Following(models, cfg, "offline-regression", seed=seed)
            video = Video(SOURCE / key)
            counts = Counter()
            try:
                while (frame := video.read()) is not None:
                    observation = pipeline.process(frame)
                    if observation["control_status"] != "STOP" or observation["control_input_valid"]:
                        raise RuntimeError(f"Unexpected offline control at {key}:{frame.index}")
                    label = labels.get((key, frame.index))
                    grade = score(observation, label) if seed and frame.index > seed["frame"] else None
                    counts["frames"] += 1
                    counts["detected"] += bool(observation["detections"])
                    counts["boxes"] += len(observation["detections"])
                    counts["visible"] += observation["target_visible"]
                    counts["visible_without_id"] += observation["target_visible"] and observation["track_id"] is None
                    counts["lost"] += observation["event"] == "lost"
                    counts["recovered"] += observation["event"] == "recovered"
                    if grade is not None:
                        counts[f"label_{grade}"] += 1
                    if frame.index % 8 == 0:
                        rss_peak = max(rss_peak, process.memory_info().rss)
                    row = {k: observation[k] for k in (
                        "frame_index", "timestamp", "detections", "tracks", "track_id", "bbox",
                        "target_state", "target_visible", "event", "seed_status", "control_status",
                        "end_to_end_ms", "processing_latency_ms")}
                    row.update(observation["timing"], video=key, label_status=label["status"] if label else None,
                               label_geometry_result=grade)
                    log.write(json.dumps(row, allow_nan=False, separators=(",", ":")) + "\n")
                    for name, values in timings.items():
                        values.append(row[name])
            finally:
                video.close()
            if counts["frames"] != clip["frames"]:
                raise RuntimeError(f"Decoded frame accounting mismatch: {key}")
            clip.update(counts=dict(counts), seed_status=pipeline.seed_outcome)
            frame_count += counts["frames"]
            print(key, counts["frames"], pipeline.seed_outcome, flush=True)
    elapsed = perf_counter() - started
    cpu_end = process.cpu_times()
    manifest["collection"] = dict(
        frames=frame_count, wall_seconds=elapsed, wall_fps=frame_count / elapsed,
        cpu_process_percent=100 * (cpu_end.user + cpu_end.system - cpu_start.user - cpu_start.system) / elapsed,
        ram_peak_sampled_bytes=rss_peak, cuda_peak_allocated_bytes=torch.cuda.max_memory_allocated(gpu),
        cuda_peak_reserved_bytes=torch.cuda.max_memory_reserved(gpu),
        latency_percentiles_ms={
            name: np.percentile(values, [50, 95, 99]).tolist() for name, values in timings.items()
        })


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--preflight", action="store_true", help="Validate paths and hash the input files without inference")
    args = parser.parse_args()
    runtime = Path.cwd().resolve()
    if runtime.parent != Path("/tmp/fms-dev") or not (runtime / "snapshot_manifest.json").is_file():
        parser.error("Run from a prepared /tmp/fms-dev task runtime")
    output = runtime / "results/stabilization"
    if output.parent.resolve() != output.parent:
        parser.error("Results directory must be owned by the runtime")
    configure_offline(runtime)
    sys.path.insert(0, str(runtime))
    from person_following.settings import load_settings

    cfg = load_settings()
    manifest, seeds, labels = inputs(runtime, cfg)
    manifest["config"] = cfg
    if not args.preflight:
        output.mkdir()
        replay(output, cfg, manifest, seeds, labels)
        (output / "complete.json").write_text(json.dumps(manifest, indent=2, allow_nan=False) + "\n",
                                               encoding="utf-8")
    else:
        print(json.dumps(manifest, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
