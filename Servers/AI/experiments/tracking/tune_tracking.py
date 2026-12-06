
import argparse
import json
import shutil
import subprocess
import sys
from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[2]

RESULTS = ROOT / "results/tracking"

OUTPUT = RESULTS / "tuning/track_buffer"

CONFIG_DIR = (
    ROOT / "experiments/tracking/configs/tuning/track_buffer"
)

EVALUATOR = ROOT / "experiments/tracking/evaluate_tracking.py"

DETECTIONS = (
    ROOT / "results/detection/"
    "deimv2-pico_imgsz480_conf0.15_20261125_062815/"
    "frame_results.csv"
)

DATA_DIR = ROOT / "data/test_dataset"

BUFFERS = [30, 60, 90, 150]

BASELINE_RUNS = {
    "bytetrack": "bytetrack_pico480_20261126_061932_091024",
    "fasttrack": "fasttrack_pico480_20261127_043437_075384",
    "deepocsort": "deepocsort_pico480_20261127_042452_656654",
}


def read_json(path):
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def write_manifest(manifest):
    path = OUTPUT / "tuning_manifest.json"
    temp = path.with_suffix(".tmp")

    temp.write_text(
        json.dumps(manifest, indent=2, ensure_ascii=False),
        encoding="utf-8",
    )

    temp.replace(path)


def validate_run(run_dir, expected_config=None):
    required = [
        "config.json",
        "frame_results.csv",
        "video_summary.csv",
    ]

    for name in required:
        if not (run_dir / name).is_file():
            raise RuntimeError(
                f"Missing result: {run_dir / name}"
            )

    config = read_json(run_dir / "config.json")

    detection_path = Path(config["detection_csv"])

    if not detection_path.is_absolute():
        detection_path = ROOT / detection_path

    if detection_path.resolve() != DETECTIONS.resolve():
        raise RuntimeError(
            f"Detection CSV mismatch: {run_dir}"
        )

    if config.get("scenario") != "all":
        raise RuntimeError(
            f"Not a full evaluation: {run_dir}"
        )

    tracker_config = config["tracker_config"]

    if tracker_config.get("with_reid", False):
        raise RuntimeError(
            f"Re-ID must be disabled: {run_dir}"
        )

    if (
        expected_config is not None
        and tracker_config != expected_config
    ):
        raise RuntimeError(
            f"Tracker config mismatch: {run_dir}"
        )

    return tracker_config


def create_config(tracker, baseline_config, buffer):
    config = dict(baseline_config)

    # Only change track_buffer.
    config["track_buffer"] = buffer

    config_path = (
        CONFIG_DIR / f"{tracker}_buffer{buffer}.yaml"
    )

    with open(config_path, "w", encoding="utf-8") as f:
        yaml.safe_dump(
            config,
            f,
            sort_keys=False,
        )

    return config_path, config


def run_evaluation(tracker, buffer, config_path, save_video):
    command = [
        sys.executable,
        "-u",
        str(EVALUATOR),
        "--detections", str(DETECTIONS),
        "--data-dir", str(DATA_DIR),
        "--config", str(config_path),
        "--scenario", "all",
    ]

    if save_video:
        command.append("--save-video")

    print("\n" + "=" * 70)
    print(f"Tracker: {tracker}")
    print(f"Track Buffer: {buffer}")
    print("=" * 70)

    log_path = (
        OUTPUT / "logs" / f"{tracker}_buffer{buffer}.log"
    )

    result_dir = None

    with open(log_path, "w", encoding="utf-8") as log:
        process = subprocess.Popen(
            command,
            cwd=ROOT,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
        )

        for line in process.stdout:
            print(line, end="", flush=True)
            log.write(line)

            if line.strip().startswith("Results:"):
                result_dir = Path(
                    line.split("Results:", 1)[1].strip()
                )

        return_code = process.wait()

    if return_code != 0:
        raise RuntimeError(
            f"Evaluation failed: {tracker}, buffer={buffer}"
        )

    if result_dir is None:
        raise RuntimeError(
            "Could not locate evaluation output."
        )

    if not result_dir.is_absolute():
        result_dir = ROOT / result_dir

    return result_dir


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--save-video",
        action="store_true",
    )
    args = parser.parse_args()

    for directory in [
        OUTPUT,
        OUTPUT / "runs",
        OUTPUT / "logs",
        CONFIG_DIR,
    ]:
        directory.mkdir(parents=True, exist_ok=True)

    if not DETECTIONS.is_file():
        raise FileNotFoundError(DETECTIONS)

    manifest = {
        "experiment": "track_buffer_sweep",
        "detection_csv": str(DETECTIONS),
        "buffers": BUFFERS,
        "runs": [],
    }

    completed = 0
    total = len(BASELINE_RUNS) * len(BUFFERS)

    for tracker, baseline_name in BASELINE_RUNS.items():
        baseline_dir = RESULTS / baseline_name
        baseline_config = validate_run(baseline_dir)

        if baseline_config["tracker_type"] != tracker:
            raise RuntimeError("Baseline tracker mismatch")

        if baseline_config["track_buffer"] != 30:
            raise RuntimeError("Baseline buffer must be 30")

        for buffer in BUFFERS:
            config_path, config = create_config(
                tracker,
                baseline_config,
                buffer,
            )

            if buffer == 30:
                run_dir = baseline_dir
                validate_run(run_dir, config)

                print(
                    f"[Reuse Baseline] "
                    f"{tracker}, buffer={buffer}"
                )

            else:
                run_dir = (
                    OUTPUT / "runs"
                    / f"{tracker}_buffer{buffer}"
                )

                if run_dir.exists():
                    validate_run(run_dir, config)

                    print(
                        f"[Skip Completed] "
                        f"{tracker}, buffer={buffer}"
                    )

                else:
                    source = run_evaluation(
                        tracker,
                        buffer,
                        config_path,
                        args.save_video,
                    )

                    validate_run(source, config)

                    # Keep tuning results separate from baseline.
                    shutil.move(
                        str(source),
                        str(run_dir),
                    )

            manifest["runs"].append({
                "tracker": tracker,
                "track_buffer": buffer,
                "is_baseline": buffer == 30,
                "config_path": str(config_path),
                "result_dir": str(run_dir),
                "tracker_config": config,
            })

            write_manifest(manifest)

            completed += 1

            print(
                f"\n[Progress] {completed}/{total}"
            )

    print("\n" + "=" * 70)
    print("Track Buffer Sweep Completed")
    print(f"Total Configurations: {completed}")
    print(f"Manifest: {OUTPUT / 'tuning_manifest.json'}")
    print("=" * 70)


if __name__ == "__main__":
    main()
