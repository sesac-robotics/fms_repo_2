
import argparse
import json
import shutil
import subprocess
import sys
from pathlib import Path

import yaml
import numpy as np
import pandas as pd

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from tune_tracking import (
    validate_run,
    DETECTIONS,
    DATA_DIR,
    EVALUATOR,
)

from analyze_tuning import analyze_run


ROOT = Path(__file__).resolve().parents[2]

RESULTS = ROOT / "results/tracking/tuning"

PREVIOUS_MANIFEST = (
    RESULTS / "match_thresh/tuning_manifest.json"
)

OUTPUT = RESULTS / "track_high_thresh"
ANALYSIS = OUTPUT / "analysis"
MANIFEST = OUTPUT / "tuning_manifest.json"

CONFIG_DIR = (
    ROOT / "experiments/tracking/configs/tuning/"
    "track_high_thresh"
)

PARAMETER = "track_high_thresh"

VALUES = [0.15, 0.20, 0.25, 0.30, 0.40, 0.50, 0.60]

BASELINE_VALUES = {
    "bytetrack": 0.25,
    "fasttrack": 0.25,
    "deepocsort": 0.30,
}

SELECTED_BUFFERS = {
    "bytetrack": 30,
    "fasttrack": 30,
    "deepocsort": 60,
}

LABELS = {
    "bytetrack": "ByteTrack",
    "fasttrack": "FastTracker",
    "deepocsort": "Deep OC-SORT",
}

SCENARIOS = [
    "crossing",
    "forward_backward",
    "left_right",
    "reappearance",
    "robot_moving",
    "rotation",
]


def load_json(path):
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def save_manifest(manifest):
    temp = MANIFEST.with_suffix(".tmp")

    temp.write_text(
        json.dumps(
            manifest,
            indent=2,
            ensure_ascii=False,
        ),
        encoding="utf-8",
    )

    temp.replace(MANIFEST)


def get_baselines():
    previous = load_json(PREVIOUS_MANIFEST)

    baselines = {}

    for tracker, buffer in SELECTED_BUFFERS.items():

        candidates = [
            entry for entry in previous["runs"]
            if entry["tracker"] == tracker
            and entry["track_buffer"] == buffer
            and np.isclose(
                entry["match_thresh"], 0.9
            )
        ]

        if len(candidates) != 1:
            raise RuntimeError(
                f"Invalid baseline: {tracker}"
            )

        entry = candidates[0]

        run_dir = Path(entry["result_dir"])

        config = validate_run(
            run_dir,
            entry["tracker_config"],
        )

        if not np.isclose(
            config[PARAMETER],
            BASELINE_VALUES[tracker],
        ):
            raise RuntimeError(
                f"Baseline threshold mismatch: {tracker}"
            )

        if config["track_buffer"] != buffer:
            raise RuntimeError("Track buffer mismatch")

        if not np.isclose(config["match_thresh"], 0.9):
            raise RuntimeError("Match threshold mismatch")

        if config.get("with_reid", False):
            raise RuntimeError("Re-ID must be disabled")

        if (
            tracker == "deepocsort"
            and config.get("use_byte", False)
        ):
            raise RuntimeError(
                "Deep OC-SORT use_byte must remain False"
            )

        baselines[tracker] = {
            "result_dir": run_dir,
            "config": config,
        }

    return baselines


def evaluate(config_path, name, save_video):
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

    result_dir = None

    log_path = OUTPUT / "logs" / f"{name}.log"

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
            f"Evaluation failed: {name}"
        )

    if result_dir is None:
        raise RuntimeError(
            "Evaluation result directory not found"
        )

    if not result_dir.is_absolute():
        result_dir = ROOT / result_dir

    return result_dir


def run_sweep(save_video):
    baselines = get_baselines()

    manifest = {
        "experiment": "track_high_thresh_sweep",
        "parameter": PARAMETER,
        "detection_csv": str(DETECTIONS),
        "values": VALUES,
        "selected_buffers": SELECTED_BUFFERS,
        "selected_match_thresh": 0.9,
        "baseline_values": BASELINE_VALUES,
        "runs": [],
    }

    total = len(BASELINE_VALUES) * len(VALUES)

    for tracker, baseline_value in BASELINE_VALUES.items():

        baseline = baselines[tracker]

        buffer = SELECTED_BUFFERS[tracker]

        for value in VALUES:

            name = (
                f"{tracker}_buffer{buffer}"
                f"_match0.90_high{value:.2f}"
            )

            config = dict(baseline["config"])

            # Only change track_high_thresh.
            config[PARAMETER] = value

            if value <= config["track_low_thresh"]:
                raise RuntimeError(
                    "High threshold must exceed low threshold"
                )

            config_path = CONFIG_DIR / f"{name}.yaml"

            with open(
                config_path,
                "w",
                encoding="utf-8",
            ) as f:
                yaml.safe_dump(
                    config,
                    f,
                    sort_keys=False,
                )

            is_baseline = bool(
                np.isclose(value, baseline_value)
            )

            print("\n" + "=" * 70)
            print(f"Tracker: {tracker}")
            print(f"Track Buffer: {buffer}")
            print("Match Threshold: 0.90")
            print(f"High Threshold: {value}")
            print(
                f"New Track Threshold: "
                f"{config['new_track_thresh']}"
            )
            print("=" * 70)

            if is_baseline:
                run_dir = baseline["result_dir"]

                validate_run(run_dir, config)

                print(f"[Reuse Baseline] {name}")

            else:
                run_dir = OUTPUT / "runs" / name

                if run_dir.exists():
                    validate_run(run_dir, config)

                    print(f"[Skip Completed] {name}")

                else:
                    source = evaluate(
                        config_path,
                        name,
                        save_video,
                    )

                    validate_run(source, config)

                    shutil.move(
                        str(source),
                        str(run_dir),
                    )

            manifest["runs"].append({
                "tracker": tracker,
                "track_buffer": buffer,
                "match_thresh": 0.9,
                PARAMETER: value,
                "is_baseline": is_baseline,
                "config_path": str(config_path),
                "result_dir": str(run_dir),
                "tracker_config": config,
            })

            save_manifest(manifest)

            print(
                f"[Progress] "
                f"{len(manifest['runs'])}/{total}"
            )

    print("\nTrack High Threshold Sweep Completed")
    print(f"Manifest: {MANIFEST}")


def finish_plot(fig, filename):
    fig.tight_layout()

    fig.savefig(
        ANALYSIS / filename,
        dpi=200,
        bbox_inches="tight",
    )

    plt.close(fig)


def line_plot(df, metric, title, ylabel, filename):
    fig, ax = plt.subplots(figsize=(9, 5))

    for tracker, baseline_value in BASELINE_VALUES.items():

        group = df[
            df["tracker"] == tracker
        ].sort_values(PARAMETER)

        line, = ax.plot(
            group[PARAMETER],
            group[metric],
            marker="o",
            linewidth=2,
            label=LABELS[tracker],
        )

        baseline = group[
            np.isclose(
                group[PARAMETER],
                baseline_value,
            )
        ]

        # Mark the reused baseline separately.
        ax.scatter(
            baseline[PARAMETER],
            baseline[metric],
            marker="D",
            s=90,
            color=line.get_color(),
            edgecolors="black",
            zorder=5,
        )

    ax.set_title(title)
    ax.set_xlabel("Track High Threshold")
    ax.set_ylabel(ylabel)
    ax.set_xticks(VALUES)
    ax.grid(alpha=0.25)
    ax.legend()

    finish_plot(fig, filename)


def heatmap(df, metric, title, filename):
    labels = []
    matrix = []

    for tracker in BASELINE_VALUES:
        for value in VALUES:

            selected = df[
                (df["tracker"] == tracker)
                & np.isclose(df[PARAMETER], value)
            ].set_index("scope")

            labels.append(
                f"{LABELS[tracker]} / {value:.2f}"
            )

            matrix.append([
                selected.loc[scenario, metric]
                for scenario in SCENARIOS
            ])

    matrix = np.asarray(matrix, dtype=float)

    fig, ax = plt.subplots(figsize=(11, 9))

    cmap = (
        "RdYlGn_r"
        if "gap" in metric
        else "RdYlGn"
    )

    limits = (
        {"vmin": 0, "vmax": 100}
        if metric.endswith("percent")
        else {}
    )

    image = ax.imshow(
        matrix,
        cmap=cmap,
        aspect="auto",
        **limits,
    )

    ax.set_xticks(range(len(SCENARIOS)))

    ax.set_xticklabels(
        SCENARIOS,
        rotation=30,
        ha="right",
    )

    ax.set_yticks(range(len(labels)))
    ax.set_yticklabels(labels)

    for i in range(matrix.shape[0]):
        for j in range(matrix.shape[1]):

            ax.text(
                j,
                i,
                f"{matrix[i, j]:.1f}",
                ha="center",
                va="center",
                fontsize=9,
            )

    ax.set_title(title)

    fig.colorbar(image, ax=ax)

    finish_plot(fig, filename)


def tradeoff_plot(df):
    fig, ax = plt.subplots(figsize=(10, 6))

    for tracker in BASELINE_VALUES:

        group = df[
            df["tracker"] == tracker
        ]

        ax.scatter(
            group["avg_tracking_ms"],
            group["initial_id_retention_percent"],
            s=70,
            label=LABELS[tracker],
        )

        for row in group.itertuples():

            ax.annotate(
                f"H{row.track_high_thresh:.2f}",
                (
                    row.avg_tracking_ms,
                    row.initial_id_retention_percent,
                ),
                xytext=(5, 5),
                textcoords="offset points",
                fontsize=8,
            )

    ax.set_title("Initial ID Retention vs. Latency")
    ax.set_xlabel("Mean Tracking Latency (ms)")
    ax.set_ylabel("Initial ID Retention (%)")
    ax.grid(alpha=0.25)
    ax.legend()

    finish_plot(
        fig,
        "10_retention_latency_tradeoff.png",
    )


def create_delta_summary(dynamic):
    rows = []

    for tracker, baseline_value in BASELINE_VALUES.items():

        group = dynamic[
            dynamic["tracker"] == tracker
        ]

        baseline = group[
            np.isclose(
                group[PARAMETER],
                baseline_value,
            )
        ].iloc[0]

        for row in group.itertuples():

            rows.append({
                "tracker": tracker,
                "track_buffer": row.track_buffer,
                "match_thresh": row.match_thresh,
                PARAMETER: row.track_high_thresh,
                "baseline_threshold": baseline_value,
                "retention_delta_pp": (
                    row.initial_id_retention_percent
                    - baseline.initial_id_retention_percent
                ),
                "coverage_delta_pp": (
                    row.tracking_coverage_percent
                    - baseline.tracking_coverage_percent
                ),
                "unique_ids_delta": (
                    row.unique_track_count
                    - baseline.unique_track_count
                ),
                "recovery_delta": (
                    row.initial_id_recovery_count
                    - baseline.initial_id_recovery_count
                ),
                "target_gap_delta_frames": (
                    row.max_target_gap_frames
                    - baseline.max_target_gap_frames
                ),
                "latency_delta_ms": (
                    row.avg_tracking_ms
                    - baseline.avg_tracking_ms
                ),
            })

    return pd.DataFrame(rows)


def analyze_sweep():
    manifest = load_json(MANIFEST)

    entries = manifest["runs"]

    expected = {
        (tracker, value)
        for tracker in BASELINE_VALUES
        for value in VALUES
    }

    observed = {
        (
            entry["tracker"],
            entry[PARAMETER],
        )
        for entry in entries
    }

    if observed != expected or len(entries) != len(expected):
        raise RuntimeError(
            f"Incomplete sweep. Missing: "
            f"{expected - observed}"
        )

    baselines = get_baselines()

    reference = pd.read_csv(
        manifest["detection_csv"]
    )

    reference = reference[
        reference["category"].isin(
            ["dynamic", "negative"]
        )
    ][
        ["video", "frame_index", "num_persons"]
    ].rename(columns={
        "num_persons": "reference_detections"
    })

    overall_rows = []
    scenario_rows = []
    video_rows = []

    for entry in entries:

        tracker = entry["tracker"]
        value = entry[PARAMETER]

        expected_config = dict(
            baselines[tracker]["config"]
        )

        expected_config[PARAMETER] = value

        validate_run(
            Path(entry["result_dir"]),
            expected_config,
        )

        print(
            f"[Analyze] {tracker} "
            f"high_thresh={value:.2f}"
        )

        overall, scenarios, videos = analyze_run(
            entry,
            reference,
        )

        for row in overall + scenarios + videos:
            row[PARAMETER] = value
            row["match_thresh"] = entry["match_thresh"]
            row["new_track_thresh"] = (
                expected_config["new_track_thresh"]
            )

        overall_rows.extend(overall)
        scenario_rows.extend(scenarios)
        video_rows.extend(videos)

    overall = pd.DataFrame(overall_rows)
    scenarios = pd.DataFrame(scenario_rows)
    videos = pd.DataFrame(video_rows)

    dynamic = overall[
        overall["scope"] == "dynamic"
    ].copy()

    overall.to_csv(
        ANALYSIS / "overall_summary.csv",
        index=False,
    )

    scenarios.to_csv(
        ANALYSIS / "scenario_comparison.csv",
        index=False,
    )

    videos.to_csv(
        ANALYSIS / "video_comparison.csv",
        index=False,
    )

    deltas = create_delta_summary(dynamic)

    deltas.to_csv(
        ANALYSIS / "baseline_delta.csv",
        index=False,
    )

    plots = [
        (
            "initial_id_retention_percent",
            "Initial ID Retention",
            "Initial ID Retention (%)",
            "01_initial_id_retention.png",
        ),
        (
            "tracking_coverage_percent",
            "Tracking Coverage",
            "Tracking Coverage (%)",
            "02_tracking_coverage.png",
        ),
        (
            "initial_id_recovery_count",
            "Initial ID Recovery Count",
            "Recovery Count",
            "03_initial_id_recovery.png",
        ),
        (
            "unique_track_count",
            "Unique Track Count",
            "Track IDs",
            "04_unique_track_count.png",
        ),
        (
            "avg_tracking_ms",
            "Mean Tracking Latency",
            "Latency (ms)",
            "05_mean_latency.png",
        ),
        (
            "p99_tracking_ms",
            "P99 Tracking Latency",
            "Latency (ms)",
            "06_p99_latency.png",
        ),
        (
            "short_lived_track_ratio_percent",
            "Short-lived Track Ratio",
            "Short-lived Tracks (%)",
            "07_short_lived_track_ratio.png",
        ),
    ]

    for metric, title, ylabel, filename in plots:

        line_plot(
            dynamic,
            metric,
            title,
            ylabel,
            filename,
        )

    heatmap(
        scenarios,
        "initial_id_retention_percent",
        "Scenario Initial ID Retention (%)",
        "08_scenario_retention_heatmap.png",
    )

    heatmap(
        scenarios,
        "max_target_gap_frames",
        "Scenario Maximum Initial ID Gap (Frames)",
        "09_target_gap_heatmap.png",
    )

    tradeoff_plot(dynamic)

    columns = [
        "tracker",
        PARAMETER,
        "tracking_coverage_percent",
        "initial_id_retention_percent",
        "initial_id_recovery_count",
        "unique_track_count",
        "max_target_gap_frames",
        "avg_tracking_ms",
        "p99_tracking_ms",
    ]

    print("\n" + "=" * 70)
    print("Track High Threshold Sweep Analysis")
    print("=" * 70)

    print(
        dynamic[columns].round(4).to_string(
            index=False
        )
    )

    print("\n[Changes from Baseline]")

    print(
        deltas.round(4).to_string(index=False)
    )

    print("\n[Negative Results]")

    print(
        overall.loc[
            overall["scope"] == "negative",
            [
                "tracker",
                PARAMETER,
                "tracked_frames",
                "unique_track_count",
            ],
        ].to_string(index=False)
    )

    print("\n" + "=" * 70)
    print("Analysis Completed")
    print(f"Configurations: {len(dynamic)}")
    print(
        f"PNG Files: "
        f"{len(list(ANALYSIS.glob('*.png')))}"
    )
    print(f"Results: {ANALYSIS}")


def main():
    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--save-video",
        action="store_true",
    )

    parser.add_argument(
        "--analyze-only",
        action="store_true",
    )

    args = parser.parse_args()

    for directory in [
        OUTPUT,
        OUTPUT / "runs",
        OUTPUT / "logs",
        CONFIG_DIR,
        ANALYSIS,
    ]:
        directory.mkdir(
            parents=True,
            exist_ok=True,
        )

    if not args.analyze_only:
        run_sweep(args.save_video)

    analyze_sweep()


if __name__ == "__main__":
    main()
