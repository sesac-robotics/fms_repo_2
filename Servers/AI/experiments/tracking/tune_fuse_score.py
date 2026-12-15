
import argparse
import json
import shutil
import subprocess
import sys
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED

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

from tune_new_track_thresh import (
    analyze_creation_delay,
    aggregate_creation_delay,
)


ROOT = Path(__file__).resolve().parents[2]

RESULTS = ROOT / "results/tracking/tuning"

PREVIOUS_MANIFEST = (
    RESULTS / "new_track_thresh/tuning_manifest.json"
)

OUTPUT = RESULTS / "fuse_score"
ANALYSIS = OUTPUT / "analysis"
MANIFEST = OUTPUT / "tuning_manifest.json"

CONFIG_DIR = (
    ROOT / "experiments/tracking/configs/tuning/fuse_score"
)

TRACKERS = {
    "bytetrack": "ByteTrack",
    "fasttrack": "FastTracker",
    "deepocsort": "Deep OC-SORT",
}

SELECTED_CONFIGS = {
    "bytetrack": {
        "track_buffer": 30,
        "track_high_thresh": 0.40,
    },
    "fasttrack": {
        "track_buffer": 30,
        "track_high_thresh": 0.40,
    },
    "deepocsort": {
        "track_buffer": 60,
        "track_high_thresh": 0.30,
    },
}

VALUES = [True, False]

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


# ==========================================
# Load previous optimized configurations
# ==========================================

def get_baselines():

    previous = load_json(PREVIOUS_MANIFEST)
    baselines = {}

    for tracker, selected in SELECTED_CONFIGS.items():

        candidates = [
            entry for entry in previous["runs"]
            if entry["tracker"] == tracker
            and np.isclose(
                entry["new_track_thresh"], 0.70
            )
        ]

        if len(candidates) != 1:
            raise RuntimeError(
                f"Invalid baseline: {tracker}"
            )

        entry = candidates[0]
        run_dir = Path(entry["result_dir"])

        validate_run(
            run_dir,
            entry["tracker_config"],
        )

        config = load_json(
            run_dir / "config.json"
        )["tracker_config"]

        expected = {
            **selected,
            "match_thresh": 0.90,
            "track_low_thresh": 0.10,
            "new_track_thresh": 0.70,
        }

        for key, value in expected.items():

            if not np.isclose(config[key], value):
                raise RuntimeError(
                    f"{tracker}: {key} mismatch"
                )

        if config["fuse_score"] is not True:
            raise RuntimeError(
                f"{tracker}: Fuse Score baseline mismatch"
            )

        if config.get("with_reid", False):
            raise RuntimeError("Re-ID must be disabled")

        if (
            tracker == "deepocsort"
            and config.get("use_byte", False)
        ):
            raise RuntimeError(
                "Deep OC-SORT use_byte mismatch"
            )

        baselines[tracker] = {
            "result_dir": run_dir,
            "config": config,
        }

    return baselines


# ==========================================
# Evaluation
# ==========================================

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
        "experiment": "fuse_score_ablation",
        "parameter": "fuse_score",
        "detection_csv": str(DETECTIONS),
        "values": VALUES,
        "selected_configs": SELECTED_CONFIGS,
        "runs": [],
    }

    for tracker in TRACKERS:

        baseline = baselines[tracker]

        for value in VALUES:

            config = dict(baseline["config"])

            # Change only fuse_score.
            config["fuse_score"] = value

            name = (
                f"{tracker}_fuse"
                f"{str(value).lower()}"
            )

            config_path = CONFIG_DIR / f"{name}.yaml"

            with open(
                config_path, "w", encoding="utf-8"
            ) as f:

                yaml.safe_dump(
                    config,
                    f,
                    sort_keys=False,
                )

            print("\n" + "=" * 70)
            print(f"Tracker: {tracker}")
            print(f"Fuse Score: {value}")
            print("=" * 70)

            if value is True:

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
                "track_buffer": config["track_buffer"],
                "track_high_thresh": (
                    config["track_high_thresh"]
                ),
                "new_track_thresh": (
                    config["new_track_thresh"]
                ),
                "match_thresh": config["match_thresh"],
                "fuse_score": value,
                "is_baseline": value,
                "config_path": str(config_path),
                "result_dir": str(run_dir),
                "tracker_config": config,
            })

            save_manifest(manifest)

            print(
                f"[Progress] "
                f"{len(manifest['runs'])}/6"
            )

    print("\nFuse Score Ablation Completed")


# ==========================================
# Visualization
# ==========================================

def finish_plot(fig, filename):

    fig.tight_layout()

    fig.savefig(
        ANALYSIS / filename,
        dpi=200,
        bbox_inches="tight",
    )

    plt.close(fig)


def bar_plot(
    df,
    metric,
    title,
    ylabel,
    filename,
):

    fig, ax = plt.subplots(figsize=(9, 5))

    positions = np.arange(len(TRACKERS))
    width = 0.35

    for index, value in enumerate(VALUES):

        selected = (
            df[df["fuse_score"] == value]
            .set_index("tracker")
            .reindex(list(TRACKERS))
        )

        bars = ax.bar(
            positions + (index - 0.5) * width,
            selected[metric],
            width=width,
            label=f"Fuse Score = {value}",
        )

        ax.bar_label(
            bars,
            fmt="%.3f",
            padding=3,
            fontsize=8,
        )

    ax.set_xticks(positions)
    ax.set_xticklabels(list(TRACKERS.values()))
    ax.set_title(title)
    ax.set_ylabel(ylabel)
    ax.grid(axis="y", alpha=0.25)
    ax.legend()

    finish_plot(fig, filename)


def heatmap(df, metric, title, filename):

    matrix = []
    labels = []

    for tracker in TRACKERS:

        for value in VALUES:

            selected = df[
                (df["tracker"] == tracker)
                & (df["fuse_score"] == value)
            ].set_index("scope")

            matrix.append([
                selected.loc[scenario, metric]
                for scenario in SCENARIOS
            ])

            labels.append(
                f"{TRACKERS[tracker]} / {value}"
            )

    matrix = np.asarray(matrix, dtype=float)

    fig, ax = plt.subplots(figsize=(11, 6))

    limits = (
        {"vmin": 0, "vmax": 100}
        if metric.endswith("percent")
        else {}
    )

    image = ax.imshow(
        np.ma.masked_invalid(matrix),
        cmap=(
            "RdYlGn"
            if metric.endswith("percent")
            else "RdYlGn_r"
        ),
        aspect="auto",
        **limits,
    )

    ax.set_xticks(range(len(SCENARIOS)))

    ax.set_xticklabels(
        SCENARIOS,
        rotation=25,
        ha="right",
    )

    ax.set_yticks(range(len(labels)))
    ax.set_yticklabels(labels)

    for i in range(matrix.shape[0]):

        for j in range(matrix.shape[1]):

            value = matrix[i, j]

            ax.text(
                j,
                i,
                (
                    f"{value:.1f}"
                    if np.isfinite(value)
                    else "N/A"
                ),
                ha="center",
                va="center",
                fontsize=9,
            )

    ax.set_title(title)
    fig.colorbar(image, ax=ax)

    finish_plot(fig, filename)


def scenario_delta_heatmap(df):

    matrix = []

    for tracker in TRACKERS:

        group = df[
            df["tracker"] == tracker
        ]

        enabled = group[
            group["fuse_score"] == True
        ].set_index("scope")

        disabled = group[
            group["fuse_score"] == False
        ].set_index("scope")

        matrix.append([
            (
                disabled.loc[
                    scenario,
                    "initial_id_retention_percent"
                ]
                - enabled.loc[
                    scenario,
                    "initial_id_retention_percent"
                ]
            )
            for scenario in SCENARIOS
        ])

    matrix = np.asarray(matrix, dtype=float)

    limit = max(
        float(np.max(np.abs(matrix))),
        1.0,
    )

    fig, ax = plt.subplots(figsize=(11, 4))

    image = ax.imshow(
        matrix,
        cmap="RdYlGn",
        vmin=-limit,
        vmax=limit,
        aspect="auto",
    )

    ax.set_xticks(range(len(SCENARIOS)))

    ax.set_xticklabels(
        SCENARIOS,
        rotation=25,
        ha="right",
    )

    ax.set_yticks(range(len(TRACKERS)))
    ax.set_yticklabels(list(TRACKERS.values()))

    for i in range(matrix.shape[0]):

        for j in range(matrix.shape[1]):

            ax.text(
                j,
                i,
                f"{matrix[i, j]:+.2f}",
                ha="center",
                va="center",
                fontsize=10,
            )

    ax.set_title(
        "Initial ID Retention Delta: "
        "Fuse False - True (%p)"
    )

    fig.colorbar(image, ax=ax)

    finish_plot(
        fig,
        "10_scenario_retention_delta.png",
    )


def create_delta_summary(dynamic):

    metrics = {
        "initial_id_retention_percent": (
            "retention_delta_pp"
        ),
        "tracking_coverage_percent": (
            "coverage_delta_pp"
        ),
        "unique_track_count": (
            "unique_ids_delta"
        ),
        "short_lived_track_ratio_percent": (
            "short_lived_delta_pp"
        ),
        "initial_id_recovery_count": (
            "recovery_delta"
        ),
        "max_target_gap_frames": (
            "target_gap_delta_frames"
        ),
        "avg_tracking_ms": (
            "latency_delta_ms"
        ),
        "p99_tracking_ms": (
            "p99_latency_delta_ms"
        ),
        "mean_creation_delay_frames": (
            "creation_delay_delta_frames"
        ),
        "creation_failure_count": (
            "creation_failure_delta"
        ),
    }

    rows = []

    for tracker in TRACKERS:

        group = dynamic[
            dynamic["tracker"] == tracker
        ]

        enabled = group[
            group["fuse_score"] == True
        ].iloc[0]

        disabled = group[
            group["fuse_score"] == False
        ].iloc[0]

        result = {"tracker": tracker}

        for metric, name in metrics.items():

            result[name] = (
                disabled[metric] - enabled[metric]
            )

        rows.append(result)

    return pd.DataFrame(rows)


# ==========================================
# Analysis
# ==========================================

def analyze_sweep():

    manifest = load_json(MANIFEST)
    entries = manifest["runs"]

    expected = {
        (tracker, value)
        for tracker in TRACKERS
        for value in VALUES
    }

    observed = {
        (
            entry["tracker"],
            entry["fuse_score"],
        )
        for entry in entries
    }

    if (
        observed != expected
        or len(entries) != len(expected)
    ):
        raise RuntimeError(
            f"Incomplete sweep: {expected - observed}"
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
        value = entry["fuse_score"]

        run_dir = Path(entry["result_dir"])

        expected_config = dict(
            baselines[tracker]["config"]
        )

        expected_config["fuse_score"] = value

        validate_run(
            run_dir,
            expected_config,
        )

        print(
            f"[Analyze] {tracker} "
            f"fuse_score={value}"
        )

        overall, scenarios, videos = analyze_run(
            entry,
            reference,
        )

        delay_records = analyze_creation_delay(
            run_dir
        )

        all_delays = list(delay_records.values())

        for row in overall + scenarios + videos:

            row["fuse_score"] = value

            for key in [
                "match_thresh",
                "track_high_thresh",
                "new_track_thresh",
            ]:

                row[key] = expected_config[key]

        for row in videos:

            record = delay_records[row["video"]]

            row.update({
                key: val
                for key, val in record.items()
                if key not in ("video", "scenario")
            })

        for row in scenarios:

            records = [
                r for r in all_delays
                if r["scenario"] == row["scope"]
            ]

            row.update(
                aggregate_creation_delay(records)
            )

        for row in overall:

            records = [
                r for r in all_delays
                if (
                    r["scenario"] != "negative"
                    if row["scope"] == "dynamic"
                    else r["scenario"] == "negative"
                )
            ]

            row.update(
                aggregate_creation_delay(records)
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
            "Initial ID Recovery",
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
        (
            "mean_creation_delay_frames",
            "Mean Track Creation Delay",
            "Delay (frames)",
            "11_mean_creation_delay.png",
        ),
        (
            "creation_failure_count",
            "Track Creation Failure",
            "Failed Videos",
            "12_creation_failure_count.png",
        ),
    ]

    for metric, title, ylabel, filename in plots:

        bar_plot(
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
        "Maximum Initial ID Gap (Frames)",
        "09_target_gap_heatmap.png",
    )

    scenario_delta_heatmap(scenarios)

    columns = [
        "tracker",
        "fuse_score",
        "tracking_coverage_percent",
        "initial_id_retention_percent",
        "unique_track_count",
        "short_lived_track_ratio_percent",
        "initial_id_recovery_count",
        "max_target_gap_frames",
        "mean_creation_delay_frames",
        "creation_failure_count",
        "avg_tracking_ms",
        "p99_tracking_ms",
    ]

    print("\n" + "=" * 70)
    print("Fuse Score Ablation Analysis")
    print("=" * 70)

    print(
        dynamic[columns]
        .round(4)
        .to_string(index=False)
    )

    print("\n[Changes: False - True]")

    print(
        deltas.round(4).to_string(index=False)
    )

    print("\n[Negative Results]")

    print(
        overall.loc[
            overall["scope"] == "negative",
            [
                "tracker",
                "fuse_score",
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


# ==========================================
# ZIP Export
# ==========================================

def export_zip():

    output = Path(
        "./tmp/fuse_score_analysis.zip"
    )

    manifest = load_json(MANIFEST)

    with ZipFile(
        output, "w", ZIP_DEFLATED
    ) as z:

        for p in sorted(ANALYSIS.rglob("*")):

            if p.is_file():
                z.write(
                    p,
                    p.relative_to(OUTPUT),
                )

        z.write(
            MANIFEST,
            "tuning_manifest.json",
        )

        for entry in manifest["runs"]:

            p = Path(entry["config_path"])

            z.write(
                p,
                f"configs/{p.name}",
            )

    print(f"\nZIP Export Completed: {output}")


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
    export_zip()


if __name__ == "__main__":
    main()
