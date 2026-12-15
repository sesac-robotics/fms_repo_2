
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


ROOT = Path(__file__).resolve().parents[2]

RESULTS = ROOT / "results/tracking/tuning"

PREVIOUS_MANIFEST = (
    RESULTS / "track_high_thresh/tuning_manifest.json"
)

OUTPUT = RESULTS / "new_track_thresh"
ANALYSIS = OUTPUT / "analysis"
MANIFEST = OUTPUT / "tuning_manifest.json"

CONFIG_DIR = (
    ROOT / "experiments/tracking/configs/tuning/"
    "new_track_thresh"
)

PARAMETER = "new_track_thresh"

SELECTED_CONFIGS = {
    "bytetrack": {
        "track_buffer": 30,
        "match_thresh": 0.90,
        "track_high_thresh": 0.40,
        "new_track_thresh": 0.25,
    },
    "fasttrack": {
        "track_buffer": 30,
        "match_thresh": 0.90,
        "track_high_thresh": 0.40,
        "new_track_thresh": 0.25,
    },
    "deepocsort": {
        "track_buffer": 60,
        "match_thresh": 0.90,
        "track_high_thresh": 0.30,
        "new_track_thresh": 0.30,
    },
}

VALUES = {
    "bytetrack": [0.25, 0.50, 0.60, 0.70, 0.80],
    "fasttrack": [0.25, 0.50, 0.60, 0.70, 0.80],
    "deepocsort": [0.30, 0.40, 0.50, 0.60, 0.70, 0.80],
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

    for tracker, selected in SELECTED_CONFIGS.items():

        candidates = [
            entry for entry in previous["runs"]
            if entry["tracker"] == tracker
            and np.isclose(
                entry["track_high_thresh"],
                selected["track_high_thresh"],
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

        for key, value in selected.items():
            if not np.isclose(config[key], value):
                raise RuntimeError(
                    f"{tracker}: {key} mismatch"
                )

        if config.get("with_reid", False):
            raise RuntimeError("Re-ID must be disabled")

        if not np.isclose(
            config["track_low_thresh"], 0.10
        ):
            raise RuntimeError("Low threshold mismatch")

        if config["fuse_score"] is not True:
            raise RuntimeError("Fuse score mismatch")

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
            "Result directory not found"
        )

    if not result_dir.is_absolute():
        result_dir = ROOT / result_dir

    return result_dir


def run_sweep(save_video):

    baselines = get_baselines()

    manifest = {
        "experiment": "new_track_thresh_sweep",
        "parameter": PARAMETER,
        "detection_csv": str(DETECTIONS),
        "values": VALUES,
        "selected_configs": SELECTED_CONFIGS,
        "runs": [],
    }

    total = sum(len(v) for v in VALUES.values())

    for tracker, values in VALUES.items():

        baseline = baselines[tracker]

        selected = SELECTED_CONFIGS[tracker]

        buffer = selected["track_buffer"]
        high = selected["track_high_thresh"]
        baseline_new = selected["new_track_thresh"]

        for value in values:

            name = (
                f"{tracker}_buffer{buffer}"
                f"_match0.90_high{high:.2f}"
                f"_new{value:.2f}"
            )

            config = dict(baseline["config"])

            # Change only new_track_thresh.
            config[PARAMETER] = value

            config_path = CONFIG_DIR / f"{name}.yaml"

            with open(
                config_path, "w", encoding="utf-8"
            ) as f:
                yaml.safe_dump(
                    config,
                    f,
                    sort_keys=False,
                )

            is_baseline = bool(
                np.isclose(value, baseline_new)
            )

            print("\n" + "=" * 70)
            print(f"Tracker: {tracker}")
            print(f"Track Buffer: {buffer}")
            print("Match Threshold: 0.90")
            print(f"High Threshold: {high:.2f}")
            print(f"New Track Threshold: {value:.2f}")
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
                "match_thresh": 0.90,
                "track_high_thresh": high,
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

    print("\nNew Track Threshold Sweep Completed")
    print(f"Manifest: {MANIFEST}")


# ==========================================
# Initial Track Creation Delay
# ==========================================

def get_scenario(video):
    parts = Path(video).parts

    if parts[0] == "negative":
        return "negative"

    return parts[1]


def analyze_creation_delay(run_dir):

    frames = pd.read_csv(
        run_dir / "frame_results.csv",
        usecols=[
            "video",
            "frame_index",
            "num_detections",
            "num_tracks",
        ],
    )

    results = {}

    for video, group in frames.groupby(
        "video", sort=False
    ):

        group = group.sort_values("frame_index")

        detected = group.loc[
            group["num_detections"] > 0,
            "frame_index",
        ]

        tracked = group.loc[
            group["num_tracks"] > 0,
            "frame_index",
        ]

        first_detection = (
            int(detected.iloc[0])
            if not detected.empty
            else None
        )

        first_track = (
            int(tracked.iloc[0])
            if not tracked.empty
            else None
        )

        eligible = first_detection is not None

        success = (
            eligible and first_track is not None
        )

        failed = (
            eligible and first_track is None
        )

        delay = (
            first_track - first_detection
            if success
            else np.nan
        )

        if success and delay < 0:
            raise RuntimeError(
                f"Track before first detection: {video}"
            )

        results[video] = {
            "video": video,
            "scenario": get_scenario(video),
            "first_detection_frame": first_detection,
            "first_track_frame": first_track,
            "initial_track_creation_delay_frames": delay,
            "creation_eligible": int(eligible),
            "creation_success": int(success),
            "creation_failed": int(failed),
        }

    return results


def aggregate_creation_delay(records):

    eligible_count = sum(
        r["creation_eligible"]
        for r in records
    )

    success_count = sum(
        r["creation_success"]
        for r in records
    )

    failure_count = sum(
        r["creation_failed"]
        for r in records
    )

    delays = [
        r["initial_track_creation_delay_frames"]
        for r in records
        if r["creation_success"]
    ]

    return {
        "creation_eligible_video_count": eligible_count,
        "creation_success_count": success_count,
        "creation_failure_count": failure_count,

        "creation_success_rate_percent": (
            success_count / eligible_count * 100
            if eligible_count
            else np.nan
        ),

        "mean_creation_delay_frames": (
            float(np.mean(delays))
            if delays
            else np.nan
        ),

        "max_creation_delay_frames": (
            int(max(delays))
            if delays
            else np.nan
        ),
    }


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


def line_plot(
    df,
    metric,
    title,
    ylabel,
    filename,
):

    fig, ax = plt.subplots(figsize=(9, 5))

    for tracker in VALUES:

        group = df[
            df["tracker"] == tracker
        ].sort_values(PARAMETER)

        baseline_value = SELECTED_CONFIGS[
            tracker
        ][PARAMETER]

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

        ax.scatter(
            baseline[PARAMETER],
            baseline[metric],
            marker="D",
            s=80,
            color=line.get_color(),
            edgecolors="black",
            zorder=5,
        )

    ticks = sorted({
        value
        for values in VALUES.values()
        for value in values
    })

    ax.set_title(title)
    ax.set_xlabel("New Track Threshold")
    ax.set_ylabel(ylabel)
    ax.set_xticks(ticks)
    ax.grid(alpha=0.25)
    ax.legend()

    finish_plot(fig, filename)


def heatmap(df, metric, title, filename):

    labels = []
    matrix = []

    for tracker, values in VALUES.items():

        for value in values:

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
        "RdYlGn"
        if metric.endswith("percent")
        else "RdYlGn_r"
    )

    limits = (
        {"vmin": 0, "vmax": 100}
        if metric.endswith("percent")
        else {}
    )

    image = ax.imshow(
        np.ma.masked_invalid(matrix),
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

            value = matrix[i, j]

            label = (
                f"{value:.1f}"
                if np.isfinite(value)
                else "N/A"
            )

            ax.text(
                j,
                i,
                label,
                ha="center",
                va="center",
                fontsize=9,
            )

    ax.set_title(title)
    fig.colorbar(image, ax=ax)

    finish_plot(fig, filename)


def tradeoff_plot(df):

    fig, ax = plt.subplots(figsize=(10, 6))

    for tracker in VALUES:

        group = df[df["tracker"] == tracker]

        ax.scatter(
            group["unique_track_count"],
            group["initial_id_retention_percent"],
            s=70,
            label=LABELS[tracker],
        )

        for row in group.itertuples():

            ax.annotate(
                f"N{row.new_track_thresh:.2f}",
                (
                    row.unique_track_count,
                    row.initial_id_retention_percent,
                ),
                xytext=(5, 5),
                textcoords="offset points",
                fontsize=8,
            )

    ax.set_title(
        "Initial ID Retention vs. Unique Track Count"
    )

    ax.set_xlabel("Unique Track Count")
    ax.set_ylabel("Initial ID Retention (%)")
    ax.grid(alpha=0.25)
    ax.legend()

    finish_plot(
        fig,
        "10_retention_unique_ids_tradeoff.png",
    )


def create_delta_summary(dynamic):

    metrics = {
        "initial_id_retention_percent": "retention_delta_pp",
        "tracking_coverage_percent": "coverage_delta_pp",
        "unique_track_count": "unique_ids_delta",
        "short_lived_track_ratio_percent": "short_lived_delta_pp",
        "initial_id_recovery_count": "recovery_delta",
        "max_target_gap_frames": "target_gap_delta_frames",
        "avg_tracking_ms": "latency_delta_ms",
        "mean_creation_delay_frames": "mean_creation_delay_delta_frames",
        "creation_failure_count": "creation_failure_delta",
    }

    rows = []

    for tracker in VALUES:

        group = dynamic[
            dynamic["tracker"] == tracker
        ]

        baseline_value = SELECTED_CONFIGS[
            tracker
        ][PARAMETER]

        baseline = group[
            np.isclose(
                group[PARAMETER],
                baseline_value,
            )
        ].iloc[0]

        for _, row in group.iterrows():

            result = {
                "tracker": tracker,
                PARAMETER: row[PARAMETER],
                "baseline_threshold": baseline_value,
            }

            for metric, output_name in metrics.items():

                result[output_name] = (
                    row[metric] - baseline[metric]
                )

            rows.append(result)

    return pd.DataFrame(rows)


# ==========================================
# Main Analysis
# ==========================================

def analyze_sweep():

    manifest = load_json(MANIFEST)
    entries = manifest["runs"]

    expected = {
        (tracker, value)
        for tracker, values in VALUES.items()
        for value in values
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
        value = entry[PARAMETER]
        run_dir = Path(entry["result_dir"])

        expected_config = dict(
            baselines[tracker]["config"]
        )

        expected_config[PARAMETER] = value

        validate_run(
            run_dir,
            expected_config,
        )

        print(
            f"[Analyze] {tracker} "
            f"new_thresh={value:.2f}"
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

            row[PARAMETER] = value

            row["match_thresh"] = (
                expected_config["match_thresh"]
            )

            row["track_high_thresh"] = (
                expected_config["track_high_thresh"]
            )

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
        (
            "mean_creation_delay_frames",
            "Mean Initial Track Creation Delay",
            "Delay (frames)",
            "11_mean_creation_delay.png",
        ),
        (
            "max_creation_delay_frames",
            "Maximum Initial Track Creation Delay",
            "Delay (frames)",
            "12_max_creation_delay.png",
        ),
        (
            "creation_failure_count",
            "Track Creation Failure",
            "Failed Videos",
            "14_creation_failure_count.png",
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
        "Maximum Initial ID Gap (Frames)",
        "09_target_gap_heatmap.png",
    )

    heatmap(
        scenarios,
        "mean_creation_delay_frames",
        "Scenario Track Creation Delay (Frames)",
        "13_scenario_creation_delay_heatmap.png",
    )

    tradeoff_plot(dynamic)

    columns = [
        "tracker",
        PARAMETER,
        "tracking_coverage_percent",
        "initial_id_retention_percent",
        "unique_track_count",
        "short_lived_track_ratio_percent",
        "initial_id_recovery_count",
        "mean_creation_delay_frames",
        "max_creation_delay_frames",
        "creation_failure_count",
        "avg_tracking_ms",
        "p99_tracking_ms",
    ]

    print("\n" + "=" * 70)
    print("New Track Threshold Sweep Analysis")
    print("=" * 70)

    print(
        dynamic[columns]
        .round(4)
        .to_string(index=False)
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


# ==========================================
# ZIP Export
# ==========================================

def export_zip():

    output = Path(
        "./tmp/new_track_thresh_analysis.zip"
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
