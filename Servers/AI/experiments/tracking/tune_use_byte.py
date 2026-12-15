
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
    RESULTS / "fuse_score/tuning_manifest.json"
)

OUTPUT = RESULTS / "use_byte"
ANALYSIS = OUTPUT / "analysis"
MANIFEST = OUTPUT / "tuning_manifest.json"

CONFIG_DIR = (
    ROOT / "experiments/tracking/configs/tuning/use_byte"
)

TRACKER = "deepocsort"
VALUES = [False, True]

EXPECTED_CONFIG = {
    "track_buffer": 60,
    "match_thresh": 0.90,
    "track_high_thresh": 0.30,
    "track_low_thresh": 0.10,
    "new_track_thresh": 0.70,
    "fuse_score": True,
    "use_byte": False,
    "delta_t": 3,
    "inertia": 0.20,
    "gmc_method": "none",
    "with_reid": False,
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


# ==========================================
# Load optimized baseline
# ==========================================

def get_baseline():

    previous = load_json(PREVIOUS_MANIFEST)

    candidates = [
        entry for entry in previous["runs"]
        if entry["tracker"] == TRACKER
        and entry["fuse_score"] is True
    ]

    if len(candidates) != 1:
        raise RuntimeError(
            "Invalid Deep OC-SORT baseline"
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

    for key, expected in EXPECTED_CONFIG.items():

        actual = config.get(key)

        if actual != expected:
            raise RuntimeError(
                f"{key}: expected {expected}, got {actual}"
            )

    return run_dir, config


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
        raise RuntimeError(f"Evaluation failed: {name}")

    if result_dir is None:
        raise RuntimeError("Result directory not found")

    if not result_dir.is_absolute():
        result_dir = ROOT / result_dir

    return result_dir


def run_sweep(save_video):

    baseline_dir, baseline_config = get_baseline()

    manifest = {
        "experiment": "low_confidence_association_ablation",
        "parameter": "use_byte",
        "tracker": TRACKER,
        "detection_csv": str(DETECTIONS),
        "values": VALUES,
        "baseline_config": baseline_config,
        "runs": [],
    }

    for value in VALUES:

        config = dict(baseline_config)

        # Change only use_byte.
        config["use_byte"] = value

        name = (
            f"{TRACKER}_use_byte_"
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
        print(f"Tracker: {TRACKER}")
        print(f"Use Byte: {value}")
        print("=" * 70)

        if value is False:

            run_dir = baseline_dir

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
            "tracker": TRACKER,
            "track_buffer": config["track_buffer"],
            "match_thresh": config["match_thresh"],
            "track_high_thresh": config["track_high_thresh"],
            "new_track_thresh": config["new_track_thresh"],
            "fuse_score": config["fuse_score"],
            "use_byte": value,
            "is_baseline": not value,
            "config_path": str(config_path),
            "result_dir": str(run_dir),
            "tracker_config": config,
        })

        save_manifest(manifest)

        print(f"[Progress] {len(manifest['runs'])}/2")


# ==========================================
# Low-confidence detection analysis
# ==========================================

def get_scenario(video):

    parts = Path(video).parts

    if parts[0] == "negative":
        return "negative"

    return parts[1]


def analyze_low_confidence(detection_df):

    low_thresh = EXPECTED_CONFIG["track_low_thresh"]
    high_thresh = EXPECTED_CONFIG["track_high_thresh"]

    records = []

    for row in detection_df.itertuples():

        detections = json.loads(row.detections)

        scores = [
            float(d["confidence"])
            for d in detections
        ]

        low_count = sum(
            low_thresh < score < high_thresh
            for score in scores
        )

        high_count = sum(
            score >= high_thresh
            for score in scores
        )

        if len(scores) != int(row.num_persons):
            raise RuntimeError(
                f"Detection count mismatch: "
                f"{row.video}, {row.frame_index}"
            )

        records.append({
            "video": row.video,
            "scenario": get_scenario(row.video),
            "frame_index": row.frame_index,
            "num_detections": len(scores),
            "low_conf_count": low_count,
            "high_conf_count": high_count,
            "has_low_conf": int(low_count > 0),
            "low_only": int(
                low_count > 0 and high_count == 0
            ),
        })

    frames = pd.DataFrame(records)

    def summarize(group, scope):

        total_detections = int(
            group["num_detections"].sum()
        )

        low_count = int(
            group["low_conf_count"].sum()
        )

        return {
            "scope": scope,
            "total_frames": len(group),
            "total_detections": total_detections,
            "low_conf_detection_count": low_count,

            "low_conf_detection_ratio_percent": (
                low_count / total_detections * 100
                if total_detections
                else np.nan
            ),

            "low_conf_frames": int(
                group["has_low_conf"].sum()
            ),

            "low_conf_frame_ratio_percent": (
                group["has_low_conf"].mean() * 100
            ),

            "low_only_frames": int(
                group["low_only"].sum()
            ),
        }

    rows = [
        summarize(group, scenario)
        for scenario, group in frames.groupby("scenario")
    ]

    dynamic = frames[
        frames["scenario"] != "negative"
    ]

    rows.append(
        summarize(dynamic, "dynamic")
    )

    return pd.DataFrame(rows)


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


def bar_plot(df, metric, title, ylabel, filename):

    selected = (
        df.set_index("use_byte")
        .reindex(VALUES)
    )

    fig, ax = plt.subplots(figsize=(7, 5))

    bars = ax.bar(
        ["False", "True"],
        selected[metric],
        width=0.45,
    )

    ax.bar_label(
        bars,
        fmt="%.3f",
        padding=4,
    )

    ax.set_title(title)
    ax.set_xlabel("Use Byte")
    ax.set_ylabel(ylabel)
    ax.grid(axis="y", alpha=0.25)
    ax.margins(y=0.15)

    finish_plot(fig, filename)


def scenario_bar_plot(df, metric, title, ylabel, filename):

    fig, ax = plt.subplots(figsize=(11, 5))

    positions = np.arange(len(SCENARIOS))
    width = 0.35

    for i, value in enumerate(VALUES):

        selected = (
            df[df["use_byte"] == value]
            .set_index("scope")
            .reindex(SCENARIOS)
        )

        bars = ax.bar(
            positions + (i - 0.5) * width,
            selected[metric],
            width=width,
            label=f"Use Byte = {value}",
        )

        ax.bar_label(
            bars,
            fmt="%.1f",
            padding=3,
            fontsize=8,
        )

    ax.set_xticks(positions)

    ax.set_xticklabels(
        SCENARIOS,
        rotation=25,
        ha="right",
    )

    ax.set_title(title)
    ax.set_ylabel(ylabel)
    ax.grid(axis="y", alpha=0.25)
    ax.legend()
    ax.margins(y=0.15)

    finish_plot(fig, filename)


def scenario_delta_plot(df):

    enabled = (
        df[df["use_byte"] == True]
        .set_index("scope")
        .reindex(SCENARIOS)
    )

    disabled = (
        df[df["use_byte"] == False]
        .set_index("scope")
        .reindex(SCENARIOS)
    )

    delta = (
        enabled["initial_id_retention_percent"]
        - disabled["initial_id_retention_percent"]
    )

    fig, ax = plt.subplots(figsize=(10, 5))

    colors = [
        "#2ca02c" if value > 0
        else "#d62728" if value < 0
        else "#999999"
        for value in delta
    ]

    bars = ax.bar(
        SCENARIOS,
        delta,
        color=colors,
    )

    ax.bar_label(
        bars,
        fmt="%+.2f",
        padding=4,
        fontsize=9,
    )

    ax.axhline(
        0,
        color="black",
        linewidth=0.8,
    )

    ax.set_title(
        "Initial ID Retention Delta: "
        "Use Byte True - False"
    )

    ax.set_ylabel("Retention Delta (%p)")
    ax.tick_params(axis="x", rotation=25)
    ax.grid(axis="y", alpha=0.25)
    ax.margins(y=0.2)

    finish_plot(
        fig,
        "07_scenario_retention_delta.png",
    )


def low_confidence_plot(df):

    selected = (
        df.set_index("scope")
        .reindex(SCENARIOS)
    )

    fig, ax = plt.subplots(figsize=(10, 5))

    positions = np.arange(len(SCENARIOS))
    width = 0.35

    bars1 = ax.bar(
        positions - width / 2,
        selected["low_conf_frames"],
        width=width,
        label="Frames with low-confidence detections",
    )

    bars2 = ax.bar(
        positions + width / 2,
        selected["low_only_frames"],
        width=width,
        label="Low-confidence only frames",
    )

    ax.bar_label(bars1, padding=3, fontsize=8)
    ax.bar_label(bars2, padding=3, fontsize=8)

    ax.set_xticks(positions)

    ax.set_xticklabels(
        SCENARIOS,
        rotation=25,
        ha="right",
    )

    ax.set_title(
        "Low-confidence Detection Availability"
    )

    ax.set_ylabel("Frames")
    ax.grid(axis="y", alpha=0.25)
    ax.legend()

    finish_plot(
        fig,
        "08_low_confidence_frames.png",
    )


# ==========================================
# Analysis
# ==========================================

def analyze_sweep():

    manifest = load_json(MANIFEST)
    entries = manifest["runs"]

    if (
        len(entries) != 2
        or {e["use_byte"] for e in entries} != set(VALUES)
        or any(e["tracker"] != TRACKER for e in entries)
    ):
        raise RuntimeError("Incomplete Use Byte experiment")

    if (
        Path(manifest["detection_csv"]).resolve()
        != Path(DETECTIONS).resolve()
    ):
        raise RuntimeError("Detection CSV mismatch")

    _, baseline_config = get_baseline()

    detections = pd.read_csv(DETECTIONS)

    detections = detections[
        detections["category"].isin(
            ["dynamic", "negative"]
        )
    ].copy()

    reference = detections[
        ["video", "frame_index", "num_persons"]
    ].rename(columns={
        "num_persons": "reference_detections"
    })

    low_confidence = analyze_low_confidence(detections)

    overall_rows = []
    scenario_rows = []
    video_rows = []

    for entry in entries:

        value = entry["use_byte"]

        run_dir = Path(entry["result_dir"])

        expected_config = dict(baseline_config)
        expected_config["use_byte"] = value

        validate_run(run_dir, expected_config)

        print(f"[Analyze] use_byte={value}")

        overall, scenarios, videos = analyze_run(
            entry,
            reference,
        )

        delay_records = analyze_creation_delay(run_dir)

        all_delays = list(delay_records.values())

        for row in overall + scenarios + videos:

            row["use_byte"] = value

            for key in [
                "match_thresh",
                "track_high_thresh",
                "track_low_thresh",
                "new_track_thresh",
                "fuse_score",
                "delta_t",
                "inertia",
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

    low_confidence.to_csv(
        ANALYSIS / "low_confidence_summary.csv",
        index=False,
    )

    metrics = [
        "initial_id_retention_percent",
        "tracking_coverage_percent",
        "unique_track_count",
        "short_lived_track_ratio_percent",
        "initial_id_recovery_count",
        "mean_track_lifetime_frames",
        "longest_initial_id_run",
        "max_target_gap_frames",
        "mean_creation_delay_frames",
        "creation_failure_count",
        "avg_tracking_ms",
        "p99_tracking_ms",
    ]

    indexed = dynamic.set_index("use_byte")

    delta = pd.DataFrame([
        {
            "metric": metric,
            "use_byte_false": indexed.loc[False, metric],
            "use_byte_true": indexed.loc[True, metric],
            "delta_true_minus_false": (
                indexed.loc[True, metric]
                - indexed.loc[False, metric]
            ),
        }
        for metric in metrics
    ])

    delta.to_csv(
        ANALYSIS / "baseline_delta.csv",
        index=False,
    )

    plots = [
        (
            "initial_id_retention_percent",
            "Initial ID Retention",
            "Retention (%)",
            "01_initial_id_retention.png",
        ),
        (
            "tracking_coverage_percent",
            "Tracking Coverage",
            "Coverage (%)",
            "02_tracking_coverage.png",
        ),
        (
            "unique_track_count",
            "Unique Track Count",
            "Track IDs",
            "03_unique_track_count.png",
        ),
        (
            "avg_tracking_ms",
            "Mean Tracking Latency",
            "Latency (ms)",
            "04_mean_latency.png",
        ),
        (
            "p99_tracking_ms",
            "P99 Tracking Latency",
            "Latency (ms)",
            "05_p99_latency.png",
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

    scenario_bar_plot(
        scenarios,
        "initial_id_retention_percent",
        "Scenario Initial ID Retention",
        "Retention (%)",
        "06_scenario_retention.png",
    )

    scenario_delta_plot(scenarios)

    low_confidence_plot(low_confidence)

    scenario_bar_plot(
        scenarios,
        "max_target_gap_frames",
        "Maximum Initial ID Gap",
        "Gap (frames)",
        "09_scenario_target_gap.png",
    )

    print("\n" + "=" * 70)
    print("Low Confidence Association Ablation")
    print("=" * 70)

    print(
        dynamic[["tracker", "use_byte"] + metrics]
        .round(4)
        .to_string(index=False)
    )

    print("\n[Changes: True - False]")

    print(
        delta.round(4).to_string(index=False)
    )

    print("\n[Low-confidence Detection Summary]")

    print(
        low_confidence.round(4).to_string(index=False)
    )

    print("\n[Negative Results]")

    print(
        overall.loc[
            overall["scope"] == "negative",
            [
                "use_byte",
                "tracked_frames",
                "unique_track_count",
            ],
        ].to_string(index=False)
    )

    print("\nAnalysis Completed")
    print(f"Results: {ANALYSIS}")


# ==========================================
# ZIP Export
# ==========================================

def export_zip():

    output = Path("./tmp/use_byte_analysis.zip")

    manifest = load_json(MANIFEST)

    with ZipFile(output, "w", ZIP_DEFLATED) as z:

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
