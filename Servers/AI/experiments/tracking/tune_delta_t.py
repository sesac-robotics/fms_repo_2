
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

from tune_use_byte import EXPECTED_CONFIG


ROOT = Path(__file__).resolve().parents[2]

RESULTS = ROOT / "results/tracking/tuning"

PREVIOUS_MANIFEST = (
    RESULTS / "use_byte/tuning_manifest.json"
)

OUTPUT = RESULTS / "delta_t"
ANALYSIS = OUTPUT / "analysis"
MANIFEST = OUTPUT / "tuning_manifest.json"

CONFIG_DIR = (
    ROOT / "experiments/tracking/configs/tuning/delta_t"
)

TRACKER = "deepocsort"
PARAMETER = "delta_t"

VALUES = [1, 3, 5, 7]
BASELINE_VALUE = 3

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
        and entry["use_byte"] is False
    ]

    if len(candidates) != 1:
        raise RuntimeError("Invalid baseline")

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
                f"{key}: expected {expected}, "
                f"got {actual}"
            )

    if config[PARAMETER] != BASELINE_VALUE:
        raise RuntimeError("Delta T baseline mismatch")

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

    baseline_dir, baseline_config = get_baseline()

    manifest = {
        "experiment": "deepocsort_delta_t_sweep",
        "parameter": PARAMETER,
        "tracker": TRACKER,
        "detection_csv": str(DETECTIONS),
        "values": VALUES,
        "baseline_value": BASELINE_VALUE,
        "baseline_config": baseline_config,
        "runs": [],
    }

    for value in VALUES:

        config = dict(baseline_config)

        # Change only delta_t.
        config[PARAMETER] = value

        name = f"{TRACKER}_delta_t_{value}"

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
        print(f"Delta T: {value}")
        print("=" * 70)

        is_baseline = value == BASELINE_VALUE

        if is_baseline:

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
            "use_byte": config["use_byte"],
            PARAMETER: value,
            "is_baseline": is_baseline,
            "config_path": str(config_path),
            "result_dir": str(run_dir),
            "tracker_config": config,
        })

        save_manifest(manifest)

        print(
            f"[Progress] "
            f"{len(manifest['runs'])}/{len(VALUES)}"
        )

    print("\nDelta T Sweep Completed")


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


def line_plot(df, metric, title, ylabel, filename):

    selected = df.sort_values(PARAMETER)

    fig, ax = plt.subplots(figsize=(8, 5))

    ax.plot(
        selected[PARAMETER],
        selected[metric],
        marker="o",
        linewidth=2,
        label="Deep OC-SORT",
    )

    baseline = selected[
        selected[PARAMETER] == BASELINE_VALUE
    ]

    ax.scatter(
        baseline[PARAMETER],
        baseline[metric],
        marker="D",
        s=100,
        edgecolors="black",
        zorder=5,
        label="Baseline",
    )

    for row in selected.itertuples():

        x = getattr(row, PARAMETER)
        y = getattr(row, metric)

        if np.isfinite(y):

            ax.annotate(
                f"{y:.3f}",
                (x, y),
                xytext=(0, 10),
                textcoords="offset points",
                ha="center",
                fontsize=9,
            )

    ax.set_title(title)
    ax.set_xlabel("Delta T (Frames)")
    ax.set_ylabel(ylabel)
    ax.set_xticks(VALUES)
    ax.grid(alpha=0.25)
    ax.legend()
    ax.margins(y=0.2)

    finish_plot(fig, filename)


def scenario_heatmap(
    df,
    metric,
    title,
    filename,
    delta=False,
):

    matrix = []

    for value in VALUES:

        selected = (
            df[df[PARAMETER] == value]
            .set_index("scope")
            .reindex(SCENARIOS)
        )

        matrix.append(
            selected[metric].to_numpy()
        )

    matrix = np.asarray(matrix, dtype=float)

    if delta:

        baseline_index = VALUES.index(BASELINE_VALUE)

        matrix = matrix - matrix[baseline_index].copy()

        limit = max(
            float(np.nanmax(np.abs(matrix))),
            1.0,
        )

        cmap = "RdYlGn"

        limits = {
            "vmin": -limit,
            "vmax": limit,
        }

    elif metric.endswith("percent"):

        cmap = "RdYlGn"

        limits = {
            "vmin": 0,
            "vmax": 100,
        }

    else:

        cmap = "RdYlGn_r"
        limits = {}

    fig, ax = plt.subplots(figsize=(11, 5))

    image = ax.imshow(
        np.ma.masked_invalid(matrix),
        cmap=cmap,
        aspect="auto",
        **limits,
    )

    ax.set_xticks(range(len(SCENARIOS)))

    ax.set_xticklabels(
        SCENARIOS,
        rotation=25,
        ha="right",
    )

    ax.set_yticks(range(len(VALUES)))

    ax.set_yticklabels([
        (
            f"Delta T = {value} (Baseline)"
            if value == BASELINE_VALUE
            else f"Delta T = {value}"
        )
        for value in VALUES
    ])

    for i in range(matrix.shape[0]):

        for j in range(matrix.shape[1]):

            value = matrix[i, j]

            if not np.isfinite(value):
                label = "N/A"

            elif delta:
                label = f"{value:+.2f}"

            else:
                label = f"{value:.1f}"

            ax.text(
                j,
                i,
                label,
                ha="center",
                va="center",
                fontsize=10,
            )

    ax.set_title(title)
    fig.colorbar(image, ax=ax)

    finish_plot(fig, filename)


def scenario_line_plot(df):

    fig, ax = plt.subplots(figsize=(9, 5))

    for scenario in SCENARIOS:

        selected = df[
            df["scope"] == scenario
        ].sort_values(PARAMETER)

        ax.plot(
            selected[PARAMETER],
            selected["initial_id_retention_percent"],
            marker="o",
            linewidth=2,
            label=scenario,
        )

    ax.axvline(
        BASELINE_VALUE,
        color="gray",
        linestyle="--",
        alpha=0.7,
    )

    ax.set_title(
        "Scenario Initial ID Retention by Delta T"
    )

    ax.set_xlabel("Delta T (Frames)")
    ax.set_ylabel("Initial ID Retention (%)")
    ax.set_xticks(VALUES)
    ax.set_ylim(0, 105)
    ax.grid(alpha=0.25)
    ax.legend(loc="best")

    finish_plot(
        fig,
        "10_scenario_retention_trends.png",
    )


def tradeoff_plot(df):

    fig, ax = plt.subplots(figsize=(8, 5))

    ax.scatter(
        df["avg_tracking_ms"],
        df["initial_id_retention_percent"],
        s=85,
    )

    for row in df.itertuples():

        ax.annotate(
            f"Delta T = {row.delta_t}",
            (
                row.avg_tracking_ms,
                row.initial_id_retention_percent,
            ),
            xytext=(7, 7),
            textcoords="offset points",
            fontsize=9,
        )

    ax.set_title(
        "Initial ID Retention vs. Mean Latency"
    )

    ax.set_xlabel("Mean Tracking Latency (ms)")
    ax.set_ylabel("Initial ID Retention (%)")
    ax.grid(alpha=0.25)
    ax.margins(0.2)

    finish_plot(
        fig,
        "11_retention_latency_tradeoff.png",
    )


# ==========================================
# Analysis
# ==========================================

def analyze_sweep():

    manifest = load_json(MANIFEST)
    entries = manifest["runs"]

    observed = {
        entry[PARAMETER]
        for entry in entries
    }

    if (
        observed != set(VALUES)
        or len(entries) != len(VALUES)
        or any(
            e["tracker"] != TRACKER
            for e in entries
        )
    ):
        raise RuntimeError("Incomplete Delta T sweep")

    if (
        Path(manifest["detection_csv"]).resolve()
        != Path(DETECTIONS).resolve()
    ):
        raise RuntimeError("Detection CSV mismatch")

    _, baseline_config = get_baseline()

    reference = pd.read_csv(DETECTIONS)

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

        value = entry[PARAMETER]
        run_dir = Path(entry["result_dir"])

        expected_config = dict(baseline_config)
        expected_config[PARAMETER] = value

        validate_run(
            run_dir,
            expected_config,
        )

        print(f"[Analyze] Delta T = {value}")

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

            for key in [
                "match_thresh",
                "track_high_thresh",
                "track_low_thresh",
                "new_track_thresh",
                "fuse_score",
                "use_byte",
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
    ].sort_values(PARAMETER).copy()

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

    # ======================================
    # Baseline Delta
    # ======================================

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
        "mean_track_lifetime_frames": (
            "mean_lifetime_delta_frames"
        ),
        "short_lived_track_ratio_percent": (
            "short_lived_delta_pp"
        ),
        "initial_id_recovery_count": (
            "recovery_delta"
        ),
        "longest_initial_id_run": (
            "longest_run_delta_frames"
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

    baseline = dynamic[
        dynamic[PARAMETER] == BASELINE_VALUE
    ].iloc[0]

    delta_rows = []

    for _, row in dynamic.iterrows():

        result = {
            "tracker": TRACKER,
            PARAMETER: int(row[PARAMETER]),
            "baseline_delta_t": BASELINE_VALUE,
        }

        for metric, output_name in metrics.items():

            result[output_name] = (
                row[metric] - baseline[metric]
            )

        delta_rows.append(result)

    deltas = pd.DataFrame(delta_rows)

    deltas.to_csv(
        ANALYSIS / "baseline_delta.csv",
        index=False,
    )

    # ======================================
    # Generate plots
    # ======================================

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
            "initial_id_recovery_count",
            "Initial ID Recovery",
            "Recovery Count",
            "04_initial_id_recovery.png",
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
    ]

    for metric, title, ylabel, filename in plots:

        line_plot(
            dynamic,
            metric,
            title,
            ylabel,
            filename,
        )

    scenario_heatmap(
        scenarios,
        "initial_id_retention_percent",
        "Scenario Initial ID Retention (%)",
        "07_scenario_retention_heatmap.png",
    )

    scenario_heatmap(
        scenarios,
        "initial_id_retention_percent",
        "Scenario Retention Delta vs. Baseline (%p)",
        "08_scenario_retention_delta_heatmap.png",
        delta=True,
    )

    scenario_heatmap(
        scenarios,
        "max_target_gap_frames",
        "Maximum Initial ID Gap (Frames)",
        "09_scenario_target_gap_heatmap.png",
    )

    scenario_line_plot(scenarios)
    tradeoff_plot(dynamic)

    columns = [
        "tracker",
        PARAMETER,
        "tracking_coverage_percent",
        "initial_id_retention_percent",
        "unique_track_count",
        "mean_track_lifetime_frames",
        "short_lived_track_ratio_percent",
        "initial_id_recovery_count",
        "longest_initial_id_run",
        "max_target_gap_frames",
        "mean_creation_delay_frames",
        "creation_failure_count",
        "avg_tracking_ms",
        "p99_tracking_ms",
    ]

    print("\n" + "=" * 70)
    print("Deep OC-SORT Delta T Optimization")
    print("=" * 70)

    print(
        dynamic[columns]
        .round(4)
        .to_string(index=False)
    )

    print("\n[Changes from Baseline: Delta T = 3]")

    print(
        deltas.round(4).to_string(index=False)
    )

    print("\n[Scenario Initial ID Retention]")

    print(
        scenarios[
            scenarios["scope"].isin(SCENARIOS)
        ].pivot(
            index="scope",
            columns=PARAMETER,
            values="initial_id_retention_percent",
        ).reindex(SCENARIOS).round(4)
    )

    print("\n[Negative Results]")

    print(
        overall.loc[
            overall["scope"] == "negative",
            [
                PARAMETER,
                "tracked_frames",
                "unique_track_count",
            ],
        ].to_string(index=False)
    )

    print("\nAnalysis Completed")
    print(f"Configurations: {len(dynamic)}")
    print(f"Results: {ANALYSIS}")


# ==========================================
# ZIP Export
# ==========================================

def export_zip():

    output = Path("./tmp/delta_t_analysis.zip")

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
