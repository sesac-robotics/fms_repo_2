
import argparse
import hashlib
import json
import re

from collections import defaultdict
from datetime import datetime
from pathlib import Path
from matplotlib.ticker import MaxNLocator

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd


# ==========================================
# Configuration
# ==========================================

ROOT = Path(__file__).resolve().parents[2]

SCENARIO_ORDER = [
    "crossing",
    "forward_backward",
    "left_right",
    "reappearance",
    "robot_moving",
    "rotation",
    "negative",
]

SHORT_TRACK_MAX_FRAMES = 10

DEFAULT_DETECTIONS = (
    "results/detection/"
    "deimv2-pico_imgsz480_conf0.15_20261125_062815/"
    "frame_results.csv"
)

plt.rcParams.update({
    "figure.figsize": (12, 6),
    "font.size": 11,
    "axes.titlesize": 15,
    "axes.labelsize": 11,
    "axes.spines.top": False,
    "axes.spines.right": False,
    "axes.grid": True,
    "grid.alpha": 0.2,
    "axes.axisbelow": True,
})


# ==========================================
# Arguments
# ==========================================

def parse_args():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--results-dir",
        default="results/tracking",
    )

    parser.add_argument(
        "--detections",
        default=DEFAULT_DETECTIONS,
        help="Reference detection CSV",
    )

    parser.add_argument(
        "--output",
        default=None,
    )

    parser.add_argument(
        "--dpi",
        type=int,
        default=200,
    )

    parser.add_argument(
        "--no-timeline",
        action="store_true",
    )

    return parser.parse_args()


def resolve_path(path):

    path = Path(path).expanduser()

    if not path.is_absolute():
        path = ROOT / path

    return path.resolve()


def safe_name(value):

    return re.sub(
        r"[^a-zA-Z0-9_.-]+",
        "_",
        str(value),
    )


def get_scenario(video):

    parts = Path(video).parts

    if parts[0] == "negative":
        return "negative"

    if parts[0] == "dynamic":
        return parts[1]

    return "unknown"


# ==========================================
# Reference Detection Data
# ==========================================

def load_reference(csv_path):

    df = pd.read_csv(csv_path)

    df = df[
        df["category"].isin(["dynamic", "negative"])
    ].copy()

    df = df[
        ["video", "frame_index", "num_persons"]
    ].rename(
        columns={"num_persons": "reference_detections"}
    )

    if df.empty:
        raise RuntimeError("Reference CSV is empty")

    if df.duplicated(
        ["video", "frame_index"]
    ).any():

        raise RuntimeError(
            "Duplicate reference frame keys"
        )

    for video, group in df.groupby("video"):

        indices = sorted(group["frame_index"])

        if indices != list(range(len(indices))):

            raise RuntimeError(
                f"Invalid reference frames: {video}"
            )

    return df


# ==========================================
# Experiment Discovery
# ==========================================

def config_signature(config):

    tracker_config = config.get(
        "tracker_config", {}
    )

    raw = json.dumps(
        tracker_config,
        sort_keys=True,
    )

    return hashlib.sha256(
        raw.encode()
    ).hexdigest()[:8]


def validate_run(run_dir, reference, config):

    frame_path = run_dir / "frame_results.csv"

    summary_path = run_dir / "video_summary.csv"

    if not frame_path.is_file():
        raise RuntimeError("Missing frame_results.csv")

    if not summary_path.is_file():
        raise RuntimeError("Missing video_summary.csv")

    df = pd.read_csv(frame_path)

    required = {
        "video",
        "frame_index",
        "num_detections",
        "num_tracks",
        "tracking_ms",
        "tracks",
    }

    if not required.issubset(df.columns):

        raise RuntimeError(
            f"Missing columns: {required - set(df.columns)}"
        )

    if len(df) != len(reference):

        raise RuntimeError(
            f"Incomplete frames: "
            f"{len(df)}/{len(reference)}"
        )

    if df.duplicated(
        ["video", "frame_index"]
    ).any():

        raise RuntimeError("Duplicate frame keys")

    merged = df.merge(
        reference,
        on=["video", "frame_index"],
        how="outer",
        validate="one_to_one",
        indicator=True,
    )

    if not merged["_merge"].eq("both").all():

        raise RuntimeError(
            "Frame keys do not match reference"
        )

    if not merged["num_detections"].eq(
        merged["reference_detections"]
    ).all():

        raise RuntimeError(
            "Detection counts do not match reference"
        )

    if df["video"].nunique() != config["total_videos"]:

        raise RuntimeError(
            "Completed video count mismatch"
        )

    times = df["tracking_ms"].to_numpy()

    if not np.isfinite(times).all() or (times < 0).any():

        raise RuntimeError("Invalid tracking latency")

    df["parsed_tracks"] = df["tracks"].map(json.loads)

    if not df["parsed_tracks"].map(len).eq(
        df["num_tracks"]
    ).all():

        raise RuntimeError("Track count mismatch")

    df["scenario"] = df["video"].map(get_scenario)

    df = df.sort_values(
        ["video", "frame_index"]
    ).reset_index(drop=True)

    return df


def discover_runs(results_dir, detection_csv, reference):

    latest = {}

    for config_path in sorted(
        results_dir.glob("*/config.json")
    ):

        run_dir = config_path.parent

        try:

            config = json.loads(
                config_path.read_text()
            )

            # Ignore crossing-only / partial experiments
            if config.get("scenario") != "all":
                continue

            # Compare trackers using the same detector
            source = resolve_path(
                config["detection_csv"]
            )

            if source != detection_csv:
                continue

            tracker = config["tracker"]

            signature = config_signature(config)

            key = (tracker, signature)

            df = validate_run(
                run_dir,
                reference,
                config,
            )

            modified = config_path.stat().st_mtime

            item = {
                "tracker": tracker,
                "signature": signature,
                "run_dir": run_dir,
                "config": config,
                "data": df,
                "modified": modified,
            }

            if (
                key not in latest
                or modified > latest[key]["modified"]
            ):

                latest[key] = item

        except Exception as e:

            print(
                f"[Skip] {run_dir.name}: {e}"
            )

    if not latest:

        raise RuntimeError(
            "No complete matching tracking experiments"
        )

    runs = sorted(
        latest.values(),
        key=lambda x: (
            x["tracker"],
            x["signature"],
        ),
    )

    counts = defaultdict(int)

    for run in runs:
        counts[run["tracker"]] += 1

    for run in runs:

        tracker = run["tracker"]

        cfg = run["config"]["tracker_config"]

        label = tracker

        if counts[tracker] > 1:

            reid = "ReID" if cfg.get(
                "with_reid", False
            ) else "NoReID"

            label = (
                f"{tracker}-{reid}-"
                f"{run['signature'][:4]}"
            )

        run["label"] = label

        print(f"[Selected] {label}")
        print(f"  {run['run_dir']}")

    return runs


# ==========================================
# Metric Calculation
# ==========================================

def count_unique_tracks(df):

    # IDs are independent between videos.
    return len({
        (row.video, int(track["track_id"]))
        for row in df.itertuples()
        for track in row.parsed_tracks
    })


def split_continuous_segments(frame_indices):

    indices = np.asarray(
        sorted(set(frame_indices)),
        dtype=np.int64,
    )

    if len(indices) == 0:
        return []

    split_points = (
        np.where(np.diff(indices) > 1)[0] + 1
    )

    return np.split(
        indices,
        split_points,
    )


def longest_continuous_run(frame_indices):

    segments = split_continuous_segments(
        frame_indices
    )

    return max(
        (len(segment) for segment in segments),
        default=0,
    )



def calculate_continuity_metrics(df):

    track_lifetimes = []

    initial_observed_frames = 0
    initial_eval_frames = 0

    initial_recovery_count = 0
    initial_longest_run = 0

    longest_track_run = 0
    max_tracking_gap = 0

    videos_with_initial_track = 0

    initial_track_ids = []
    initial_start_frames = []

    # Track IDs are independent for each video.
    for video, group in df.groupby("video"):

        group = group.sort_values("frame_index")

        scenario = get_scenario(video)

        track_frames = defaultdict(list)

        initial_id = None
        initial_frame = None

        no_track_frames = []

        for row in group.itertuples():

            frame_index = int(row.frame_index)

            ids = sorted({
                int(track["track_id"])
                for track in row.parsed_tracks
            })

            if not ids:

                no_track_frames.append(
                    frame_index
                )

                continue

            # Temporary initial target selection:
            # lowest ID in the first active frame.
            if initial_id is None:

                initial_id = ids[0]

                initial_frame = frame_index

            for track_id in ids:

                track_frames[track_id].append(
                    frame_index
                )

        # ----------------------------------
        # Track lifetime statistics
        # ----------------------------------

        for track_id, frames in track_frames.items():

            observed_frames = len(
                set(frames)
            )

            track_lifetimes.append(
                observed_frames
            )

            continuous_run = longest_continuous_run(
                frames
            )

            longest_track_run = max(
                longest_track_run,
                continuous_run,
            )

        # ----------------------------------
        # Maximum gap without any track
        # ----------------------------------

        gap = longest_continuous_run(
            no_track_frames
        )

        max_tracking_gap = max(
            max_tracking_gap,
            gap,
        )

        # Negative videos have no target.
        # Exclude them from initial ID metrics.
        if scenario == "negative":
            continue

        # Include all dynamic frames,
        # including frames before initialization
        # and frames without a visible person.
        initial_eval_frames += len(group)

        if initial_id is None:

            initial_track_ids.append(None)
            initial_start_frames.append(None)

            continue

        videos_with_initial_track += 1

        initial_track_ids.append(initial_id)

        initial_start_frames.append(
            initial_frame
        )

        target_frames = sorted(
            set(track_frames[initial_id])
        )

        initial_observed_frames += len(
            target_frames
        )

        segments = split_continuous_segments(
            target_frames
        )

        # The first segment is initialization.
        # Additional segments are ID recoveries.
        recovery_count = max(
            0,
            len(segments) - 1,
        )

        initial_recovery_count += (
            recovery_count
        )

        initial_longest_run = max(
            initial_longest_run,
            longest_continuous_run(
                target_frames
            ),
        )

    # --------------------------------------
    # Aggregate initial ID statistics
    # --------------------------------------

    initial_retention = (
        initial_observed_frames
        / initial_eval_frames
        * 100
        if initial_eval_frames > 0
        else np.nan
    )

    # --------------------------------------
    # Aggregate track lifetime statistics
    # --------------------------------------

    lifetimes = np.asarray(
        track_lifetimes,
        dtype=np.int64,
    )

    if lifetimes.size > 0:

        mean_lifetime = float(
            lifetimes.mean()
        )

        median_lifetime = float(
            np.median(lifetimes)
        )

        short_count = int(
            (
                lifetimes
                <= SHORT_TRACK_MAX_FRAMES
            ).sum()
        )

        short_ratio = (
            short_count
            / len(lifetimes)
            * 100
        )

    else:

        mean_lifetime = np.nan
        median_lifetime = np.nan
        short_count = 0
        short_ratio = np.nan

    # Only expose a numeric initial ID
    # when a single dynamic video is analyzed.
    single_video = (
        df["video"].nunique() == 1
        and len(initial_track_ids) == 1
    )

    return {

        "initial_track_id": (
            initial_track_ids[0]
            if single_video
            else None
        ),

        "initial_start_frame": (
            initial_start_frames[0]
            if single_video
            else None
        ),

        "videos_with_initial_track": (
            videos_with_initial_track
        ),

        "initial_id_observed_frames": (
            initial_observed_frames
        ),

        "initial_id_eval_frames": (
            initial_eval_frames
        ),

        "initial_id_retention_percent": (
            initial_retention
        ),

        "initial_id_longest_run_frames": (
            initial_longest_run
        ),

        "initial_id_recovery_count": (
            initial_recovery_count
        ),

        "longest_continuous_track_frames": (
            longest_track_run
        ),

        "mean_track_lifetime_frames": (
            mean_lifetime
        ),

        "median_track_lifetime_frames": (
            median_lifetime
        ),

        "short_lived_track_count": (
            short_count
        ),

        "short_lived_track_ratio_percent": (
            short_ratio
        ),

        "max_tracking_gap_frames": (
            max_tracking_gap
        ),
    }



def calculate_metrics(df):

    detected = df["num_detections"] > 0

    tracked = df["num_tracks"] > 0

    times = df["tracking_ms"].to_numpy()

    total = len(df)

    detected_count = int(detected.sum())

    tracked_count = int(tracked.sum())

    both_count = int(
        (detected & tracked).sum()
    )

    detection_rate = (
        detected_count / total * 100
    )

    tracking_coverage = (
        tracked_count / total * 100
    )

    return {
        "total_frames": total,

        "detected_frames": detected_count,

        "tracked_frames": tracked_count,

        "detection_rate_percent": detection_rate,

        "tracking_coverage_percent": tracking_coverage,

        "coverage_gap_pp": (
            detection_rate - tracking_coverage
        ),

        "detection_without_track_frames": int(
            (detected & ~tracked).sum()
        ),

        "track_without_detection_frames": int(
            (~detected & tracked).sum()
        ),

        "tracking_given_detection_percent": (
            both_count / detected_count * 100
            if detected_count > 0
            else np.nan
        ),

        "unique_track_count": count_unique_tracks(df),

        "avg_tracking_ms": float(times.mean()),

        "p95_tracking_ms": float(
            np.percentile(times, 95)
        ),

        "p99_tracking_ms": float(
            np.percentile(times, 99)
        ),

        "max_tracking_ms": float(times.max()),

        # Additional continuity metrics
        **calculate_continuity_metrics(df),
    }


def build_summaries(runs):

    video_rows = []

    scenario_rows = []

    overall_rows = []

    for run in runs:

        df = run["data"]

        label = run["label"]

        for video, group in df.groupby("video"):

            video_rows.append({
                "tracker": label,
                "video": video,
                "scenario": get_scenario(video),
                **calculate_metrics(group),
            })

        for scenario, group in df.groupby("scenario"):

            scenario_rows.append({
                "tracker": label,
                "scenario": scenario,
                **calculate_metrics(group),
            })

        for category in ["dynamic", "negative", "all"]:

            if category == "all":

                group = df

            elif category == "negative":

                group = df[
                    df["scenario"] == "negative"
                ]

            else:

                group = df[
                    df["scenario"] != "negative"
                ]

            if group.empty:
                continue

            overall_rows.append({
                "tracker": label,
                "category": category,
                **calculate_metrics(group),
            })

    return (
        pd.DataFrame(video_rows),
        pd.DataFrame(scenario_rows),
        pd.DataFrame(overall_rows),
    )


# ==========================================
# Plot Helpers
# ==========================================

def save_plot(fig, path, dpi):

    fig.tight_layout()

    fig.savefig(
        path,
        dpi=dpi,
        bbox_inches="tight",
        facecolor="white",
    )

    plt.close(fig)


def grouped_bar(
    df,
    index,
    columns,
    metric,
    title,
    ylabel,
    output,
    dpi,
    order=None,
    ylim=None,
    fmt="%.2f",
):

    pivot = df.pivot(
        index=index,
        columns=columns,
        values=metric,
    )

    if order is not None:

        pivot = pivot.reindex([
            value for value in order
            if value in pivot.index
        ])

    ax = pivot.plot(
        kind="bar",
        figsize=(13, 6),
        width=0.8,
        rot=20,
    )

    ax.set_title(title)

    ax.set_xlabel("")

    ax.set_ylabel(ylabel)

    if ylim is not None:
        ax.set_ylim(*ylim)

    for container in ax.containers:

        ax.bar_label(
            container,
            fmt=fmt,
            padding=3,
            fontsize=8,
        )

    ax.legend(
        title=None,
        frameon=False,
    )

    save_plot(ax.figure, output, dpi)


# ==========================================
# Summary Graphs
# ==========================================

def plot_summary(
    scenario_df,
    overall_df,
    output_dir,
    dpi,
):

    dynamic = scenario_df[
        scenario_df["scenario"] != "negative"
    ].copy()

    overall_dynamic = overall_df[
        overall_df["category"] == "dynamic"
    ].copy()

    negative = overall_df[
        overall_df["category"] == "negative"
    ].copy()

    # 01: Detection and Tracking Coverage

    detection = (
        dynamic
        .drop_duplicates("scenario")
        [["scenario", "detection_rate_percent"]]
        .rename(columns={
            "detection_rate_percent": "coverage"
        })
    )

    detection["series"] = "Detection"

    tracking = dynamic[
        ["scenario", "tracker", "tracking_coverage_percent"]
    ].rename(columns={
        "tracker": "series",
        "tracking_coverage_percent": "coverage",
    })

    coverage = pd.concat(
        [detection, tracking],
        ignore_index=True,
    )

    grouped_bar(
        coverage,
        "scenario",
        "series",
        "coverage",
        "Detection and Tracking Coverage",
        "Coverage (%)",
        output_dir / "01_tracking_coverage.png",
        dpi,
        order=SCENARIO_ORDER,
        ylim=(0, 115),
        fmt="%.1f",
    )

    # 02: Coverage Gap

    grouped_bar(
        dynamic,
        "scenario",
        "tracker",
        "coverage_gap_pp",
        "Detection - Tracking Coverage Gap",
        "Coverage gap (percentage points)",
        output_dir / "02_coverage_gap.png",
        dpi,
        order=SCENARIO_ORDER,
    )

    # 03: Unique Track IDs

    grouped_bar(
        scenario_df,
        "scenario",
        "tracker",
        "unique_track_count",
        "Unique Track IDs by Scenario",
        "Unique Track IDs (not ID switches)",
        output_dir / "03_unique_track_ids.png",
        dpi,
        order=SCENARIO_ORDER,
        fmt="%.0f",
    )

    # 04: Average Tracking Latency

    grouped_bar(
        scenario_df,
        "scenario",
        "tracker",
        "avg_tracking_ms",
        "Average Tracking Latency",
        "Latency (ms)",
        output_dir / "04_tracking_latency.png",
        dpi,
        order=SCENARIO_ORDER,
        fmt="%.3f",
    )

    # 05: Overall Dynamic Coverage

    ax = overall_dynamic.set_index("tracker")[
        [
            "detection_rate_percent",
            "tracking_coverage_percent",
        ]
    ].rename(columns={
        "detection_rate_percent": "Detection",
        "tracking_coverage_percent": "Tracking",
    }).plot.bar(
        figsize=(10, 6),
        rot=0,
    )

    ax.set_title("Overall Dynamic Coverage")

    ax.set_ylabel("Coverage (%)")

    ax.set_xlabel("")

    ax.set_ylim(0, 115)

    for container in ax.containers:

        ax.bar_label(
            container,
            fmt="%.2f%%",
            padding=3,
        )

    ax.legend(frameon=False)

    save_plot(
        ax.figure,
        output_dir / "05_overall_coverage.png",
        dpi,
    )

    # 06: Overall Latency Distribution

    ax = overall_dynamic.set_index("tracker")[
        [
            "avg_tracking_ms",
            "p95_tracking_ms",
            "p99_tracking_ms",
        ]
    ].rename(columns={
        "avg_tracking_ms": "Mean",
        "p95_tracking_ms": "P95",
        "p99_tracking_ms": "P99",
    }).plot.bar(
        figsize=(10, 6),
        rot=0,
    )

    ax.set_title("Overall Dynamic Tracking Latency")

    ax.set_ylabel("Latency (ms)")

    ax.set_xlabel("")

    for container in ax.containers:

        ax.bar_label(
            container,
            fmt="%.3f",
            padding=3,
        )

    ax.legend(frameon=False)

    save_plot(
        ax.figure,
        output_dir / "06_overall_latency.png",
        dpi,
    )

    # 07: Negative Tracking

    if not negative.empty:

        fig, ax = plt.subplots(
            figsize=(10, 6)
        )

        bars = ax.bar(
            negative["tracker"],
            negative["tracking_coverage_percent"],
        )

        ax.bar_label(
            bars,
            fmt="%.2f%%",
            padding=5,
        )

        ax.set_title(
            "False Track Coverage in Negative Videos"
        )

        ax.set_ylabel(
            "Frames with active tracks (%)"
        )

        ax.set_ylim(
            0,
            max(
                5,
                negative[
                    "tracking_coverage_percent"
                ].max() * 1.2,
            ),
        )

        save_plot(
            fig,
            output_dir / "07_negative_tracking.png",
            dpi,
        )

    # 08: Coverage-Latency Trade-off

    fig, ax = plt.subplots(
        figsize=(10, 6)
    )

    for row in overall_dynamic.itertuples():

        ax.scatter(
            row.avg_tracking_ms,
            row.tracking_coverage_percent,
            s=100,
            label=row.tracker,
        )

        ax.annotate(
            row.tracker,
            (
                row.avg_tracking_ms,
                row.tracking_coverage_percent,
            ),
            xytext=(8, 8),
            textcoords="offset points",
        )

    ax.set_title(
        "Tracking Coverage vs. Latency"
    )

    ax.set_xlabel(
        "Average Tracking Latency (ms)"
    )

    ax.set_ylabel(
        "Dynamic Tracking Coverage (%)"
    )

    ax.set_ylim(0, 110)

    ax.set_xlim(left=0)

    ax.legend(frameon=False)

    save_plot(
        fig,
        output_dir / "08_coverage_latency_tradeoff.png",
        dpi,
    )



def plot_continuity_summary(
    scenario_df,
    overall_df,
    output_dir,
    dpi,
):

    dynamic = scenario_df[
        scenario_df["scenario"] != "negative"
    ].copy()

    overall_dynamic = overall_df[
        overall_df["category"] == "dynamic"
    ].copy()

    metrics = [

        {
            "metric": "initial_id_retention_percent",
            "filename": "09_initial_id_retention.png",
            "title": "Initial Track ID Retention",
            "ylabel": "Initial ID retention (%)",
            "ylim": (0, 115),
            "fmt": "%.1f",
        },

        {
            "metric": "initial_id_longest_run_frames",
            "filename": "10_initial_id_longest_run.png",
            "title": "Longest Continuous Initial ID Run",
            "ylabel": "Consecutive frames",
            "ylim": None,
            "fmt": "%.0f",
        },

        {
            "metric": "initial_id_recovery_count",
            "filename": "11_initial_id_recovery.png",
            "title": "Initial Track ID Recovery Count",
            "ylabel": "ID reappearance events",
            "ylim": None,
            "fmt": "%.0f",
        },

        {
            "metric": "longest_continuous_track_frames",
            "filename": "12_longest_continuous_track.png",
            "title": "Longest Continuous Track",
            "ylabel": "Consecutive frames",
            "ylim": None,
            "fmt": "%.0f",
        },

        {
            "metric": "mean_track_lifetime_frames",
            "filename": "13_mean_track_lifetime.png",
            "title": "Mean Track Lifetime",
            "ylabel": "Observed frames per track",
            "ylim": None,
            "fmt": "%.1f",
        },

        {
            "metric": "median_track_lifetime_frames",
            "filename": "14_median_track_lifetime.png",
            "title": "Median Track Lifetime",
            "ylabel": "Observed frames per track",
            "ylim": None,
            "fmt": "%.1f",
        },

        {
            "metric": "short_lived_track_ratio_percent",
            "filename": "15_short_lived_track_ratio.png",
            "title": (
                "Short-lived Track Ratio "
                f"(<= {SHORT_TRACK_MAX_FRAMES} frames)"
            ),
            "ylabel": "Short-lived tracks (%)",
            "ylim": (0, 115),
            "fmt": "%.1f",
        },

        {
            "metric": "max_tracking_gap_frames",
            "filename": "16_max_tracking_gap.png",
            "title": "Maximum Gap Without Active Tracks",
            "ylabel": "Consecutive frames",
            "ylim": None,
            "fmt": "%.0f",
        },

        {
            "metric": "detection_without_track_frames",
            "filename": "17_detection_without_track.png",
            "title": "Detection Without Active Tracks",
            "ylabel": "Number of frames",
            "ylim": None,
            "fmt": "%.0f",
        },

    ]

    for item in metrics:

        grouped_bar(
            dynamic,
            "scenario",
            "tracker",
            item["metric"],
            item["title"],
            item["ylabel"],
            output_dir / item["filename"],
            dpi,
            order=SCENARIO_ORDER,
            ylim=item["ylim"],
            fmt=item["fmt"],
        )

    # --------------------------------------
    # 18: Overall Coverage vs Initial ID
    # --------------------------------------

    ax = overall_dynamic.set_index(
        "tracker"
    )[
        [
            "detection_rate_percent",
            "tracking_coverage_percent",
            "initial_id_retention_percent",
        ]
    ].rename(columns={
        "detection_rate_percent": "Detection",
        "tracking_coverage_percent": "Tracking",
        "initial_id_retention_percent": "Initial ID",
    }).plot.bar(
        figsize=(11, 6),
        rot=0,
    )

    ax.set_title(
        "Detection, Tracking and Initial ID Retention"
    )

    ax.set_ylabel("Coverage / Retention (%)")

    ax.set_xlabel("")

    ax.set_ylim(0, 115)

    for container in ax.containers:

        ax.bar_label(
            container,
            fmt="%.2f%%",
            padding=3,
        )

    ax.legend(frameon=False)

    save_plot(
        ax.figure,
        output_dir / "18_overall_initial_id.png",
        dpi,
    )

    # --------------------------------------
    # 19: Initial ID Retention vs Latency
    # --------------------------------------

    fig, ax = plt.subplots(
        figsize=(10, 6)
    )

    for row in overall_dynamic.itertuples():

        ax.scatter(
            row.avg_tracking_ms,
            row.initial_id_retention_percent,
            s=100,
            label=row.tracker,
        )

        ax.annotate(
            row.tracker,
            (
                row.avg_tracking_ms,
                row.initial_id_retention_percent,
            ),
            xytext=(8, 8),
            textcoords="offset points",
        )

    ax.set_title(
        "Initial ID Retention vs. Tracking Latency"
    )

    ax.set_xlabel(
        "Average Tracking Latency (ms)"
    )

    ax.set_ylabel(
        "Initial ID Retention (%)"
    )

    ax.set_xlim(
        0,
        max(
            0.1,
            overall_dynamic[
                "avg_tracking_ms"
            ].max() * 1.3,
        ),
    )

    ax.set_ylim(0, 110)

    ax.legend(frameon=False)

    save_plot(
        fig,
        output_dir
        / "19_initial_id_latency_tradeoff.png",
        dpi,
    )


# ==========================================
# Per-video Timeline
# ==========================================


def plot_timeline(
    df,
    label,
    video,
    output_dir,
    dpi,
):

    df = df.sort_values("frame_index")

    fig, ax = plt.subplots(
        figsize=(15, 5)
    )

    frames = df["frame_index"].to_numpy()

    detections = df["num_detections"].to_numpy()

    tracks = df["num_tracks"].to_numpy()

    # Include the final frame interval.
    x = np.append(
        frames,
        frames[-1] + 1,
    )

    detection_y = np.append(
        detections,
        detections[-1],
    )

    tracking_y = np.append(
        tracks,
        tracks[-1],
    )

    ax.step(
        x,
        detection_y,
        where="post",
        label="Detections",
        alpha=0.65,
    )

    ax.step(
        x,
        tracking_y,
        where="post",
        label="Active Tracks",
    )

    # Integer-only object count ticks.
    ax.yaxis.set_major_locator(
        MaxNLocator(integer=True)
    )

    max_count = max(
        int(detections.max()),
        int(tracks.max()),
        1,
    )

    ax.set_ylim(
        0,
        max_count + 0.5,
    )

    ax.set_xlim(
        frames[0],
        frames[-1] + 1,
    )

    ax.set_title(
        f"{label} | {get_scenario(video)} "
        "| Detection and Tracking Timeline"
    )

    ax.set_xlabel("Frame Index")

    ax.set_ylabel(
        "Number of Detections / Tracks"
    )

    ax.legend(frameon=False)

    filename = (
        f"{safe_name(label)}_"
        f"{safe_name(Path(video).stem)}.png"
    )

    save_plot(
        fig,
        output_dir / filename,
        dpi,
    )



# ==========================================
# Track ID Lifetime
# ==========================================

def plot_track_lifetimes(
    df,
    label,
    video,
    output_dir,
    dpi,
):

    track_frames = defaultdict(list)

    for row in df.itertuples():

        for track in row.parsed_tracks:

            track_id = int(track["track_id"])

            track_frames[track_id].append(
                row.frame_index
            )

    track_ids = sorted(track_frames)

    fig, ax = plt.subplots(
        figsize=(
            15,
            max(4, len(track_ids) * 0.28 + 2),
        )
    )

    rows = []

    for position, track_id in enumerate(track_ids):

        indices = np.array(
            sorted(set(track_frames[track_id]))
        )

        # Split discontinuous observations.
        # Missing intervals must not be drawn
        # as continuous tracking.
        segments = np.split(
            indices,
            np.where(np.diff(indices) > 1)[0] + 1,
        )

        intervals = [
            (
                int(segment[0]),
                int(segment[-1] - segment[0] + 1),
            )
            for segment in segments
            if len(segment) > 0
        ]

        ax.broken_barh(
            intervals,
            (position - 0.35, 0.7),
        )

        rows.append({
            "tracker": label,
            "video": video,
            "track_id": track_id,
            "first_frame": int(indices[0]),
            "last_frame": int(indices[-1]),
            "observed_frames": len(indices),
            "observed_segments": len(intervals),
        })

    if not track_ids:

        ax.text(
            0.5,
            0.5,
            "No active tracks",
            transform=ax.transAxes,
            ha="center",
            va="center",
        )

    ax.set_yticks(
        range(len(track_ids)),
        [str(track_id) for track_id in track_ids],
    )

    ax.set_xlim(
        0,
        int(df["frame_index"].max()) + 1,
    )

    ax.set_title(
        f"{label} | {get_scenario(video)} "
        f"| Track ID Lifetimes"
    )

    ax.set_xlabel("Frame Index")

    ax.set_ylabel("Track ID")

    filename = (
        f"{safe_name(label)}_"
        f"{safe_name(Path(video).stem)}.png"
    )

    save_plot(
        fig,
        output_dir / filename,
        dpi,
    )

    return rows


def plot_initial_id_timeline(
    df,
    label,
    video,
    output_dir,
    dpi,
):

    df = df.sort_values("frame_index")

    initial_id = None

    if get_scenario(video) != "negative":

        for row in df.itertuples():

            ids = sorted({
                int(track["track_id"])
                for track in row.parsed_tracks
            })

            if ids:

                initial_id = ids[0]

                break

    state_frames = {
        "INITIAL_ID": [],
        "OTHER_IDS_ONLY": [],
        "NO_TRACK": [],
    }

    for row in df.itertuples():

        ids = {
            int(track["track_id"])
            for track in row.parsed_tracks
        }

        frame_index = int(
            row.frame_index
        )

        if not ids:

            state = "NO_TRACK"

        elif initial_id in ids:

            state = "INITIAL_ID"

        else:

            state = "OTHER_IDS_ONLY"

        state_frames[state].append(
            frame_index
        )

    fig, ax = plt.subplots(
        figsize=(15, 4)
    )

    states = [

        (
            "NO_TRACK",
            "No Active Track",
            "tab:gray",
        ),

        (
            "OTHER_IDS_ONLY",
            "Other IDs Only",
            "tab:orange",
        ),

        (
            "INITIAL_ID",
            "Initial ID Active",
            "tab:green",
        ),
    ]

    for position, (
        state,
        state_label,
        color,
    ) in enumerate(states):

        segments = split_continuous_segments(
            state_frames[state]
        )

        intervals = [
            (
                int(segment[0]),
                len(segment),
            )
            for segment in segments
        ]

        if intervals:

            ax.broken_barh(
                intervals,
                (position - 0.3, 0.6),
                facecolors=color,
            )

    ax.set_yticks(
        range(len(states)),
        [item[1] for item in states],
    )

    ax.set_ylim(-0.6, 2.6)

    ax.set_xlim(
        0,
        int(df["frame_index"].max()) + 1,
    )

    initial_text = (
        str(initial_id)
        if initial_id is not None
        else "None"
    )

    ax.set_title(
        f"{label} | {get_scenario(video)} "
        f"| Initial Track ID: {initial_text}"
    )

    ax.set_xlabel("Frame Index")

    filename = (
        f"{safe_name(label)}_"
        f"{safe_name(Path(video).stem)}.png"
    )

    save_plot(
        fig,
        output_dir / filename,
        dpi,
    )



# ==========================================
# Main
# ==========================================

def main():

    args = parse_args()

    results_dir = resolve_path(
        args.results_dir
    )

    detection_csv = resolve_path(
        args.detections
    )

    reference = load_reference(
        detection_csv
    )

    runs = discover_runs(
        results_dir,
        detection_csv,
        reference,
    )

    timestamp = datetime.now().strftime(
        "%Y%m%d_%H%M%S_%f"
    )

    if args.output:

        output_dir = resolve_path(
            args.output
        )

    else:

        output_dir = (
            results_dir
            / "analysis"
            / timestamp
        )

    output_dir.mkdir(
        parents=True,
        exist_ok=True,
    )

    print("\n" + "=" * 60)
    print("Tracking Analysis")
    print("=" * 60)
    print("Trackers:", len(runs))
    print("Reference Frames:", len(reference))
    print("Output:", output_dir)

    (
        video_df,
        scenario_df,
        overall_df,
    ) = build_summaries(runs)

    # Save numerical results

    video_df.to_csv(
        output_dir / "video_comparison.csv",
        index=False,
    )

    scenario_df.to_csv(
        output_dir / "scenario_comparison.csv",
        index=False,
    )

    overall_df.to_csv(
        output_dir / "overall_summary.csv",
        index=False,
    )

    # Generate summary plots

    plot_summary(
        scenario_df,
        overall_df,
        output_dir,
        args.dpi,
    )

    plot_continuity_summary(
        scenario_df,
        overall_df,
        output_dir,
        args.dpi,
    )

    # Generate per-video plots

    if not args.no_timeline:

        timeline_dir = output_dir / "timelines"

        lifetime_dir = output_dir / "track_lifetimes"

        initial_id_dir = (
            output_dir / "initial_id_timelines"
        )

        initial_id_dir.mkdir(
            exist_ok=True
        )

        timeline_dir.mkdir(exist_ok=True)

        lifetime_dir.mkdir(exist_ok=True)

        lifetime_rows = []

        for run in runs:

            for video, df in run["data"].groupby("video"):

                plot_timeline(
                    df,
                    run["label"],
                    video,
                    timeline_dir,
                    args.dpi,
                )

                plot_initial_id_timeline(
                    df,
                    run["label"],
                    video,
                    initial_id_dir,
                    args.dpi,
                )

                rows = plot_track_lifetimes(
                    df,
                    run["label"],
                    video,
                    lifetime_dir,
                    args.dpi,
                )

                lifetime_rows.extend(rows)

        pd.DataFrame(
            lifetime_rows,
            columns=[
                "tracker",
                "video",
                "track_id",
                "first_frame",
                "last_frame",
                "observed_frames",
                "observed_segments",
            ],
        ).to_csv(
            output_dir / "track_lifetimes.csv",
            index=False,
        )

    # Record selected experiments

    manifest = {
        "reference_detection_csv": str(detection_csv),
        "reference_frames": len(reference),
        "selected_runs": [
            {
                "label": run["label"],
                "tracker": run["tracker"],
                "run_dir": str(run["run_dir"]),
                "config": run["config"],
            }
            for run in runs
        ],
        "limitations": [
            "Detection coverage is not recall.",
            "Tracking coverage is not identity accuracy.",
            "Unique track IDs are not ID switches.",
            "Latency excludes detection and video decoding.",

            "Initial ID retention is not identity accuracy.",
            "ID recovery is not verified person re-identification.",
            "Target absence is included in retention denominator.",
            "Frame-based durations depend on source FPS.",
        ],
        "continuity_settings": {

            "initial_id_selection": (
                "Lowest track ID in first active frame"
            ),

            "initial_id_denominator": (
                "All frames in dynamic videos"
            ),

            "short_track_max_frames": (
                SHORT_TRACK_MAX_FRAMES
            ),

            "track_lifetime_definition": (
                "Number of frames where track ID is active"
            ),
        },
    }

    (output_dir / "analysis_manifest.json").write_text(
        json.dumps(
            manifest,
            indent=2,
            ensure_ascii=False,
        )
    )

    print("\n[Overall Dynamic Results]")

    dynamic = overall_df[
        overall_df["category"] == "dynamic"
    ]

    columns = [
        "tracker",
        "total_frames",
        "detection_rate_percent",
        "tracking_coverage_percent",
        "initial_id_retention_percent",
        "unique_track_count",
        "mean_track_lifetime_frames",
        "short_lived_track_ratio_percent",
        "initial_id_recovery_count",
        "avg_tracking_ms",
        "p95_tracking_ms",
        "p99_tracking_ms",
    ]

    print(
        dynamic[columns]
        .round(4)
        .to_string(index=False)
    )

    print("\n" + "=" * 60)
    print("Analysis Completed")
    print("=" * 60)
    print("Trackers:", len(runs))
    print(
        "PNG Files:",
        len(list(output_dir.rglob("*.png"))),
    )
    print("Results:", output_dir)


if __name__ == "__main__":

    main()
