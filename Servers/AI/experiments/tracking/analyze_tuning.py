
import json
from collections import Counter
from pathlib import Path

import matplotlib
matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd


ROOT = Path(__file__).resolve().parents[2]

TUNING_DIR = ROOT / "results/tracking/tuning/track_buffer"
MANIFEST = TUNING_DIR / "tuning_manifest.json"
OUTPUT = TUNING_DIR / "analysis"

TRACKERS = [
    "bytetrack",
    "fasttrack",
    "deepocsort",
]

BUFFERS = [30, 60, 90, 150]

SCENARIOS = [
    "crossing",
    "forward_backward",
    "left_right",
    "reappearance",
    "robot_moving",
    "rotation",
]

LABELS = {
    "bytetrack": "ByteTrack",
    "fasttrack": "FastTracker",
    "deepocsort": "Deep OC-SORT",
}


def get_scenario(video):
    parts = Path(video).parts

    if parts[0] == "negative":
        return "negative"

    return parts[1]


def run_lengths(mask):
    mask = np.asarray(mask, dtype=bool)

    padded = np.r_[False, mask, False].astype(int)

    changes = np.diff(padded)

    starts = np.where(changes == 1)[0]
    ends = np.where(changes == -1)[0]

    return ends - starts


def max_run(mask):
    lengths = run_lengths(mask)

    return int(lengths.max()) if len(lengths) else 0


def analyze_video(video, group):
    group = group.sort_values("frame_index")

    expected = np.arange(len(group))

    if not np.array_equal(
        group["frame_index"].to_numpy(),
        expected,
    ):
        raise RuntimeError(
            f"Invalid frame sequence: {video}"
        )

    frame_ids = []

    for row in group.itertuples():
        tracks = json.loads(row.tracks)

        ids = {
            int(track["track_id"])
            for track in tracks
        }

        if len(ids) != int(row.num_tracks):
            raise RuntimeError(
                f"Track count mismatch: {video}"
            )

        frame_ids.append(ids)

    # First ID observed in the earliest non-empty frame.
    # If several IDs appear together, use the smallest ID.
    initial_id = next(
        (min(ids) for ids in frame_ids if ids),
        None,
    )

    initial_active = np.array([
        initial_id is not None and initial_id in ids
        for ids in frame_ids
    ])

    detected = (
        group["num_detections"].to_numpy() > 0
    )

    tracked = (
        group["num_tracks"].to_numpy() > 0
    )

    latency = group["tracking_ms"].to_numpy(
        dtype=float
    )

    if not np.isfinite(latency).all():
        raise RuntimeError(
            f"Invalid latency: {video}"
        )

    lifetimes = Counter()

    for ids in frame_ids:
        lifetimes.update(ids)

    segments = run_lengths(initial_active)

    scenario = get_scenario(video)

    return {
        "video": video,
        "scenario": scenario,
        "total_frames": len(group),
        "detected_frames": int(detected.sum()),
        "tracked_frames": int(tracked.sum()),
        "initial_id": initial_id,
        "initial_id_frames": int(initial_active.sum()),
        "unique_track_count": len(lifetimes),
        "longest_initial_id_run": max_run(initial_active),
        "initial_id_recovery_count": max(
            0, len(segments) - 1
        ),
        "max_target_gap_frames": (
            max_run(~initial_active)
            if scenario != "negative"
            else 0
        ),
        "max_tracking_gap_frames": max_run(~tracked),
        "detection_without_track_frames": int(
            (detected & ~tracked).sum()
        ),
        "lifetimes": list(lifetimes.values()),
        "latency": latency,
    }


def aggregate(videos, tracker, buffer, scope):
    total = sum(v["total_frames"] for v in videos)

    detected = sum(
        v["detected_frames"] for v in videos
    )

    tracked = sum(
        v["tracked_frames"] for v in videos
    )

    initial = sum(
        v["initial_id_frames"] for v in videos
    )

    lifetimes = np.asarray([
        lifetime
        for v in videos
        for lifetime in v["lifetimes"]
    ])

    latency = np.concatenate([
        v["latency"] for v in videos
    ])

    return {
        "tracker": tracker,
        "track_buffer": buffer,
        "scope": scope,
        "total_frames": total,
        "detected_frames": detected,
        "tracked_frames": tracked,
        "initial_id_frames": initial,
        "detection_rate_percent": detected / total * 100,
        "tracking_coverage_percent": tracked / total * 100,
        "initial_id_retention_percent": (
            initial / total * 100
            if scope != "negative"
            else np.nan
        ),
        "unique_track_count": len(lifetimes),
        "mean_track_lifetime_frames": (
            float(lifetimes.mean())
            if len(lifetimes) else 0
        ),
        "median_track_lifetime_frames": (
            float(np.median(lifetimes))
            if len(lifetimes) else 0
        ),
        "short_lived_track_ratio_percent": (
            float((lifetimes <= 10).mean() * 100)
            if len(lifetimes) else 0
        ),
        "initial_id_recovery_count": sum(
            v["initial_id_recovery_count"]
            for v in videos
        ),
        "longest_initial_id_run": max(
            v["longest_initial_id_run"]
            for v in videos
        ),
        "max_target_gap_frames": max(
            v["max_target_gap_frames"]
            for v in videos
        ),
        "max_tracking_gap_frames": max(
            v["max_tracking_gap_frames"]
            for v in videos
        ),
        "detection_without_track_frames": sum(
            v["detection_without_track_frames"]
            for v in videos
        ),
        "avg_tracking_ms": float(latency.mean()),
        "p95_tracking_ms": float(
            np.percentile(latency, 95)
        ),
        "p99_tracking_ms": float(
            np.percentile(latency, 99)
        ),
    }


def validate_reference(frames, reference):
    keys = ["video", "frame_index"]

    if frames.duplicated(keys).any():
        raise RuntimeError("Duplicate tracking frames")

    if len(frames) != len(reference):
        raise RuntimeError("Frame count mismatch")

    merged = frames[
        keys + ["num_detections"]
    ].merge(
        reference,
        on=keys,
        how="inner",
        validate="one_to_one",
    )

    if len(merged) != len(reference):
        raise RuntimeError("Reference frame mismatch")

    if not np.array_equal(
        merged["num_detections"].to_numpy(),
        merged["reference_detections"].to_numpy(),
    ):
        raise RuntimeError("Detection input mismatch")


def analyze_run(entry, reference):
    run_dir = Path(entry["result_dir"])

    tracker = entry["tracker"]
    buffer = entry["track_buffer"]

    frames = pd.read_csv(
        run_dir / "frame_results.csv"
    )

    validate_reference(frames, reference)

    videos = [
        analyze_video(video, group)
        for video, group in frames.groupby(
            "video",
            sort=False,
        )
    ]

    dynamic = [
        v for v in videos
        if v["scenario"] != "negative"
    ]

    negative = [
        v for v in videos
        if v["scenario"] == "negative"
    ]

    overall = [
        aggregate(dynamic, tracker, buffer, "dynamic"),
        aggregate(negative, tracker, buffer, "negative"),
    ]

    scenarios = []

    for scenario in SCENARIOS + ["negative"]:
        selected = [
            v for v in videos
            if v["scenario"] == scenario
        ]

        if selected:
            scenarios.append(
                aggregate(
                    selected,
                    tracker,
                    buffer,
                    scenario,
                )
            )

    video_rows = []

    for v in videos:
        row = aggregate(
            [v],
            tracker,
            buffer,
            v["scenario"],
        )

        row["video"] = v["video"]
        row["initial_id"] = v["initial_id"]

        video_rows.append(row)

    return overall, scenarios, video_rows


def finish_plot(fig, filename):
    fig.tight_layout()

    fig.savefig(
        OUTPUT / filename,
        dpi=200,
        bbox_inches="tight",
    )

    plt.close(fig)


def line_plot(df, metric, title, ylabel, filename):
    fig, ax = plt.subplots(figsize=(9, 5))

    for tracker in TRACKERS:
        group = df[
            df["tracker"] == tracker
        ].sort_values("track_buffer")

        ax.plot(
            group["track_buffer"],
            group[metric],
            marker="o",
            linewidth=2,
            label=LABELS[tracker],
        )

        for x, y in zip(
            group["track_buffer"],
            group[metric],
        ):
            ax.annotate(
                f"{y:.2f}",
                (x, y),
                xytext=(0, 7),
                textcoords="offset points",
                ha="center",
                fontsize=8,
            )

    ax.set_title(title)
    ax.set_xlabel("Track Buffer")
    ax.set_ylabel(ylabel)
    ax.set_xticks(BUFFERS)
    ax.grid(alpha=0.25)
    ax.legend()

    finish_plot(fig, filename)


def scenario_heatmap(df, metric, title, filename):
    labels = []
    values = []

    for tracker in TRACKERS:
        for buffer in BUFFERS:
            selected = df[
                (df["tracker"] == tracker)
                & (df["track_buffer"] == buffer)
            ].set_index("scope")

            labels.append(
                f"{LABELS[tracker]} / {buffer}"
            )

            values.append([
                selected.loc[s, metric]
                if s in selected.index
                else np.nan
                for s in SCENARIOS
            ])

    matrix = np.asarray(values, dtype=float)

    fig, ax = plt.subplots(figsize=(11, 8))

    cmap = (
        "RdYlGn_r"
        if "gap" in metric
        else "RdYlGn"
    )

    image = ax.imshow(
        matrix,
        aspect="auto",
        cmap=cmap,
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

    for tracker in TRACKERS:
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
                f"B{row.track_buffer}",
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

    for tracker in TRACKERS:
        group = dynamic[
            dynamic["tracker"] == tracker
        ]

        baseline = group[
            group["track_buffer"] == 30
        ].iloc[0]

        for row in group.itertuples():
            rows.append({
                "tracker": tracker,
                "track_buffer": row.track_buffer,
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
                "latency_delta_ms": (
                    row.avg_tracking_ms
                    - baseline.avg_tracking_ms
                ),
                "target_gap_delta_frames": (
                    row.max_target_gap_frames
                    - baseline.max_target_gap_frames
                ),
            })

    return pd.DataFrame(rows)


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)

    with open(MANIFEST, encoding="utf-8") as f:
        manifest = json.load(f)

    entries = manifest["runs"]

    expected = {
        (tracker, buffer)
        for tracker in TRACKERS
        for buffer in BUFFERS
    }

    observed = {
        (e["tracker"], e["track_buffer"])
        for e in entries
    }

    if observed != expected or len(entries) != len(expected):
        raise RuntimeError(
            f"Incomplete sweep. Missing: {expected - observed}"
        )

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
        print(
            f"[Analyze] {entry['tracker']} "
            f"buffer={entry['track_buffer']}"
        )

        overall, scenarios, videos = analyze_run(
            entry,
            reference,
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
        OUTPUT / "overall_summary.csv",
        index=False,
    )

    scenarios.to_csv(
        OUTPUT / "scenario_comparison.csv",
        index=False,
    )

    videos.to_csv(
        OUTPUT / "video_comparison.csv",
        index=False,
    )

    deltas = create_delta_summary(dynamic)

    deltas.to_csv(
        OUTPUT / "baseline_delta.csv",
        index=False,
    )

    plot_specs = [
        (
            "initial_id_retention_percent",
            "Initial ID Retention by Track Buffer",
            "Initial ID Retention (%)",
            "01_initial_id_retention.png",
        ),
        (
            "tracking_coverage_percent",
            "Tracking Coverage by Track Buffer",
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

    for metric, title, ylabel, filename in plot_specs:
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
        "08_scenario_retention_heatmap.png",
    )

    scenario_heatmap(
        scenarios,
        "max_target_gap_frames",
        "Scenario Maximum Initial ID Gap (Frames)",
        "09_target_gap_heatmap.png",
    )

    tradeoff_plot(dynamic)

    columns = [
        "tracker",
        "track_buffer",
        "tracking_coverage_percent",
        "initial_id_retention_percent",
        "initial_id_recovery_count",
        "unique_track_count",
        "max_target_gap_frames",
        "avg_tracking_ms",
        "p99_tracking_ms",
    ]

    print("\n" + "=" * 70)
    print("Track Buffer Sweep Analysis")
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

    print("\n" + "=" * 70)
    print("Analysis Completed")
    print(f"Configurations: {len(dynamic)}")
    print(f"PNG Files: {len(list(OUTPUT.glob('*.png')))}")
    print(f"Results: {OUTPUT}")


if __name__ == "__main__":
    main()
