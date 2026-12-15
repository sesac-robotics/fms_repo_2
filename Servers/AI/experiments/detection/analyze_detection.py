
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import seaborn as sns


# ==========================================
# Configuration
# ==========================================

parser = argparse.ArgumentParser(description="Analyze detection experiments")
parser.add_argument("--model", default="yolo26n")
parser.add_argument("--sizes", nargs="+", type=int)
parser.add_argument("--mode", choices=["actual", "replay"], default=None,
                    help="actual: one run per threshold; replay: filter min-conf run")
parser.add_argument("--thresholds", nargs="+", type=float,
                    default=[0.05, 0.10, 0.15, 0.20, 0.25, 0.50])
parser.add_argument("--base-conf", type=float, default=0.25)
parser.add_argument("--root", type=Path, default=Path("results/detection"))
parser.add_argument("--exclude-run", action="append", default=[])
args = parser.parse_args()

ROOT = args.root
MODEL = args.model
DEFAULT_SIZES = {"yolo26n": [640, 480, 320],
                 "deimv2-femto": [640, 480, 416, 320],
                 "deimv2-pico": [640]}
SIZES = args.sizes or DEFAULT_SIZES.get(MODEL)
if not SIZES or len(set(SIZES)) != len(SIZES) or any(s <= 0 for s in SIZES):
    parser.error("Provide unique positive input sizes using --sizes")
THRESHOLDS = sorted(set(args.thresholds))
BASE_CONF = args.base_conf
MIN_CONF = min(THRESHOLDS)
MODE = args.mode or ("replay" if MODEL == "yolo26n" else "actual")
if not 0 <= MIN_CONF <= max(THRESHOLDS) <= 1 or not 0 <= BASE_CONF <= 1:
    parser.error("Confidence thresholds must be between 0 and 1")
OUTPUT = ROOT / "analysis" / MODEL
EXCLUDED = set(args.exclude_run) | {
    "deimv2-femto_imgsz416_conf0.25_20261125_042745",
    "deimv2-femto_imgsz416_conf0.05_20261125_043145",
}
RUNS = {}
sns.set_theme(style="whitegrid")
COLORS = {640: "#3979BC", 480: "#E09A45", 320: "#279B82", 416: "#9264B5"}
for size, color in zip(SIZES, sns.color_palette("husl", len(SIZES))):
    COLORS.setdefault(size, color)


# ==========================================
# Load experiment results
# ==========================================

def load_run(size, conf):

    candidates = []

    for path in ROOT.glob(f"{MODEL}_imgsz{size}_conf*"):

        if path.name in EXCLUDED:
            continue

        config_path = path / "config.json"

        if not config_path.exists():
            continue

        config = json.loads(config_path.read_text())

        if not np.isclose(float(config["conf"]), conf):
            continue

        total = config.get("total_videos")
        if not total or config.get("completed_videos") != total or config.get("failed_videos", 0):
            continue

        if (path / "frame_results.csv").exists():
            candidates.append(path)

    if not candidates:
        raise FileNotFoundError(
            f"No completed run: size={size}, conf={conf}"
        )

    # Select the latest completed run
    path = max(candidates, key=lambda p: p.name.rsplit("_", 2)[-2:])
    RUNS[(size, conf)] = path.name

    print(f"Loading: {path.name}")

    df = pd.read_csv(path / "frame_results.csv")

    required = {"video", "frame_index", "category", "max_confidence", "inference_ms", "processing_ms"}
    if missing := required - set(df.columns):
        raise ValueError(f"{path}: missing columns {sorted(missing)}")
    if df.empty or df.duplicated(["video", "frame_index"]).any():
        raise ValueError(f"{path}: empty CSV or duplicate frame keys")
    if df["video"].nunique() != json.loads((path / "config.json").read_text())["total_videos"]:
        raise ValueError(f"{path}: CSV video count mismatch")
    parts = df["video"].str.split("/")

    df["direction"] = parts.str[1]

    df["distance"] = pd.to_numeric(
        df["video"].str.extract(
            r"/(\d+)cm/"
        )[0],
        errors="coerce",
    )

    df["scenario"] = parts.str[1]

    df["max_confidence"] = pd.to_numeric(
        df["max_confidence"],
        errors="coerce",
    )

    return df


# ==========================================
# Metrics
# ==========================================

def detection_rate(df):

    if df.empty:
        return np.nan

    return df["detected"].mean() * 100


def longest_miss(series):

    misses = 0
    maximum = 0

    for detected in series:

        if detected:
            misses = 0
        else:
            misses += 1

        maximum = max(maximum, misses)

    return maximum


def evaluate(df, size, threshold, actual=False):

    df = df.copy()

    df["detected"] = (
        df["max_confidence"].notna()
        & (df["max_confidence"] >= threshold)
    )

    if actual and "num_persons" in df:
        counts = pd.to_numeric(df["num_persons"], errors="raise")
        if counts.isna().any() or (counts < 0).any():
            raise ValueError("Invalid num_persons values")
        df["detected"] = counts > 0

    static = df[df["category"] == "static"]
    dynamic = df[df["category"] == "dynamic"]
    negative = df[df["category"] == "negative"]

    near = static[static["distance"] <= 100]
    mid = static[static["distance"] >= 150]

    # Calculate separately for each video.
    # Do not connect misses across video boundaries.
    misses = (
        static.sort_values("frame_index")
        .groupby("video")["detected"]
        .apply(longest_miss)
    )

    return {
        "imgsz": size,
        "confidence": threshold,

        "static_rate": detection_rate(static),
        "near_rate": detection_rate(near),
        "mid_rate": detection_rate(mid),
        "dynamic_rate": detection_rate(dynamic),

        "false_positive_rate": detection_rate(negative),

        "max_static_misses": (
            int(misses.max()) if len(misses) else np.nan
        ),

        "static_frames": len(static),
        "dynamic_frames": len(dynamic),
        "negative_frames": len(negative),
    }, df


def save_figure(name):

    plt.tight_layout()

    plt.savefig(
        OUTPUT / f"{name}.png",
        dpi=300,
        bbox_inches="tight",
    )

    plt.close()


# ==========================================
# Load baseline and confidence sweep
# ==========================================

baseline_rows = []
sweep_rows = []
video_rows = []

baseline_data = []
reference_keys = None
columns = ["video", "frame_index"]

def frame_keys(df):
    return set(df[columns].itertuples(index=False, name=None))

def add_timing(summary, raw):
    summary["inference_ms"] = raw["inference_ms"].mean()
    summary["processing_ms"] = raw["processing_ms"].mean()
    summary["p95_processing_ms"] = raw["processing_ms"].quantile(0.95)
    summary["processing_fps"] = 1000 / summary["processing_ms"]


for size in SIZES:

    raw = load_run(size, BASE_CONF)

    summary, baseline = evaluate(raw, size, BASE_CONF, actual=(MODE == "actual"))
    add_timing(summary, raw)
    baseline_rows.append(summary)
    baseline["imgsz"] = size
    baseline_data.append(baseline)

    baseline_keys = frame_keys(raw)
    if reference_keys is None:
        reference_keys = baseline_keys
    elif reference_keys != baseline_keys:
        raise ValueError(f"Frame mismatch across input sizes: imgsz={size}")

    low_conf = load_run(size, MIN_CONF) if MODE == "replay" else None
    if low_conf is not None and frame_keys(low_conf) != baseline_keys:
        raise ValueError(f"Frame mismatch: imgsz={size}, conf={MIN_CONF}")

    for threshold in THRESHOLDS:
        if MODE == "actual":
            source = raw if np.isclose(threshold, BASE_CONF) else load_run(size, threshold)
        else:
            source = low_conf
        if frame_keys(source) != baseline_keys:
            raise ValueError(f"Frame mismatch: imgsz={size}, conf={threshold}")

        result, evaluated = evaluate(source, size, threshold, actual=(MODE == "actual"))
        source_conf = threshold if MODE == "actual" else MIN_CONF
        if MODE == "actual":
            add_timing(result, source)
        result["source_confidence"] = source_conf
        result["source_run"] = RUNS[(size, BASE_CONF if MODE == "actual" and np.isclose(threshold, BASE_CONF) else source_conf)]
        result["analysis_mode"] = MODE

        sweep_rows.append(result)

        for video, group in evaluated.groupby("video"):

            group = group.sort_values("frame_index")
            category = group["category"].iloc[0]

            video_rows.append({
                "imgsz": size,
                "confidence": threshold,
                "video": video,
                "category": category,
                "direction": group["direction"].iloc[0],
                "distance": group["distance"].iloc[0],
                "scenario": group["scenario"].iloc[0],
                "total_frames": len(group),
                "detected_frames": int(group["detected"].sum()),
                "detection_rate": detection_rate(group),
                "max_consecutive_misses": (
                    longest_miss(group["detected"])
                    if category == "static"
                    else np.nan
                ),
            })

        if MODE == "replay" and np.isclose(threshold, BASE_CONF):

            reconstructed = evaluated.set_index(columns)
            original = baseline.set_index(columns)

            changed = (
                original["detected"]
                != reconstructed["detected"].reindex(original.index)
            ).sum()

            print(
                f"Size {size}: reconstructed 0.25 "
                f"differs on {changed} frames"
            )


OUTPUT.mkdir(parents=True, exist_ok=True)
(OUTPUT / "analysis_manifest.json").write_text(json.dumps({
    "model": MODEL, "mode": MODE, "sizes": SIZES, "thresholds": THRESHOLDS,
    "base_conf": BASE_CONF, "excluded_runs": sorted(EXCLUDED),
    "selected_runs": [{"imgsz": size, "confidence": conf, "directory": path}
                      for (size, conf), path in sorted(RUNS.items())],
}, indent=2), encoding="utf-8")

baseline_df = pd.DataFrame(baseline_rows)
sweep_df = pd.DataFrame(sweep_rows)
video_df = pd.DataFrame(video_rows)

frames = pd.concat(baseline_data, ignore_index=True)

static = frames[frames["category"] == "static"]
dynamic = frames[frames["category"] == "dynamic"]


# ==========================================
# Save CSV tables
# ==========================================

baseline_df.to_csv(
    OUTPUT / "baseline_summary.csv",
    index=False,
    float_format="%.4f",
)

sweep_df.to_csv(
    OUTPUT / "confidence_summary.csv",
    index=False,
    float_format="%.4f",
)

video_df.to_csv(
    OUTPUT / "per_video_comparison.csv",
    index=False,
    float_format="%.4f",
)

distance_table = (
    static.groupby(["distance", "imgsz"])["detected"]
    .mean()
    .mul(100)
    .unstack()
    .reindex(columns=SIZES)
)

distance_table.to_csv(
    OUTPUT / "distance_comparison.csv",
    float_format="%.2f",
)

direction_table = (
    static.groupby(
        ["distance", "direction", "imgsz"]
    )["detected"]
    .mean()
    .mul(100)
    .unstack()
    .reindex(columns=SIZES)
)

direction_table.to_csv(
    OUTPUT / "direction_comparison.csv",
    float_format="%.2f",
)

dynamic_table = (
    dynamic.groupby(["scenario", "imgsz"])["detected"]
    .mean()
    .mul(100)
    .unstack()
    .reindex(columns=SIZES)
)

dynamic_table.to_csv(
    OUTPUT / "dynamic_comparison.csv",
    float_format="%.2f",
)


# ==========================================
# Figure 1. Overall detection performance
# ==========================================

metrics = {
    "static_rate": "Static",
    "near_rate": "Near-range",
    "mid_rate": "Mid-range",
    "dynamic_rate": "Dynamic",
}

overall = baseline_df.set_index("imgsz")[
    list(metrics)
].rename(columns=metrics).T

ax = overall.plot(
    kind="bar",
    figsize=(10, 5),
    color=[COLORS[s] for s in SIZES],
    rot=0,
    width=0.75,
)

for container in ax.containers:
    ax.bar_label(container, fmt="%.1f", fontsize=8)

ax.set_title(f"{MODEL} - Overall Detection Performance (conf={BASE_CONF:g})")
ax.set_ylabel("Detection Rate (%)")
ax.set_ylim(0, 110)
ax.legend(title="Input Size")

save_figure("01_overall_detection")


# ==========================================
# Figure 2. Distance vs detection rate
# ==========================================

plt.figure(figsize=(9, 5))

for size in SIZES:

    plt.plot(
        distance_table.index,
        distance_table[size],
        marker="o",
        linewidth=2,
        color=COLORS[size],
        label=str(size),
    )

plt.title("Distance vs Detection Rate")
plt.xlabel("Distance (cm)")
plt.ylabel("Detection Rate (%)")
plt.xticks([50, 100, 150, 200, 250, 300])
plt.ylim(0, 105)
plt.legend(title="Input Size")

save_figure("02_distance_comparison")


# ==========================================
# Figure 3. Direction heatmap
# ==========================================

fig, axes = plt.subplots(
    1, len(SIZES), figsize=(max(5, 4.5 * len(SIZES)), 5), squeeze=False
)

for ax, size in zip(axes.ravel(), SIZES):

    table = (
        static[static["imgsz"] == size]
        .groupby(
            ["distance", "direction"]
        )["detected"]
        .mean()
        .mul(100)
        .unstack()
        .reindex(columns=["front", "side", "back"])
    )

    sns.heatmap(
        table,
        annot=True,
        fmt=".1f",
        cmap="RdYlGn",
        vmin=0,
        vmax=100,
        linewidths=0.5,
        cbar=(size == SIZES[-1]),
        ax=ax,
    )

    ax.set_title(f"Input Size: {size}")
    ax.set_xlabel("Direction")
    ax.set_ylabel("Distance (cm)")

fig.suptitle("Distance and Direction Detection Rate (%)")

save_figure("03_direction_heatmap")


# ==========================================
# Figure 4. Dynamic detection comparison
# ==========================================

ax = dynamic_table.plot(
    kind="bar",
    figsize=(12, 6),
    color=[COLORS[s] for s in SIZES],
    rot=20,
)

for container in ax.containers:
    ax.bar_label(container, fmt="%.1f", fontsize=7)

ax.set_title("Dynamic Scenario Detection Rate")
ax.set_ylabel("Detection Rate (%)")
ax.set_xlabel("Scenario")
ax.set_ylim(0, 110)
ax.legend(title="Input Size")

save_figure("04_dynamic_comparison")


# ==========================================
# Figure 5-8. Confidence threshold sweep
# ==========================================

confidence_metrics = [
    ("static_rate", "Static Detection Rate", "05"),
    ("near_rate", "Near-range Detection Rate", "06"),
    ("dynamic_rate", "Dynamic Detection Rate", "07"),
    ("false_positive_rate", "False Positive Frame Rate", "08"),
]

for metric, title, number in confidence_metrics:

    plt.figure(figsize=(9, 5))

    for size in SIZES:

        data = sweep_df[
            sweep_df["imgsz"] == size
        ].sort_values("confidence")

        plt.plot(
            data["confidence"],
            data[metric],
            marker="o",
            linewidth=2,
            color=COLORS[size],
            label=str(size),
        )

    plt.title(f"Confidence vs {title}")
    plt.xlabel("Confidence Threshold")
    plt.ylabel(f"{title} (%)")
    plt.xticks(THRESHOLDS)

    if metric != "false_positive_rate":
        plt.ylim(0, 105)
    else:
        upper = sweep_df[metric].max()
        plt.ylim(0, max(1, min(105, upper * 1.15)))

    plt.legend(title="Input Size")

    save_figure(f"{number}_confidence_{metric}")


# ==========================================
# Figure 9. Inference and processing speed
# ==========================================

fig, axes = plt.subplots(1, 2, figsize=(11, 5))

for ax, metric, title, ylabel in [
    (
        axes[0],
        "inference_ms",
        "Average Inference Time",
        "Time (ms)",
    ),
    (
        axes[1],
        "processing_fps",
        "Processing FPS",
        "FPS",
    ),
]:

    bars = ax.bar(
        baseline_df["imgsz"].astype(str),
        baseline_df[metric],
        color=[COLORS[s] for s in SIZES],
    )

    ax.bar_label(bars, fmt="%.2f")
    ax.set_title(title)
    ax.set_xlabel("Input Size")
    ax.set_ylabel(ylabel)
    ax.set_ylim(0, baseline_df[metric].max() * 1.2)

save_figure("09_inference_speed")


# ==========================================
# Figure 10. Consecutive detection misses
# ==========================================

plt.figure(figsize=(9, 5))

for size in SIZES:

    data = sweep_df[
        sweep_df["imgsz"] == size
    ].sort_values("confidence")

    plt.plot(
        data["confidence"],
        data["max_static_misses"],
        marker="o",
        linewidth=2,
        color=COLORS[size],
        label=str(size),
    )

plt.title("Maximum Consecutive Detection Misses")
plt.xlabel("Confidence Threshold")
plt.ylabel("Consecutive Missed Frames")
plt.xticks(THRESHOLDS)
plt.ylim(bottom=0)
plt.legend(title="Input Size")

save_figure("10_consecutive_misses")


# ==========================================
# Figures 11-12. Resolution-confidence heatmaps
# ==========================================
for metric, name, title, cmap in [
    ("near_rate", "11_resolution_confidence_near_rate", "Near-range Detection Rate (%)", "RdYlGn"),
    ("false_positive_rate", "12_resolution_confidence_false_positive_rate", "False Positive Frame Rate (%)", "RdYlGn_r"),
]:
    table = sweep_df.pivot(index="confidence", columns="imgsz", values=metric).reindex(index=THRESHOLDS, columns=SIZES)
    plt.figure(figsize=(max(7, len(SIZES) * 1.6), 5))
    ax = sns.heatmap(table, annot=True, fmt=".2f", cmap=cmap, vmin=0, vmax=100, linewidths=0.5)
    ax.set_title(f"{MODEL} - {title}")
    ax.set_xlabel("Input Size")
    ax.set_ylabel("Confidence Threshold")
    ax.set_yticklabels([f"{t:.2f}" for t in THRESHOLDS], rotation=0)
    save_figure(name)


# ==========================================
# Print results
# ==========================================

print("\n========== Baseline Comparison ==========")
print(baseline_df.round(3).to_string(index=False))

print("\n========== Confidence Comparison ==========")
print(sweep_df.round(3).to_string(index=False))

print("\nAnalysis completed")
print(f"Output: {OUTPUT}")
