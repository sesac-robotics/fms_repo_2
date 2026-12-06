"""Sample read-only FastAPI telemetry and graph only observed data. No image or Re-ID feature writes."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path
from time import monotonic, sleep
from urllib.error import URLError
from urllib.request import urlopen

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

TIMINGS = ("detection_ms", "tracking_ms", "reid_ms", "timestamp_matching_ms",
           "lidar_projection_ms", "point_association_ms", "processing_latency_ms",
           "sensor_pipeline_latency_ms")
RATES = ("effective_fps", "camera_input_fps", "lidar_frequency_hz")
FIELDS = ("frame_index", "target_visible", "distance_valid", "sensor_sync_valid", "sync_difference_ms",
          "fusion_reason", *RATES, *TIMINGS)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--latest-url", required=True, help="Local /api/sessions/<id>/latest endpoint")
    parser.add_argument("--seconds", type=float, default=30.)
    parser.add_argument("--output", type=Path, default=Path("results/sensor_fusion/live"))
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error("--seconds must be positive")
    deadline, rows, last_idx = monotonic()+args.seconds, [], None
    while monotonic() < deadline:
        try:
            with urlopen(args.latest_url, timeout=1) as response:
                snapshot = json.load(response)
        except URLError:
            sleep(.05)
            continue
        data = snapshot.get("telemetry") or {}
        if data.get("source_mode") == "mjpeg_lidar" and not data.get("stale") and snapshot["playing"]:
            idx = data["frame_index"]
            if idx != last_idx:
                values = dict(data["timing"], **data, effective_fps=snapshot["display_fps"])
                rows.append({key:values.get(key) for key in FIELDS})
                last_idx = idx
        sleep(.01)
    args.output.mkdir(parents=True, exist_ok=True)
    with (args.output/"telemetry_metrics.csv").open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(rows)
    visible = [row for row in rows if row["target_visible"]]
    valid = [row for row in visible if row["distance_valid"]]
    matched = [row["sync_difference_ms"] for row in rows if row["sensor_sync_valid"]]
    summary = dict(observed_frames=len(rows), visible_frames=len(visible), valid_distance=len(valid),
                   distance_valid_coverage=len(valid)/len(visible) if visible else None,
                   sync_pair_count=len(matched),
                   failures=Counter(row["fusion_reason"] for row in rows if row["fusion_reason"]))
    for metric in (*TIMINGS, *RATES):
        values = [row[metric] for row in rows if row[metric] is not None]
        if values:
            summary[metric] = dict(n=len(values), mean=float(np.mean(values)), p99=float(np.percentile(values,99)))
    (args.output/"summary.json").write_text(json.dumps(summary, indent=2)+"\n")
    if matched:
        fig, ax = plt.subplots(layout="constrained")
        ax.hist(matched, bins="auto", color="#087e79")
        ax.set(xlabel="Camera capture minus scan midpoint (ms)", ylabel="Frame count",
               title="Observed mate1 Camera–LiDAR sync difference")
        fig.savefig(args.output/"sync_difference.png", dpi=150)
        plt.close(fig)
    stage = TIMINGS[3:6]
    if matched:
        fig, ax = plt.subplots(layout="constrained")
        ax.boxplot([[row[k] for row in rows if row["sensor_sync_valid"] and row[k] is not None] for k in stage],
                   tick_labels=["Match incl. wait","Projection","Association"])
        ax.set(ylabel="Time (ms)", title="Observed mate1 fusion latency")
        fig.savefig(args.output/"fusion_latency.png", dpi=150)
        plt.close(fig)
    if not rows:
        raise SystemExit("No live fusion telemetry was sampled")


if __name__ == "__main__":
    main()
