"""Render and verify artifacts from a completed offline run."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
import cv2
from jsonschema import Draft202012Validator

ROOT = Path(__file__).resolve().parents[2]
COLORS = {"UNINITIALIZED": "#a1a9b9", "TRACKING": "#007968", "LOST": "#bb3e42",
          "RECOVERY_CANDIDATE": "#d08400"}


def csv_rows(path):
    with path.open(newline="", encoding="utf-8-sig") as stream:
        return list(csv.DictReader(stream))


def save(fig, folder, name):
    fig.savefig(folder / (name + ".png"), dpi=150, bbox_inches="tight", facecolor="white")
    plt.close(fig)


def plot_distance(run, folder):
    summary = [row for row in csv_rows(run / "distance_summary.csv") if row["direction"] == "all"]
    names = [row["method"].title() for row in summary]
    fig, (mae, coverage) = plt.subplots(1, 2, figsize=(8, 3.1), layout="constrained")
    mae.bar(names, [float(row["common_support_mae_m"]) for row in summary], color="#007968")
    mae.set(title=f'MAE on {summary[0]["common_support_n"]} common frames', ylabel="Meters")
    coverage.bar(names, [100 * float(row["coverage"]) for row in summary], color="#476ea0")
    coverage.set(title="Coverage across all static frames", ylabel="Percent", ylim=(0, 100))
    save(fig, folder, "distance_methods")
    by_clip = csv_rows(run / "distance_by_clip.csv")
    method = json.loads((run / "distance_profile.json").read_text())["method"]
    fig, (mae, coverage) = plt.subplots(1, 2, figsize=(9, 3.6), layout="constrained")
    for direction in ("front", "side", "back"):
        rows = [r for r in by_clip if r["method"] == method and r["direction"] == direction]
        distances = [float(r["distance_m"]) for r in rows]
        mae.plot(distances, [float(r["mae_m"]) if r["mae_m"] else float("nan") for r in rows],
                 marker="o", label=direction.title())
        coverage.plot(distances, [100 * float(r["coverage"]) for r in rows], marker="o")
    mae.set(title=f"{method.title()} MAE by held-out distance", xlabel="Recorded distance (m)", ylabel="Meters")
    mae.legend(frameon=False)
    coverage.set(title="Eligible estimates", xlabel="Recorded distance (m)", ylabel="Percent", ylim=(-5, 105))
    save(fig, folder, "distance_by_distance")


def plot_sequences(clips, loss, folder):
    fig, ax = plt.subplots(figsize=(10, 4.4), layout="constrained")
    for y, (scenario, rows) in enumerate(clips.items()):
        begin = 0
        for end in range(1, len(rows) + 1):
            state = rows[begin]["target_state"]
            if end == len(rows) or rows[end]["target_state"] != state:
                ax.broken_barh([(begin, end - begin)], (y - .35, .7), facecolors=COLORS[state])
                begin = end
    ax.set(yticks=list(range(len(clips))), yticklabels=[key.replace("_", " ").title() for key in clips],
           xlabel="Source frame index", title="Target state across the seven source videos")
    ax.invert_yaxis()
    ax.legend(handles=[Patch(color=color, label=name.replace("_", " ").title()) for name, color in COLORS.items()],
              loc="upper center", bbox_to_anchor=(.5, -.18), ncol=4, frameon=False)
    save(fig, folder, "timeline")
    rows = clips["robot_moving"]
    fig, (position, velocity) = plt.subplots(2, 1, figsize=(9, 5), sharex=True, layout="constrained")
    x = [r["frame_index"] for r in rows]
    position.plot(x, [r["normalized_center_error"] for r in rows], color="#007968", label="Normalized center error")
    position.axhline(0, color="#9da8af", linewidth=.8)
    for axis, color in (("horizontal", "#476ea0"), ("vertical", "#bb3e42")):
        y = [r["image_velocity"][axis + "_px_s"] if r["image_velocity"] else None for r in rows]
        velocity.plot(x, y, color=color, label=axis.title())
    position.set(ylabel="Normalized", title="Robot Moving: camera-relative target observations")
    velocity.set(xlabel="Source frame index", ylabel="Pixels / second")
    position.legend(frameon=False)
    velocity.legend(frameon=False)
    save(fig, folder, "position")
    buckets = Counter((row["lost_direction"], row["reason"]) for row in loss)
    fig, ax = plt.subplots(figsize=(6, 3.2), layout="constrained")
    items = sorted(buckets.items())
    counts = [n for _, n in items]
    bars = ax.barh([" / ".join(key).replace("_", " ").title() for key, _ in items],
                   counts, color="#476ea0")
    ax.bar_label(bars, padding=4)
    ax.set(title="Estimated direction and reason at loss", xlabel="Predicted loss events",
           xlim=(0, max(counts, default=1) * 1.25))
    save(fig, folder, "loss_breakdown")


def plot_latency(rows, folder):
    stages = ["detection", "reid", "tracking", "target_information", "end_to_end"]
    total = rows[0]
    fig, ax = plt.subplots(figsize=(8.5, 3.7), layout="constrained")
    for offset, (key, color) in enumerate((("mean", "#007968"), ("p95", "#476ea0"), ("p99", "#bb3e42"))):
        ax.bar([i + (offset - 1) * .24 for i in range(len(stages))],
               [float(total[f"{stage}_{key}_ms"]) for stage in stages], width=.23, label=key.upper(), color=color)
    ax.set(xticks=list(range(len(stages))), xticklabels=[stage.replace("_", " ").title() for stage in stages],
           ylabel="Milliseconds / frame", title=f'Real inference on {total["frames"]} decoded frames')
    ax.legend(frameon=False)
    save(fig, folder, "latency")


def verify(run, summary):
    schema = json.loads((ROOT / "person_following/target_information.schema.json").read_text())
    Draft202012Validator.check_schema(schema)
    validator = Draft202012Validator(schema)
    clips = {}
    verified = {}
    for entry in summary[1:]:
        name = entry["scenario"]
        directory = run / "clips" / name
        rows = [json.loads(line) for line in (directory / "targets.jsonl").read_text().splitlines()]
        table = csv_rows(directory / "frames.csv")
        expected = int(entry["frames"])
        assert len(rows) == len(table) == expected, name
        for index, (row, record) in enumerate(zip(rows, table)):
            validator.validate(row)
            assert index == row["frame_index"] == int(record["frame_index"]), name
            if not row["target_visible"]:
                assert all(row[key] is None for key in ("bbox", "center_x", "center_y", "bearing_deg", "distance_m"))
        video = cv2.VideoCapture(str(directory / "tracked.mp4"))
        if not video.isOpened():
            raise OSError("Unable to decode " + name)
        try:
            decoded = 0
            while video.grab():
                decoded += 1
        finally:
            video.release()
        assert decoded == expected, name
        clips[name] = rows
        verified[name] = {"schema_records": len(rows), "csv_records": len(table), "video_frames": decoded}
    assert sum(len(rows) for rows in clips.values()) == int(summary[0]["frames"])
    (run / "artifact_verification.json").write_text(json.dumps(verified, indent=2) + "\n")
    return clips


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    run = parser.parse_args().run
    manifest = json.loads((run / "manifest.json").read_text())
    if manifest["state"] != "complete":
        parser.error("select a completed run")
    summary = csv_rows(run / "integrated_summary.csv")
    clips = verify(run, summary)
    folder = run / "figures"
    folder.mkdir(exist_ok=True)
    plot_distance(run, folder)
    plot_sequences(clips, csv_rows(run / "loss_events.csv"), folder)
    plot_latency(summary, folder)
    print(f"Verified {sum(len(rows) for rows in clips.values())} records and rendered six figures")


if __name__ == "__main__":
    main()
