"""Analyze completed Phase 7 replicates and write publication-ready aggregate figures."""
import argparse
import ast
import csv
import json
from pathlib import Path
from statistics import mean, pstdev

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[3]
DEFAULT = ROOT / "results/reid/event_driven"
MODES = ("tracking_only", "every_frame", "periodic_2", "periodic_5", "event_driven", "hybrid")
NAMES = ("Tracking only", "Every-frame", "Periodic-2", "Periodic-5", "Event-driven", "Hybrid")
CASES = ("crossing", "forward_backward", "left_right", "reappearance", "robot_moving", "rotation", "negative")
COLORS = ("#657183", "#244e83", "#835fa5", "#b67732", "#18776d", "#b84458")
EVENTS = ("initialization", "crossing", "association_ambiguity", "track_id_change", "lost_reappearance",
          "event_hold", "periodic_verification")
STATES = {"UNINITIALIZED": 0, "LOST": 1, "RECOVERY_CANDIDATE": 2, "TRACKING": 3}
plt.rcParams.update({"figure.dpi": 150, "axes.spines.top": False, "axes.spines.right": False,
                     "axes.grid": True, "axes.axisbelow": True, "grid.alpha": .18, "font.size": 9})


def read(path):
    with path.open(newline="") as handle:
        return list(csv.DictReader(handle))


def write(path, rows):
    fields = tuple(dict.fromkeys(key for row in rows for key in row))
    with path.open("w", newline="") as handle:
        out = csv.DictWriter(handle, fields)
        out.writeheader()
        out.writerows(rows)


def load(root, repeats):
    outputs, frames = {}, {}
    for mode in MODES:
        outputs[mode], frames[mode] = [], []
        for repeat in range(1, repeats+1):
            folder = root/"benchmark"/f"{mode}_{repeat}"
            marker = json.loads((folder/"complete.json").read_text())
            summary = read(folder/"summary.csv")
            trace = read(folder/"frames.csv")
            if not marker["settings"]["measured"] or int(summary[0]["frames"]) != 3586 or len(trace) != 3586:
                raise ValueError(f"Incomplete benchmark repeat: {folder}")
            for row in trace:
                if row["reid_executed"] == "False" and (row["target_similarity"] or int(row["reid_call_count"])
                                                         or int(row["reid_crop_count"])):
                    raise ValueError(f"Nonexecuted frame has fresh appearance telemetry: {folder}")
                if row["recovery_verified_by_reid"] == "True" and (
                    row["reid_executed"] != "True" or int(row["recovery_confirmation_count"]) != 2
                ):
                    raise ValueError(f"Unexpected recovery confirmation telemetry: {folder}")
            transitions = json.loads((folder/"recoveries.json").read_text())
            for row in summary:
                scoped = [item for item in transitions if row["scenario"] in ("all", item["scenario"])]
                row["exact_unverified_recovery"] = sum(item["exact_status"] == "unverified" for item in scoped)
                row["exact_false_recovery"] = sum(item["exact_status"] == "verified_false" for item in scoped)
                row["continuity_conflict_recovery"] = sum(item["evidence"] == "continuity_conflict" for item in scoped)
                outputs[mode].append(dict(row, policy=mode, repeat=repeat))
            frames[mode].append(trace)
    return outputs, frames


def numbers(rows, field):
    return [float(row[field]) for row in rows if row.get(field) not in ("", None)]


def average(rows, field):
    values = numbers(rows, field)
    return mean(values) if values else np.nan


def series(frames, case):
    return [row for row in frames if row["scenario"] == case]


def phase6_parity(root, fresh):
    records = []
    comparisons = (("target_state", "target_state"), ("track_id", "target_track_id"),
                   ("bbox", "target_bbox"), ("event", "tracker_event"))
    for case in CASES:
        old = read(root/"phase6_reproduction"/"clips"/case/"frames.csv")
        paired = zip(old, series(fresh, case), strict=True)
        counts = dict.fromkeys((key + "_mismatches" for key, _ in comparisons), 0)
        for baseline, replay in paired:
            if baseline["frame_index"] != replay["frame_index"]:
                raise ValueError(f"Phase 6 alignment failed: {case}")
            for left, right in comparisons:
                a, b = baseline[left], replay[right]
                if left == "bbox":
                    a, b = (ast.literal_eval(v) if v else None for v in (a, b))
                counts[left + "_mismatches"] += a != b
        records.append(dict(scenario=case, frames=len(old), **counts))
    write(root/"phase6_parity.csv", records)


def selection(results):
    baseline = results["every_frame"]
    eligible = [mode for mode in ("event_driven", "hybrid") if
                results[mode]["wrong_mean"] <= baseline["wrong_mean"] and
                results[mode]["false_recovery_mean"] <= baseline["false_recovery_mean"] and
                results[mode]["correct_mean"] >= baseline["correct_mean"] and
                results[mode]["verified_recovery_mean"] >= baseline["verified_recovery_mean"]]
    def efficiency(mode):
        row = results[mode]
        return (row["wrong_mean"], row["false_recovery_mean"], row["unverified_recovery_mean"],
                row["reid_calls_mean"], row["reid_crops_mean"], row["total_mean_ms_mean"],
                row["total_p95_ms_mean"], row["total_p99_ms_mean"], -row["effective_fps_mean"],
                row["rss_bytes_mean_mean"], row["gpu_allocated_bytes_mean_mean"])

    best = min(eligible, key=efficiency, default=None)
    diagnostic = min(("event_driven", "hybrid"),
                     key=lambda mode: (results[mode]["wrong_mean"], results[mode]["false_recovery_mean"],
                                       -results[mode]["correct_mean"], -results[mode]["verified_recovery_mean"],
                                       efficiency(mode)))
    return best, best or diagnostic, eligible


def chart(root, outputs, frames, comparison):
    figures = root/"figures"
    figures.mkdir(exist_ok=True)
    position = np.arange(len(MODES))
    global_rows = {mode: [r for r in rows if r["scenario"] == "all"] for mode, rows in outputs.items()}

    def values(field):
        return [average(global_rows[mode], field) for mode in MODES]

    def save(fig, name):
        fig.tight_layout()
        fig.savefig(figures/(name+".png"), bbox_inches="tight")
        plt.close(fig)

    def bars(field, title, ylabel, stem):
        fig, ax = plt.subplots(figsize=(8, 3.6))
        amounts = values(field)
        rects = ax.bar(position, amounts, color=COLORS)
        ax.bar_label(rects, fmt="%.0f", padding=3)
        ax.set(xticks=position, xticklabels=NAMES, ylabel=ylabel, title=title)
        ax.margins(y=.15)
        save(fig, stem)

    fig, ax = plt.subplots(figsize=(8, 3.6))
    keys = ("correct", "missed", "wrong")
    offset = np.arange(len(keys)) - 1
    for i, (field, name) in enumerate(zip(keys, ("Correct", "Missed", "Wrong (incl. Negative)"))):
        rects = ax.bar(position+offset[i]*.23, values(field), width=.23, label=name,
                       color=("#18776d", "#bc872d", "#b84458")[i])
        ax.bar_label(rects, fmt="%.0f", padding=2, fontsize=7)
    ax.set(xticks=position, xticklabels=NAMES, ylabel="Frames", title="Target tracking on reviewed frames")
    ax.legend()
    ax.margins(y=.18)
    save(fig, "01_accuracy")

    fig, ax = plt.subplots(figsize=(9.5, 4.4))
    cases = CASES[:-1]
    matrix = np.asarray([[100*average([r for r in outputs[mode] if r["scenario"] == case],
                                     "target_correct_rate") for case in cases] for mode in MODES])
    heat = ax.imshow(matrix, vmin=0, vmax=100, cmap="YlGn", aspect="auto")
    for i, row in enumerate(matrix):
        for j, value in enumerate(row):
            ax.text(j, i, f"{value:.0f}%" if np.isfinite(value) else "—", ha="center", va="center",
                    color="white" if value > 70 else "#1e293b")
    ax.set(xticks=range(len(cases)), xticklabels=[case.replace("_", " ") for case in cases],
           yticks=position, yticklabels=NAMES, title="Correct target rate by dynamic scenario")
    ax.grid(False)
    fig.colorbar(heat, ax=ax, label="% of reviewed target-present frames")
    save(fig, "02_scenario_heatmap")

    fig, ax = plt.subplots(figsize=(8, 3.6))
    for i, stat in enumerate(("mean", "p95", "p99")):
        field = "total_"+stat+"_ms"
        deviations = [pstdev(numbers(global_rows[mode], field)) for mode in MODES]
        ax.bar(position+(i-1)*.25, values(field), yerr=deviations, capsize=3, width=.24, label=stat.upper(),
               color=("#244e83", "#18776d", "#b67732")[i])
    ax.set(xticks=position, xticklabels=NAMES, ylabel="Milliseconds",
           title="Pipeline latency with standard deviation across repeats")
    ax.legend()
    save(fig, "03_latency")

    fig, ax = plt.subplots(figsize=(8, 3.6))
    for mode, name, color in zip(MODES, NAMES, COLORS):
        samples = np.sort(np.asarray([float(r["total_latency_ms"]) for repeat in frames[mode] for r in repeat]))
        ax.plot(samples, np.arange(1, len(samples)+1)/len(samples), label=name, color=color)
    ax.set(xlabel="Latency (ms)", ylabel="Cumulative fraction", title="Pipeline latency distribution")
    ax.set_xlim(left=0)
    ax.legend(ncol=2)
    save(fig, "04_latency_cdf")

    bars("reid_calls", "OSNet forward calls per benchmark", "Calls", "05_invocations")
    bars("reid_crops", "OSNet crops processed per benchmark", "Crops", "06_crops")

    fig, ax = plt.subplots(figsize=(9, 4.2))
    trigger_rows = []
    for i, mode in enumerate(("event_driven", "hybrid")):
        counts = []
        for repeat in frames[mode]:
            counts.append([sum(event in row["trigger_reasons"] for row in repeat) for event in EVENTS])
        rects = ax.bar(np.arange(len(EVENTS))+(i-.5)*.37, np.mean(counts, axis=0), width=.35,
                       label=NAMES[MODES.index(mode)], color=COLORS[MODES.index(mode)])
        ax.bar_label(rects, fmt="%.0f", padding=2, fontsize=7)
        trigger_rows.extend(dict(policy=mode, trigger=event, mean_frames=mean(column))
                            for event, column in zip(EVENTS, zip(*counts)))
    ax.set(xticks=range(len(EVENTS)), xticklabels=[item.replace("_", "\n") for item in EVENTS],
           ylabel="Frames per benchmark", title="Trigger counts by reason · multiple reasons per frame")
    ax.legend()
    ax.margins(y=.15)
    save(fig, "07_triggers")
    write(root/"trigger_counts.csv", trigger_rows)

    fig, axes = plt.subplots(len(CASES), 1, figsize=(10, 7), constrained_layout=True)
    for case, ax in zip(CASES, axes):
        for i, mode in enumerate(MODES):
            trace = series(frames[mode][0], case)
            ax.eventplot([float(r["timestamp"]) for r in trace if r["reid_executed"] == "True"],
                         lineoffsets=i, linelengths=.72, linewidths=.55, colors=COLORS[i])
        ax.set(yticks=(1, 4, 5), yticklabels=("Every", "Event", "Hybrid"),
               xlim=(0, max(float(r["timestamp"]) for r in trace)), ylabel=case.replace("_", " "))
        ax.set_ylim(-.6, len(MODES)-.4)
        ax.grid(False)
    axes[-1].set_xlabel("Media timestamp (s)")
    fig.suptitle("Frame-wise Re-ID execution · repeat 1 · rows in policy order")
    fig.savefig(figures/"08_execution_timeline.png", bbox_inches="tight")
    plt.close(fig)

    def trace_plot(case, stem, window=None):
        fig, axes = plt.subplots(2, 1, sharex=True, figsize=(9, 5))
        for mode in ("every_frame", comparison):
            i = MODES.index(mode)
            trace = series(frames[mode][0], case)
            t = [float(r["timestamp"]) for r in trace]
            axes[0].step(t, [STATES[r["target_state"]] for r in trace], where="post", label=NAMES[i],
                         color=COLORS[i], alpha=.8, linewidth=1.15)
            observations = [(stamp, float(r["target_similarity"])) for stamp, r in zip(t, trace)
                            if r["target_similarity"]]
            if observations:
                axes[1].scatter(*zip(*observations), s=5, label=NAMES[i], alpha=.75, color=COLORS[i])
        axes[0].set(yticks=range(4), yticklabels=["Uninitialized", "Lost", "Candidate", "Tracking"],
                    title=case.replace("_", " ").title()+" · repeat 1")
        axes[1].set(xlabel="Media timestamp (s)", ylabel="Fresh appearance similarity", ylim=(-.05, 1.05))
        if window:
            axes[1].set_xlim(*window)
        axes[0].legend(loc="lower right")
        save(fig, stem)

    fig, axes = plt.subplots(len(CASES), 2, figsize=(11, 11))
    for case, (state_ax, score_ax) in zip(CASES, axes):
        for mode in ("every_frame", comparison):
            i = MODES.index(mode)
            trace = series(frames[mode][0], case)
            t = [float(r["timestamp"]) for r in trace]
            state_ax.step(t, [STATES[r["target_state"]] for r in trace], where="post", label=NAMES[i],
                          color=COLORS[i], alpha=.77, linewidth=.9)
            samples = [(stamp, float(record["target_similarity"])) for stamp, record in zip(t, trace)
                       if record["target_similarity"]]
            if samples:
                score_ax.scatter(*zip(*samples), s=4, color=COLORS[i], alpha=.65)
        state_ax.set(ylim=(-.25, 3.25), yticks=(0, 1, 2, 3), yticklabels=("U", "L", "C", "T"),
                     ylabel=case.replace("_", " "))
        score_ax.set(ylim=(-.05, 1.05))
        for ax in (state_ax, score_ax):
            ax.set_xlim(0, t[-1])
    axes[0, 0].set_title("Target state · U / L / C / T")
    axes[0, 1].set_title("Fresh similarity")
    axes[0, 0].legend(loc="lower right", ncol=2, fontsize=7)
    for ax in axes[-1]:
        ax.set_xlabel("Media timestamp (s)")
    fig.suptitle("Target state and fresh appearance observations · repeat 1")
    save(fig, "09_state_similarity")
    for case, stem, key in (("crossing", "10_crossing_detail", "crossings"),
                            ("reappearance", "11_reappearance_detail", "reappearance")):
        folder = root/"benchmark"/"every_frame_1"
        records = [item for item in json.loads((folder/(key+".json")).read_text()) if item["scenario"] == case]
        trace = series(frames["every_frame"][0], case)
        if records:
            first = records[0]
            left = int(first["start"] if key == "crossings" else first["reappearance_earliest"])
            right = int(first["end"] if key == "crossings" else first["reappearance_latest"])
            window = (max(0., float(trace[left]["timestamp"])-.8), float(trace[right]["timestamp"])+1.4)
        else:
            window = None
        trace_plot(case, stem, window)

    fig, ax = plt.subplots(figsize=(7.5, 3.8))
    for mode, color, name in zip(MODES, COLORS, NAMES):
        rows = global_rows[mode]
        ax.scatter(average(rows, "total_mean_ms"), 100*average(rows, "target_correct_rate"),
                   color=color, s=46, label=name)
    ax.set(xlabel="Mean pipeline latency (ms)", ylabel="Correct target rate (%)",
           title="Tracking accuracy and processing latency")
    ax.legend(ncol=2)
    save(fig, "12_tradeoff")

    fig, axes = plt.subplots(1, 3, figsize=(11, 3.5), sharex=True)
    for ax, title, key in zip(axes, ("Process RSS", "CUDA allocated", "CUDA reserved"),
                             ("rss_bytes", "gpu_allocated_bytes", "gpu_reserved_bytes")):
        for i, (tag, suffix) in enumerate((("Mean", "_mean"), ("Peak", "_peak_sampled" if key == "rss_bytes" else "_peak"))):
            ax.bar(position+(i-.5)*.35, np.asarray(values(key+suffix))/2**20, width=.33,
                   color=("#244e83", "#18776d")[i], label=tag)
        ax.set(title=title, ylabel="MiB", xticks=position, xticklabels=("A", "B", "C", "D", "E", "F"))
    axes[-1].legend()
    save(fig, "13_memory")

    fig, axes = plt.subplots(3, 2, figsize=(9, 8))
    sweep = read(root/"sweep.csv")
    for ax, field in zip(axes.flat, ("overlap_iou", "center_proximity", "hold_s", "verify_s", "cost_margin", "cost_headroom")):
        call_axis = ax.twinx()
        call_axis.grid(False)
        for mode in ("event_driven", "hybrid"):
            i = MODES.index(mode)
            rows = [r for r in sweep if r["mode"] == mode and r["parameter"] == field]
            x = numbers(rows, "value")
            ax.plot(x, numbers(rows, "correct"), marker="o", color=COLORS[i], label=NAMES[i])
            call_axis.plot(x, numbers(rows, "reid_calls"), linestyle="--", marker=".", color=COLORS[i])
        ax.set(xlabel=field.replace("_", " "), ylabel="Correct frames")
        call_axis.set_ylabel("Re-ID requests")
    axes[0, 0].legend()
    fig.suptitle("Single-parameter replay sweep · solid accuracy, dashed requests")
    save(fig, "14_hyperparameters")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, default=DEFAULT)
    parser.add_argument("--repeat", type=int, default=3)
    args = parser.parse_args()
    root = args.output
    rows, frames = load(root, args.repeat)
    phase6_parity(root, frames["every_frame"][0])
    per_repeat = [row for mode in MODES for row in rows[mode]]
    write(root/"per_repeat.csv", per_repeat)
    comparisons = []
    for mode, values in rows.items():
        for scenario in ("all", "dynamic", *CASES):
            if scenario == "dynamic":
                parts = []
                for repeat in frames[mode]:
                    dynamic = [row for row in repeat if row["scenario"] != "negative"]
                    samples = numbers(dynamic, "total_latency_ms")
                    parts.append(dict(frames=len(samples), total_mean_ms=mean(samples), total_p95_ms=np.percentile(samples, 95),
                                      total_p99_ms=np.percentile(samples, 99), effective_fps=1000*len(samples)/sum(samples),
                                      reid_mean_ms=mean(numbers(dynamic, "reid_latency_ms"))))
            else:
                parts = [row for row in values if row["scenario"] == scenario]
            summary = dict(policy=mode, scenario=scenario, repeats=len(parts))
            for field in parts[0]:
                if field in {"scenario", "policy", "repeat"}:
                    continue
                clean = numbers(parts, field)
                if clean:
                    summary[field+"_mean"] = mean(clean)
                    summary[field+"_sd"] = pstdev(clean)
            comparisons.append(summary)
    totals = {row["policy"]: row for row in comparisons if row["scenario"] == "all"}
    for row in comparisons:
        baseline = next(item for item in comparisons if item["policy"] == "every_frame" and item["scenario"] == row["scenario"])
        for field in ("reid_calls", "reid_crops", "total_mean_ms", "total_p95_ms", "total_p99_ms", "effective_fps"):
            key = field+"_mean"
            if row.get(key) is not None and baseline.get(key):
                row[field+"_improvement_pct"] = 100*(row[key]/baseline[key]-1)*(1 if field=="effective_fps" else -1)
    write(root/"comparison.csv", comparisons)
    selected, leading, equal_accuracy = selection(totals)
    chart(root, rows, frames, selected or leading)
    production = selected or "every_frame"
    config = yaml.safe_load((ROOT/"person_following/config.yaml").read_text())
    if selected:
        config["reid_execution"] = json.loads((root/"policies.json").read_text())[selected]
    (root/"final_config.yaml").write_text(yaml.safe_dump(config, sort_keys=False))
    result = dict(production_policy=production, best_event_candidate=leading, accuracy_eligible=equal_accuracy,
                  selection_basis="baseline accuracy and recovery floors, followed by unverified recovery and efficiency",
                  mean_latency_goal_pct=20, goal_achieved=bool(selected and totals[selected]["total_mean_ms_improvement_pct"] >= 20),
                  baseline=totals["every_frame"], candidate=totals[selected or leading], exploratory=True)
    (root/"selection.json").write_text(json.dumps(result, indent=2)+"\n")
    for mode, row in totals.items():
        print(mode, row["correct_mean"], row["wrong_mean"], row["verified_recovery_mean"],
              row["reid_calls_mean"], round(row["total_mean_ms_mean"], 3),
              round(row["total_mean_ms_improvement_pct"], 2), flush=True)
    print("Selected", production, "leading event candidate", leading, flush=True)


if __name__ == "__main__":
    main()
