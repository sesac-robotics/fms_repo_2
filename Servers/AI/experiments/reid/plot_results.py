"""Generate figures only from measured benchmark and verified evaluation tables."""
import json

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

from common import DATA, RESULTS

COLORS = ("#287a63", "#263f70", "#b96138", "#965073", "#768931", "#6d5863")


def save(fig, output, name):
    output.mkdir(parents=True, exist_ok=True)
    fig.tight_layout()
    fig.savefig(output / f"{name}.png", dpi=160, bbox_inches="tight")
    plt.close(fig)


def benchmark_plots(results=RESULTS):
    output = results / "analysis"
    file = results / "benchmark/resource_benchmark.csv"
    if not file.exists():
        return
    frame = pd.read_csv(file)
    single = frame[frame.batch_size == 1]
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.7), sharey=True)
    for axis, column, divisor, title in zip(axes, ["parameters", "weight_bytes"], [1e6, 1024**2],
                                            ["Architecture parameters (millions)", "Official checkpoint size (MiB)"]):
        axis.barh(single.model, single[column]/divisor, color="#287a63")
        axis.set_title(title)
        axis.grid(axis="x", alpha=.2)
    save(fig, output, "parameters_model_size")
    fig, axes = plt.subplots(1, 2, figsize=(11, 5), sharex=True)
    for (model, group), color in zip(frame.groupby("model"), COLORS):
        for axis, metric, label in zip(axes, ["mean_ms", "p99_ms"], ["Mean inference (ms)", "P99 inference (ms)"]):
            axis.plot(group.batch_size, group[metric], marker="o", label=model, color=color)
            axis.set(xlabel="Batch size", ylabel=label, xticks=[1, 2, 4])
            axis.grid(alpha=.2)
    axes[1].legend(fontsize=8)
    save(fig, output, "mean_p99_latency")


def dataset_plot(dataset=DATA, results=RESULTS):
    path = dataset / "dataset_summary.json"
    if not path.exists():
        return
    summary = json.loads(path.read_text())
    measured = summary["status"] == "built"
    counts = summary["crops_by_scenario" if measured else "planned_candidates_by_scenario"]
    frame = pd.Series(counts, dtype=int).sort_index()
    fig, axis = plt.subplots(figsize=(8, 4))
    axis.barh(frame.index, frame.values, color="#287a63")
    axis.set_xlabel("Crops extracted" if measured else "Planned detection candidates")
    axis.grid(axis="x", alpha=.2)
    save(fig, results / "analysis", "dataset_coverage")


def evaluation_plots(run, benchmark=None):
    output = run / "analysis"
    table = pd.read_csv(run / "model_comparison.csv")
    names = table.model.tolist()
    figures = {}
    specs = [
        ("roc_curve", "roc", "far", "tar", "False accept rate", "True accept rate"),
        ("precision_recall", "pr", "recall", "precision", "Recall", "Precision"),
        ("tar_vs_far", "roc", "far", "tar", "False accept rate", "True accept rate"),
    ]
    for name, source, x, y, xlabel, ylabel in specs:
        fig, axis = plt.subplots(figsize=(7, 5))
        for model, color in zip(names, COLORS):
            data = pd.read_csv(run / model / f"{source}.csv")
            if name == "tar_vs_far":
                data = data[data.far <= .10]
                axis.set_xlim(0, .10)
            axis.step(data[x], data[y], where="post", label=model, color=color)
        axis.set(xlabel=xlabel, ylabel=ylabel)
        axis.legend(fontsize=8)
        axis.grid(alpha=.2)
        save(fig, output, name)
    for model, color in zip(names, COLORS):
        scores = pd.read_csv(run / model / "scores.csv")
        thresholds = pd.read_csv(run / model / "threshold.csv")
        if not figures:
            figures = {name: plt.subplots(figsize=(8, 5)) for name in
                       ("similarity_distribution", "far_frr_vs_threshold", "distance_performance", "direction_performance")}
        axis = figures["similarity_distribution"][1]
        for same, style, pair_type in ((1, "-", "same"), (0, "--", "different")):
            axis.hist(scores.loc[scores.same == same, "score"], bins=np.linspace(-1, 1, 41),
                      density=True, histtype="step", linestyle=style, color=color, label=f"{model} {pair_type}")
        axis = figures["far_frr_vs_threshold"][1]
        axis.plot(thresholds.threshold, thresholds.far, color=color, label=f"{model} FAR")
        axis.plot(thresholds.threshold, thresholds.frr, color=color, linestyle="--", label=f"{model} FRR")
        groups = [("distance_cm", "distance_performance"), ("direction", "direction_performance")]
        threshold = float(table.loc[table.model == model, "threshold"].iloc[0])
        for column, name in groups:
            positive = scores[(scores.same == 1) & scores[column].notna()].copy()
            if not positive.empty:
                rates = (positive.score >= threshold).groupby(positive[column]).mean()
                figures[name][1].plot(rates.index, rates.values, marker="o", color=color, label=model)
        for same, pair_type in ((1, "same"), (0, "different")):
            heatmap = scores[scores.same == same].pivot_table(index="scenario", columns="gallery_scenario", values="score")
            fig, axis = plt.subplots(figsize=(8, 6))
            image = axis.imshow(heatmap, vmin=-1, vmax=1, cmap="RdYlGn")
            axis.set(xticks=range(len(heatmap.columns)), yticks=range(len(heatmap)),
                     xticklabels=heatmap.columns, yticklabels=heatmap.index, xlabel="Gallery scenario",
                     ylabel="Query scenario", title=f"{model} · {pair_type} identity")
            axis.tick_params(axis="x", labelrotation=45)
            fig.colorbar(image, ax=axis, label="Mean cosine score")
            save(fig, output, f"scenario_{model}_{pair_type}")
    labels = {"similarity_distribution": ("Cosine score", "Density"), "far_frr_vs_threshold": ("Threshold", "Rate"),
              "distance_performance": ("Query distance (cm)", "TAR at validation threshold"),
              "direction_performance": ("Query direction", "TAR at validation threshold")}
    for name, (fig, axis) in figures.items():
        if not axis.has_data():
            plt.close(fig)
            continue
        axis.set(xlabel=labels[name][0], ylabel=labels[name][1])
        axis.legend(fontsize=7)
        axis.grid(alpha=.2)
        save(fig, output, name)
    fig, axis = plt.subplots(figsize=(9, 5))
    table.set_index("model")[["rank1", "map"]].plot.bar(ax=axis, color=COLORS[:2], rot=18, ylim=(0, 1))
    axis.set_ylabel("Rate")
    save(fig, output, "rank1_map")
    if benchmark is not None and benchmark.exists():
        resource = pd.read_csv(benchmark).query("batch_size == 1")
        tradeoff = table.merge(resource, on="model")
        if not tradeoff.empty:
            fig, axis = plt.subplots(figsize=(8, 5))
            for row in tradeoff.itertuples():
                axis.scatter(row.mean_ms, row.rank1, label=row.model)
            axis.set(xlabel="Batch 1 mean inference (ms)", ylabel="Held-out Rank-1")
            axis.legend(fontsize=8)
            save(fig, output, "performance_latency_tradeoff")
    cohorts = pd.read_csv(run / "cohort_comparison.csv")
    comparisons = {
        "overall_static_dynamic": ("all", "static", "dynamic"),
        "priority_scenarios": ("crossing", "reappearance", "robot_moving"),
        "quality_body_visibility": ("quality_normal", "quality_low", "body_full", "body_partial",
                                    "visibility_full", "visibility_partial", "visibility_occluded"),
    }
    for figure, scope in comparisons.items():
        fig, axes = plt.subplots(2, 2, figsize=(13, 8), sharey=True)
        for axis, metric, title in zip(axes.flat, ("rank1", "map", "roc_auc", "tar"),
                                      ("Rank-1", "mAP", "ROC-AUC", "TAR at validation threshold")):
            frame = cohorts.pivot(index="cohort", columns="model", values=metric).reindex(scope)
            if frame.notna().any().any():
                frame.plot.bar(ax=axis, color=COLORS, rot=23, legend=False)
                for position, missing in enumerate(frame.isna().all(axis=1)):
                    if missing:
                        axis.text(position, .05, "N/A", ha="center", fontsize=8)
            else:
                axis.text(.5, .5, "Insufficient labeled samples", ha="center", transform=axis.transAxes)
            axis.set(ylim=(0, 1), xlabel="", title=title)
            axis.grid(axis="y", alpha=.2)
        handles, legends = next((ax.get_legend_handles_labels() for ax in axes.flat
                                 if ax.get_legend_handles_labels()[0]), ([], []))
        if handles:
            fig.legend(handles, legends, loc="lower center", bbox_to_anchor=(.5, 1), ncol=3, fontsize=8)
        save(fig, output, figure)
    if "inference_parameters" in table:
        fig, axis = plt.subplots(figsize=(9, 5))
        counts = table.set_index("model")[["total_parameters", "inference_parameters"]]/1e6
        counts.plot.barh(ax=axis, color=COLORS[:2])
        axis.set_xlabel("Parameters (millions)")
        axis.set_ylabel("")
        save(fig, output, "total_vs_inference_parameters")
        fig, axes = plt.subplots(1, 2, figsize=(11, 4.7), sharey=True)
        for row, color in zip(table.itertuples(), COLORS):
            axes[0].scatter(row.flops_fvcore_fma_is_one/1e9, row.rank1, label=row.model, color=color)
            axes[1].scatter(row.inference_parameters/1e6, row.rank1, label=row.model, color=color)
        for axis, label in zip(axes, ("Forward FLOPs (G, FMA=1)", "Inference parameters (millions)")):
            axis.set(xlabel=label, ylim=(0, 1.02))
            axis.grid(alpha=.2)
        axes[0].set_ylabel("Held-out Rank-1")
        axes[1].legend(fontsize=8)
        save(fig, output, "performance_compute_tradeoff")
