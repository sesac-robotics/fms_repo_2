"""Compute held-out human-reviewed metrics and publishable aggregate plots."""
import json
from collections import Counter, defaultdict
from statistics import mean

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from io_data import read_csv, write_csv
from review_groups import overlap

STATEMENTS = ("TRACKING","LOST","RECOVERY_CANDIDATE","UNINITIALIZED")


def is_right(row, label):
    if not row["target_bbox"] or label["status"]!="present":
        return False
    if label["detection_index"]!="":
        return row["target_detection_index"] == label["detection_index"]
    return overlap(json.loads(row["target_bbox"]), json.loads(label["bbox"])) >= .5


def rate(num, den):
    return num/den if den else None


def percentiles(rows, key):
    values = [float(row[key]) for row in rows if row[key] not in ("",None)]
    return [float(x) for x in (mean(values),np.percentile(values,95),np.percentile(values,99))] if values else [None]*3


def observe(folder, truth, events):
    meta = json.loads((folder/"complete.json").read_text())
    rows = read_csv(folder/"frames.csv")
    index = {int(r["frame_index"]):r for r in rows}
    start = meta["initialization"][0] if meta["initialization"] else len(rows)
    after = [r for r in rows if int(r["frame_index"]) >= start]
    tally = Counter(decoded=len(rows), available=len(after), tracked_frames=sum(int(r["track_count"])>0 for r in rows),
                    tracks_on_negative=sum(int(r["track_count"])>0 for r in rows) if meta["category"]=="negative" else 0,
                    unexpected_negative_output=sum(bool(r["target_bbox"]) for r in rows) if meta["category"]=="negative" else 0,
                    target_outputs=sum(bool(r["target_bbox"]) for r in after),
                    lost=sum(r["event"]=="lost" for r in after),
                    attempts=sum(r["event"]=="recovery_attempt" or r["event"]=="recovered" and i>0
                                 and after[i-1]["state"]=="LOST" for i,r in enumerate(after)),
                    transitions=sum(int(r["transition"]) for r in rows),
                    embeddings_extracted=sum(int(r["embeddings_extracted"]) for r in rows),
                    embeddings_used=sum(int(r["embeddings_used"]) for r in rows))
    if meta["category"]=="negative":
        tally["negative_unique_tracks"] = len({track["track_id"] for row in rows for track in json.loads(row["tracks"])})
    distractor_intervals = [(int(r["start"]),int(r["end"])) for r in events if r["event"]=="target_absent"]
    judged = {}
    for frame,label in sorted(truth.items()):
        if frame <= start or frame not in index:  # The user-provided seed does not score as a prediction.
            continue
        row = index[frame]
        tally["reviewed"] += 1
        status = label["status"]
        if status=="uncertain":
            tally["uncertain"] += 1
            continue
        output = bool(row["target_bbox"])
        right = is_right(row,label)
        tally["evaluable"] += 1
        tally["outputs_reviewed"] += output
        tally["present"] += status in {"present","present_missed"}
        tally["present_detector_missed"] += status=="present_missed"
        tally["right"] += right
        tally["wrong"] += output and not right
        tally["miss"] += not output and status in {"present","present_missed"}
        tally["absent"] += status=="absent"
        tally["absent_output"] += status=="absent" and output
        if status=="absent" and any(left<=frame<=right for left,right in distractor_intervals):
            tally["distractor_only_reviewed"] += 1
            tally["distractor_only_output"] += output
        judged[frame] = (status,output,right)
    for frame,r in index.items():
        if r["event"]=="recovered":
            if frame not in judged:
                tally["unverified_recoveries"] += 1
            elif not judged[frame][2]:
                tally["false_recovery"] += 1
            else:
                tally["verified_correct_recoveries"] += 1
    times, scored_events = [], []
    for event in sorted(events,key=lambda e:int(e["start"])):
        left,right = int(event["start"]),int(event["end"])
        kind = event["event"]
        if kind=="crossing":
            subset = [status for frame,status in judged.items() if left<=frame<=right]
            if not any(s[0].startswith("present") for s in subset):
                continue
            success = all(correct if status.startswith("present") else not output for status,output,correct in subset)
            tally["crossings"] += 1
            tally["crossing_successes"] += success
            scored_events.append(dict(event=kind,start=left,end=right,success=int(success),reviewed=len(subset),
                                      recovery_time_s=None))
        if kind=="reappearance":
            next_loss = min((int(e["start"]) for e in events if e["event"]=="loss" and int(e["start"])>left),
                            default=len(rows))
            end = min(next_loss-1, right if right>left else left+round(meta["fps"]*5),len(rows)-1)
            sample = {k:v for k,v in judged.items() if left<=k<=end}
            if not any(s[0].startswith("present") for s in sample.values()):
                continue
            pending = False
            verified = None
            for f in range(left,end+1):
                if index[f]["event"]=="recovered":
                    pending = True
                elif index[f]["state"]!="TRACKING":
                    pending = False
                if pending and f in sample and sample[f][2]:
                    verified = f
                    break
            tally["reappearance_events"] += 1
            tally["recovered_events"] += verified is not None
            elapsed = (verified-left)/meta["fps"] if verified is not None else None
            if elapsed is not None:
                times.append(elapsed)
            scored_events.append(dict(event=kind,start=left,end=end,success=int(verified is not None),
                                      reviewed=len(sample),recovery_time_s=elapsed))
    return meta,rows,tally,times,scored_events


def combine(entries):
    tally = Counter()
    latencies = []
    timing, memory, cached = [], [], []
    for meta,rows,counts,times,_ in entries:
        tally.update(counts)
        timing.extend(times)
        memory.append(meta)
        if meta["stage"]=="cached_embedding":
            cached.extend(rows)
        else:
            latencies.extend(rows)
    result = dict(tally)
    for key in ("reviewed","evaluable","uncertain","present","outputs_reviewed","right","wrong","miss","absent",
                "absent_output","present_detector_missed","crossings","crossing_successes","reappearance_events",
                "recovered_events","false_recovery","verified_correct_recoveries","unverified_recoveries",
                "distractor_only_reviewed","distractor_only_output"):
        result.setdefault(key,0)
    result.update(tracking_coverage=rate(tally["tracked_frames"],tally["decoded"]),
                  target_output_coverage=rate(tally["target_outputs"],tally["available"]),
                  correct_target_rate=rate(tally["right"],tally["present"]),
                  wrong_target_rate=rate(tally["wrong"],tally["evaluable"]),
                  wrong_per_output=rate(tally["wrong"],tally["outputs_reviewed"]),
                  target_miss_rate=rate(tally["miss"],tally["present"]),
                  crossing_success=rate(tally["crossing_successes"],tally["crossings"]),
                  recovery_success=rate(tally["recovered_events"],tally["reappearance_events"]),
                  recovery_time_s=mean(timing) if timing else None,
                  false_recovery_count=tally["false_recovery"],
                  target_absent_false_activation=rate(tally["absent_output"],tally["absent"]),
                  distractor_only_false_activation=rate(tally["distractor_only_output"],tally["distractor_only_reviewed"]),
                  ram_peak_sampled_bytes=max((m["ram_peak_sampled_bytes"] for m in memory),default=None),
                  vram_peak_allocated_bytes=max((m["vram_peak_allocated_bytes"] for m in memory
                                                 if m["vram_peak_allocated_bytes"] is not None),default=None),
                  vram_peak_reserved_bytes=max((m["vram_peak_reserved_bytes"] for m in memory
                                                if m["vram_peak_reserved_bytes"] is not None),default=None))
    for key,source,column in (("tracking",latencies,"tracking_ms"),("pipeline",latencies,"pipeline_ms"),
                              ("cached_pipeline",cached,"pipeline_ms"),("reid",latencies,"inference_ms")):
        for stat,value in zip(("mean","p95","p99"),percentiles(source,column)):
            result[f"{key}_{stat}_ms"] = value
    return result


def save_rows(file, rows):
    rows = list(rows)
    if rows:
        fields = tuple(dict.fromkeys(key for row in rows for key in row))
        write_csv(file,rows,fields)


def plots(output, summary, scenarios, threshold_rows, timelines, latency):
    figures = output/"figures"
    figures.mkdir(parents=True,exist_ok=True)
    model_names = [row["pipeline"] for row in summary]
    live = {r["pipeline"]:r for r in latency}

    def save(fig,name):
        fig.tight_layout()
        fig.savefig(figures/f"{name}.png",dpi=150,bbox_inches="tight")
        plt.close(fig)

    for field,label,name in [
        ("target_output_coverage","Target output coverage","target_output_coverage"),
        ("correct_target_rate","Correct target tracking rate","correct_target_tracking"),
        ("wrong_target_rate","Wrong target rate","wrong_target"),
        ("recovery_success","Verified recovery success","target_recovery_success"),
        ("recovery_time_s","Time to first verified correct output (s)","recovery_time")]:
        applicable = [r for r in summary if r.get(field) is not None]
        if applicable:
            fig,ax = plt.subplots(figsize=(9,4))
            ax.barh([r["pipeline"] for r in applicable],[r[field] for r in applicable],color="#287660")
            ax.set_xlabel(label); ax.grid(axis="x",alpha=.2)
            save(fig,name)
    scenario_names = list(dict.fromkeys(r["scenario"] for r in scenarios if r.get("correct_target_rate") is not None))
    if scenario_names:
        values = {(r["pipeline"],r["scenario"]):r["correct_target_rate"] for r in scenarios
                  if r.get("correct_target_rate") is not None}
        fig,ax = plt.subplots(figsize=(10,5))
        heat = ax.imshow([[values.get((m,s),np.nan) for s in scenario_names] for m in model_names],
                         vmin=0,vmax=1,cmap="YlGn")
        ax.set(xticks=range(len(scenario_names)),xticklabels=scenario_names,
               yticks=range(len(model_names)),yticklabels=model_names)
        ax.tick_params(axis="x",labelrotation=23)
        fig.colorbar(heat,ax=ax,label="Correct target tracking rate")
        save(fig,"scenario_heatmap")
    for slug, group in timelines.items():
        fig,axes = plt.subplots(2,1,sharex=True,figsize=(11,6))
        for lane,(model,rows) in enumerate(group.items()):
            values = [STATEMENTS.index(r["state"]) for r in rows]
            axes[0].imshow([values],extent=(0,len(rows),lane-.44,lane+.44),aspect="auto",vmin=0,vmax=3,
                           cmap=matplotlib.colors.ListedColormap(["#2d896c","#bb5d4b","#d9a537","#b9c4be"]))
            similarity = [float(r["similarity"]) if r["similarity"]!="" else np.nan for r in rows]
            if np.isfinite(similarity).any():
                axes[1].plot(range(len(rows)),similarity,label=model,linewidth=.8)
        axes[0].set(ylim=(-.5,len(group)-.5),yticks=range(len(group)),yticklabels=list(group),title="Target state")
        axes[0].legend(handles=[matplotlib.patches.Patch(color=color,label=state) for color,state in
                                zip(["#2d896c","#bb5d4b","#d9a537","#b9c4be"],STATEMENTS)],
                       loc="upper center",bbox_to_anchor=(.5,1.22),ncol=4,fontsize=7)
        axes[1].set(xlabel="Source frame",ylabel="Target cosine score")
        if axes[1].lines:
            axes[1].legend(fontsize=7,ncol=2)
        save(fig,f"state_similarity_{slug}")
    for key,name in (("wrong_target_rate","threshold_wrong_target"),("correct_target_rate","threshold_retention")):
        models = defaultdict(list)
        for row in threshold_rows:
            if row[key] is not None:
                models[row["pipeline"]].append(row)
        if models:
            fig,ax = plt.subplots(figsize=(8,4))
            for model,rows in models.items():
                ax.plot([r["threshold"] for r in rows],[r[key] for r in rows],marker="o",label=model)
            ax.set(xlabel="Recovery cosine threshold",ylabel=key.replace("_"," ")); ax.legend(fontsize=7)
            save(fig,name)
    if live:
        fig,ax = plt.subplots(figsize=(10,4))
        indices = np.arange(len(live))
        ax.bar(indices-.18,[a["pipeline_mean_ms"] for a in live.values()],width=.36,label="Mean")
        ax.bar(indices+.18,[a["pipeline_p99_ms"] for a in live.values()],width=.36,label="P99")
        ax.set(xticks=indices,xticklabels=list(live),ylabel="Pipeline latency (ms)")
        ax.tick_params(axis="x",labelrotation=23);ax.legend()
        save(fig,"live_pipeline_latency")
        usable = [r for r in summary if r.get("correct_target_rate") is not None and r["pipeline"] in live]
        if usable:
            fig,ax = plt.subplots(figsize=(8,4.5))
            for row in usable:
                ax.scatter(live[row["pipeline"]]["pipeline_p99_ms"],row["correct_target_rate"],label=row["pipeline"])
            ax.set(xlabel="Live Pipeline P99 (ms)",ylabel="Correct target tracking rate");ax.legend(fontsize=7)
            save(fig,"performance_latency_tradeoff")
    usable = [r for r in summary if r.get("wrong_target_rate") is not None]
    if usable:
        fig,ax = plt.subplots(figsize=(7,4))
        for row in usable:
            ax.scatter(row["wrong_target_rate"],row["correct_target_rate"],label=row["pipeline"],
                       marker="D" if row["pipeline"]=="baseline" else "o")
        ax.set(xlabel="Wrong target rate",ylabel="Correct target tracking rate");ax.legend(fontsize=7)
        save(fig,"reid_enabled_disabled")
