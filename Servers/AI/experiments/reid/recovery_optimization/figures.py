"""Render Phase 5 evidence and write reproducible selected configurations."""
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import yaml

from io_data import VIDEO, read_csv, write_json
from analysis import save_rows

COLORS = ("#287660","#23446e")


def generate(study, *, protocol_only=False):
    out=study.out
    folder=out/"figures"
    folder.mkdir(parents=True,exist_ok=True)

    def save(fig,name):
        fig.tight_layout()
        fig.savefig(folder/f"{name}.png",dpi=150,bbox_inches="tight")
        plt.close(fig)

    windows=pd.read_csv(out/"revised_recovery_windows.csv")
    models=list(dict.fromkeys(windows.model))
    budgets=sorted(windows.allowance_s.unique())
    fig,axes=plt.subplots(1,2,figsize=(11,4.5),sharey=True)
    displays=[("verified_within_budget","Verified within budget"),("unverified","Unverified candidates")]
    for ax,(status,title) in zip(axes,displays):
        counts=windows.assign(n=(windows.status==status).astype(int)).pivot_table(
            index="model",columns="allowance_s",values="n",aggfunc="sum").reindex(index=models,columns=budgets)
        heat=ax.imshow(counts,vmin=0,vmax=2,cmap="YlGn")
        ax.set(title=title,xticks=range(len(budgets)),xticklabels=budgets,xlabel="Seconds allowed",
               yticks=range(len(models)),yticklabels=models)
        for i in range(len(models)):
            for j in range(len(budgets)):
                ax.text(j,i,int(counts.iloc[i,j]),ha="center",va="center",color="#172a29")
    save(fig,"revised_recovery_grid")

    case=windows[(windows.scenario=="reappearance") & (windows.allowance_s==1) &
                 windows.model.isin(study.config["models"])]
    fig,ax=plt.subplots(figsize=(9,3.2))
    for i,r in enumerate(case.itertuples()):
        ax.axvspan(r.reappearance_earliest,r.reappearance_latest,color="#cadbd3",alpha=.26)
        ax.hlines(i,r.reappearance_earliest,r.deadline_possible,color="#6d8f84",linewidth=2)
        ax.vlines(r.deadline_guaranteed,i-.22,i+.22,color="#7d573c",linestyle="--")
        if pd.notna(r.recovered_frame):
            ax.scatter(r.recovered_frame,i,color="#ae623b",marker="D",label="System recovered" if i==0 else None,zorder=4)
        if pd.notna(r.confirmation_frame):
            ax.scatter(r.confirmation_frame,i,facecolors="none",edgecolors="#194f72",s=104,linewidth=2,
                       label="Manual confirmation" if i==0 else None,zorder=5)
    ax.set(yticks=range(len(case)),yticklabels=list(case.model),xlabel="Source frame",
           title="Reappearance episode · onset bracket and 1 s deadline")
    ax.legend(loc="upper left",fontsize=8)
    save(fig,"event_timing_reappearance")
    if protocol_only:
        return

    sweep=pd.read_csv(out/"policy_sweep.csv")
    cached=pd.read_csv(out/"interval_cached.csv")
    live=pd.read_csv(out/"interval_live.csv")
    selection=json.loads((out/"cached_selection.json").read_text())
    model_names=study.config["models"]
    if set(live.model)!=set(model_names) or len(live)!=len(model_names)*len(study.config["inference_intervals"]):
        raise ValueError("Incomplete live cadence matrix")
    fig,axes=plt.subplots(2,3,figsize=(13,7.2))
    for ax,(axis,_) in zip(axes.flat,study.config["parameters"].items()):
        for model,color in zip(model_names,COLORS):
            group=sweep[(sweep.stage=="one_factor") & (sweep.axis==axis) & (sweep.model==model)]
            ax.plot(group.level,group.wrong,color=color,marker="o",label=model)
        ax.set(title=axis,ylabel="Wrong reviewed frames")
        ax.grid(alpha=.2)
    axes[0,0].legend(fontsize=8)
    save(fig,"one_factor_wrong_targets")

    fig,axes=plt.subplots(2,2,figsize=(9,7),sharex=True,sharey=True)
    for i,model in enumerate(model_names):
        pair=sweep[(sweep.stage=="threshold_anchor") & (sweep.model==model)]
        for j,(column,title) in enumerate([("wrong","Wrong frames"),("verified_recovery_2p0s","Verified ≤2 s")]):
            ax=axes[i,j]
            table=pair.pivot(index="anchor_floor",columns="recovery_threshold",values=column)
            ax.imshow(table,cmap="YlGn",vmin=0)
            ax.set(title=f"{model} · {title}",yticks=range(len(table)),yticklabels=table.index,
                   xticks=range(len(table.columns)),xticklabels=table.columns,
                   xlabel="Recovery threshold",ylabel="Anchor floor")
            for y in range(len(table)):
                for x in range(len(table.columns)):
                    ax.text(x,y,int(table.iloc[y,x]),ha="center",va="center")
    save(fig,"threshold_anchor_interaction")

    fig,axes=plt.subplots(1,2,figsize=(10.6,4.1))
    for model,color in zip(model_names,COLORS):
        part=cached[cached.model==model].sort_values("inference_interval")
        for ax,field,title in zip(axes,("wrong_target_rate","correct_target_rate"),
                                  ("Wrong target rate","Correct target rate")):
            ax.plot(part.inference_interval,part[field]*100,marker="o",label=model,color=color)
            ax.set(xlabel="Inference interval (frames)",ylabel=title+" (%)",
                   xticks=study.config["inference_intervals"]);ax.grid(alpha=.2)
    axes[0].legend(fontsize=8)
    save(fig,"interval_cached_quality")
    fig,axes=plt.subplots(1,2,figsize=(10.6,4.1))
    for model,color in zip(model_names,COLORS):
        part=live[live.model==model].sort_values("inference_interval")
        axes[0].plot(part.inference_interval,part.mean_pipeline_ms,marker="o",label=model+" mean",color=color)
        axes[0].plot(part.inference_interval,part.p99_pipeline_ms,marker="s",linestyle="--",label=model+" P99",color=color)
        axes[1].plot(part.inference_interval,part.reid_frames,marker="o",label=model,color=color)
    for ax,label in zip(axes,("Pipeline time (ms)","Fresh Re-ID observation frames")):
        ax.set(xticks=study.config["inference_intervals"],xlabel="Inference interval (frames)",ylabel=label)
        ax.legend(fontsize=7);ax.grid(alpha=.2)
    save(fig,"interval_live_resources")

    selected=[]
    def lost_seconds(files,name):
        duration=0.
        for scenario,trace in files:
            origin=study.source/"comparison"/name/scenario/"complete.json"
            fps=json.loads(origin.read_text())["fps"]
            duration+=sum(r["state"] in {"LOST","RECOVERY_CANDIDATE"} for r in read_csv(trace))/fps
        return round(duration,3)

    for entry in selection:
        name=entry["model"]
        interval=entry["policy"]["inference_interval"]
        measured=next(r for r in read_csv(out/"interval_live.csv")
                      if r["model"]==name and int(r["inference_interval"])==interval)
        base=next(r for r in read_csv(out/"policy_sweep.csv") if r["model"]==name and r["stage"]=="reference")
        compared = entry["cached_validation"]
        match = all(int(measured[k])==compared[k] for k in
                    ("wrong","correct","verified_recovery_2p0s","false_recovery","unverified"))
        scenarios=[item["scenario"] for item in study.videos.values() if item["category"]=="dynamic"]
        selected_lost=lost_seconds([(s,out/"selected_traces"/name/f"{s}.csv") for s in scenarios],name)
        baseline_lost=lost_seconds([(s,study.source/"comparison"/name/s/"frames.csv") for s in scenarios],name)
        selected.append(dict(model=name,trial_id=entry["policy_trial_id"],
                             **entry["policy"],wrong=measured["wrong"],evaluable=measured["evaluable"],
                             correct=measured["correct"],present=measured["present"],
                             target_miss_rate=measured["target_miss_rate"],
                             target_output_coverage=measured["target_output_coverage"],
                             target_absent_false_activation=measured["target_absent_false_activation"],
                             false_recovery=measured["false_recovery"],continuity_conflict=measured["continuity_conflict"],
                             transitions=measured["transitions"],exact_unverified=measured["exact_unverified"],
                             unverified=measured["unverified"],verified_recovery_2p0s=measured["verified_recovery_2p0s"],
                             recovery_episodes=measured["recovery_episodes"],lost_frames=measured["lost_frames"],
                             recovery_time_upper_s=measured["recovery_time_upper_s"],
                             aliases=measured["aliases"],aliases_reviewed=measured["aliases_reviewed"],
                             aliases_wrong=measured["aliases_wrong"],baseline_wrong=base["wrong"],
                             baseline_correct=base["correct"],baseline_recoveries=base["verified_recovery_2p0s"],
                             lost_time_s=selected_lost,baseline_lost_time_s=baseline_lost,
                             baseline_aliases=base["aliases"],baseline_aliases_reviewed=base["aliases_reviewed"],
                             baseline_aliases_wrong=base["aliases_wrong"],
                             mean_ms=measured["mean_pipeline_ms"],p99_ms=measured["p99_pipeline_ms"],
                             ram_peak_sampled_bytes=measured["ram_peak_sampled_bytes"],
                             vram_peak_allocated_bytes=measured["vram_peak_allocated_bytes"],
                             cached_live_agree=match))
    save_rows(out/"selected_policy_summary.csv",selected)
    fig,ax=plt.subplots(figsize=(8,4))
    keys=["baseline_aliases_reviewed","aliases_reviewed","baseline_aliases_wrong","aliases_wrong"]
    pd.DataFrame(selected).set_index("model")[keys].astype(int).rename(columns={
        "baseline_aliases_reviewed":"Reference · reviewed","aliases_reviewed":"Optimized · reviewed",
        "baseline_aliases_wrong":"Reference · wrong","aliases_wrong":"Optimized · wrong"}).plot.bar(
            ax=ax,rot=0,color=["#4d6787","#32796a","#9f664c","#d09257"])
    ax.set(ylabel="Reviewed retained outputs with a higher-scoring rival",xlabel="")
    save(fig,"tracking_rival_risk")
    eligible=[row for row in selected if row["cached_live_agree"]]
    preferred=min(eligible,key=lambda row:(int(row["wrong"]),int(row["false_recovery"]),
                  int(row["continuity_conflict"]),-int(row["verified_recovery_2p0s"]),int(row["unverified"]),
                  -int(row["correct"]),row["lost_time_s"],float(row["p99_ms"])),default={}).get("model")
    final={
        "source_run":study.source.name,"mode":"exploratory same-video optimization",
        "confirmation_unit":"actual Re-ID observations of the same active candidate; skipped frames never increment it",
        "latency_scope":"frozen detections and live Re-ID; excludes video decode and detector inference",
        "policies":{entry["model"]:entry["policy"] for entry in selection},
        "preferred_offline_policy":preferred,
        "on_device_comparison_candidate":study.config["on_device_candidate"],
        "selected_cache_live_agreement":{row["model"]:bool(row["cached_live_agree"]) for row in selected}}
    (out/"selected_config.yaml").write_text(yaml.safe_dump(final,sort_keys=False),encoding="utf-8")
    write_json(out/"phase5_manifest.json",dict(**study.fingerprint,state="complete",
               protocol="manual onset brackets, visibility cap and separately verified transitions",
               candidate_rows=len(sweep),cached_interval_rows=len(cached),live_interval_rows=len(live),
               final_configuration="selected_config.yaml",revised_evaluation="revised_recovery_windows.csv",
               frames_reviewed=sum(map(len,study.labels.values())),source_video_root=str(VIDEO),
               phase4_run_path=str(study.source),
               embedding_cache=str(study.source.parent.parent/"embedding_cache"),
               preferred_offline_policy=preferred,selected=selected))
    message = ["# Phase 5 Target Lock & Recovery Optimization","",
        "독립 Calibration/Test 없이 같은 영상에서 순차 최적화한 탐색 결과다.",
        "기존 Phase 4 파일은 별도 보존했다. 재등장 시간은 수동 부재·존재 정답으로 구간을 기록했다.",
        "시스템 복구 출력과 직접 수동 확인 또는 같은 연속 트랙의 이후 확인을 별도 집계했다.",
        "임계값 이내 성공은 시스템 출력이 시작 범위 전체에서 허용시간을 충족하고, 이후 대상 확인이 가시성의 검증 상한 안에 있는 경우다.",
        "", "| 모델 | 주기 | 오추종 | 올바른 추종 | 2초 내 검증 복구 | 평균 / P99 (ms) |",
        "|---|---:|---:|---:|---:|---:|"]
    for row in selected:
        message.append(f"| {row['model']} | {row['inference_interval']} | {row['wrong']}/{row['evaluable']} | "
                       f"{row['correct']}/{row['present']} | {row['verified_recovery_2p0s']}/{row['recovery_episodes']} | "
                       f"{float(row['mean_ms']):.2f} / {float(row['p99_ms']):.2f} |")
    (out/"REPORT.md").write_text("\n".join(message)+"\n",encoding="utf-8")
