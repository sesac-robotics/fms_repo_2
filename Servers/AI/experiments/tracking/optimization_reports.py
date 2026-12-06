"""Reports, plots, and Confluence publication for tracking replays."""

import html
import json
import os
import re
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd


SITE = "https://porygon.atlassian.net"
PARENT = "10387460"
SPACE = "458755"
RET = "initial_id_retention_percent"
COV = "tracking_coverage_percent"
GAP = "max_target_gap_frames"
METRICS = {
    RET: ("Initial ID Retention (%)", "01_initial_id_retention.png", "최초 ID 유지율"),
    COV: ("Tracking Coverage (%)", "02_tracking_coverage.png", "Tracking Coverage"),
    "unique_track_count": ("Unique Track Count", "03_unique_track_count.png", "고유 Track 수"),
    "short_lived_track_ratio_percent": ("Short-lived Track Ratio (%)", "04_short_lived_track_ratio.png", "단기 Track 비율"),
    "initial_id_recovery_count": ("Initial ID Recovery", "05_initial_id_recovery.png", "최초 ID 재출력 횟수"),
    GAP: ("Max Initial ID Gap (frames)", "06_max_initial_id_gap.png", "최대 최초 ID 미관측 구간"),
    "mean_track_lifetime_frames": ("Mean Track Lifetime (frames)", "07_mean_track_lifetime.png", "평균 Track 수명"),
    "avg_tracking_ms": ("Mean Tracking Latency (ms/frame)", "08_mean_latency.png", "평균 Tracking Latency"),
    "p99_tracking_ms": ("P99 Tracking Latency (ms/frame)", "09_p99_latency.png", "P99 Tracking Latency"),
}
DISPLAY = {"bytetrack": "ByteTrack", "fasttrack": "FastTracker", "deepocsort": "Deep OC-SORT"}
SCENARIOS = dict(zip(
    ["crossing", "forward_backward", "left_right", "reappearance", "robot_moving", "rotation", "negative"],
    ["Crossing", "Forward / Backward", "Left / Right", "Reappearance", "Robot Moving", "Rotation", "Negative"]))
LATENCY = ["avg_tracking_ms", "p95_tracking_ms", "p99_tracking_ms"]
CORE = [RET, COV, "unique_track_count", GAP, *LATENCY]


def publication_record(stage, title):
    return dict(experiment=stage, title=f"Tracking Hyperparameter Optimization – {title}", page_id=None,
                url=None, attachments=[], published=False, status="pending", markdown=None, error=None,
                verification=dict(page_exists=False, correct_parent=False, csv_match=False,
                                  png_attachments=False, inline_images=False, unique_title=False))


class Document:
    def __init__(self):
        self.markdown = []
        self.html = []
        self.graphs = []

    def heading(self, label, level=2):
        self.markdown.append(f"{'#' * level} {label}")
        self.html.append(f"<h{level}>{html.escape(label)}</h{level}>")

    def paragraph(self, value):
        self.markdown.append(value)
        self.html.append("<p>" + html.escape(value) + "</p>")

    def table(self, headers, rows):
        values = [[str(value) for value in row] for row in rows]
        self.markdown.append("\n".join(
            ["| " + " | ".join(headers) + " |", "| " + " | ".join(["---"] * len(headers)) + " |"]
            + ["| " + " | ".join(value.replace("|", "\\|") for value in row) + " |" for row in values]))
        def tr(row, tag):
            return "<tr>" + "".join(f"<{tag}><p>{html.escape(value)}</p></{tag}>" for value in row) + "</tr>"
        self.html.append("<table><thead>" + tr(headers, "th") + "</thead><tbody>" +
                         "".join(tr(row, "td") for row in values) + "</tbody></table>")

    def figure(self, path, alt):
        self.markdown.append(f"![{alt}]({path})")
        self.graphs.append({"filename": path, "alt": alt})
        self.html.append(f"<!-- PNG:{path} -->")

    def save(self, directory):
        (directory / "REPORT.md").write_text("\n\n".join(self.markdown) + "\n", encoding="utf-8")
        (directory / "confluence_body.html").write_text("\n".join(self.html) + "\n", encoding="utf-8")


def save(fig, path):
    fig.tight_layout()
    fig.savefig(path, dpi=145, bbox_inches="tight")
    plt.close(fig)


def bars(data, metric, path, label, colors=None):
    fig, ax = plt.subplots(figsize=(max(8, min(16, len(data) * .83)), 4.7))
    bars = ax.bar(range(len(data)), data[metric], color=colors or "#267963")
    if metric in (RET, COV, GAP):
        precision = 2 if metric in (RET, COV) else 0
        ax.bar_label(bars, labels=[f"{n:.{precision}f}" for n in data[metric]], padding=3, fontsize=7)
        ax.margins(y=.14)
    ax.set_xticks(range(len(data)), data.index, rotation=27, ha="right", fontsize=8)
    ax.set_ylabel(label)
    ax.grid(axis="y", alpha=.23)
    save(fig, path)


def heatmap(data, path, label, delta=False, annotate=True):
    fig, ax = plt.subplots(figsize=(max(8, len(data.columns) * .68), max(3.4, len(data) * .43)))
    scale = {}
    if delta:
        limit = max(0.01, float(np.nanmax(np.abs(data.to_numpy()))))
        scale = dict(vmin=-limit, vmax=limit)
    image = ax.imshow(data, cmap="RdBu" if delta else "YlGnBu", aspect="auto", **scale)
    ax.set_xticks(range(len(data.columns)), data.columns, rotation=28, ha="right", fontsize=8)
    ax.set_yticks(range(len(data)), data.index, fontsize=8)
    ax.set_title(label)
    fig.colorbar(image, ax=ax, shrink=.82)
    if annotate:
        for (y, x), value in np.ndenumerate(data.to_numpy()):
            if np.isfinite(value):
                color = "white" if image.norm(value) > .78 or (delta and image.norm(value) < .11) else "#192637"
                ax.text(x, y, f"{value:.1f}", ha="center", va="center", fontsize=7, color=color)
    save(fig, path)


def scenario_values(scenarios, metric, keys):
    return scenarios[scenarios.scope != "negative"].pivot(
        index="scope", columns="candidate", values=metric).reindex(index=list(SCENARIOS)[:-1], columns=keys)


def stage_plots(directory, stage, totals, scenarios, baselines):
    if stage == "delta_t":
        return
    active = totals[totals.scope == "dynamic"].set_index("candidate")
    colors = ["#315a89" if key in baselines.values() else "#267963" for key in active.index]
    for metric, (label, name, _) in METRICS.items():
        bars(active, metric, directory / name, label, colors)
    values = scenario_values(scenarios, RET, active.index)
    heatmap(values, directory / "10_scenario_retention_heatmap.png", "Scenario Initial ID Retention (%)")
    delta = pd.DataFrame({key: values[key] - values[baselines[tracker]] for key, tracker in active.tracker.items()})
    heatmap(delta, directory / "11_scenario_retention_delta_heatmap.png", "Change vs tracker baseline (pp)", delta=True)
    fig, ax = plt.subplots(figsize=(8, 5))
    for tracker, data in active.groupby("tracker", sort=False):
        ax.scatter(data.avg_tracking_ms, data[RET], label=DISPLAY[tracker], alpha=.8)
        for key, row in data.iterrows():
            ax.annotate(key, (row.avg_tracking_ms, row[RET]), xytext=(4, 4), textcoords="offset points", fontsize=7)
    ax.set(xlabel="Mean Tracking Latency (ms/frame)", ylabel="Initial ID Retention (%)")
    ax.grid(alpha=.23)
    ax.legend()
    save(fig, directory / "12_retention_latency_tradeoff.png")
    if stage == "delta_t_inertia_interaction":
        interaction = active.pivot(index="inertia", columns="delta_t", values=RET)
        heatmap(interaction, directory / "13_parameter_interaction_heatmap.png", "Delta T × Inertia Initial ID Retention (%)")


def describe_config(config):
    return ", ".join(f"{name}={value}" for name, value in config.items())


def make_setup(doc, stage, state, baselines):
    configs = [r["config"] for r in state["runs"]]
    if len(baselines) == 1:
        fixed = {k: v for k, v in configs[0].items() if all(c.get(k) == v for c in configs)}
        search = {k: list(dict.fromkeys(c[k] for c in configs)) for k in configs[0] if k not in fixed}
        doc.table(["항목", "설정"], [
            ("Tracker", DISPLAY[configs[0]["tracker_type"]]),
            ("고정 설정", describe_config({k: v for k, v in fixed.items() if k != "tracker_type"})),
            ("탐색 범위", " / ".join(f"{k} = {v}" for k, v in search.items())),
            ("비교 기준", next(iter(baselines.values()))),
        ])
    else:
        rows = []
        for tracker, baseline in baselines.items():
            scoped = [r for r in state["runs"] if r["tracker"] == tracker]
            base = next(r["config"] for r in scoped if r["key"] == baseline)
            doc.paragraph(f"{DISPLAY[tracker]} 비교 기준 {baseline}. {describe_config(base)}")
            rows.extend((r["key"], describe_config({k: v for k, v in r["config"].items() if base.get(k) != v}) or "기준 설정과 동일",
                        "기존 결과" if r["reused"] else "신규 실행") for r in scoped)
        doc.table(["후보", "기준과 다른 설정", "출처"], rows)
    reused = sum(r["reused"] for r in state["runs"])
    doc.paragraph(f"평가 후보 {len(configs)}개 중 {reused}개는 설정과 프레임 검증 후 기존 결과를 재사용했다.")


def fmt(value, digits=4):
    return "—" if pd.isna(value) else f"{value:.{digits}f}"


def write_report(directory, stage, stage_info, state, totals, scenarios, baselines, next_stage):
    stage_plots(directory, stage, totals, scenarios, baselines)
    active = totals[totals.scope == "dynamic"].set_index("candidate")
    negative = totals[totals.scope == "negative"].set_index("candidate")
    title, _, method = stage_info
    doc = Document()
    doc.heading("1. 실험 목적 및 동작 원리")
    doc.paragraph(f"{title} 설정이 최초 지정 대상의 Track ID 연속성과 처리 시간에 미치는 영향을 확인하였다. {method}")
    doc.heading("2. 실험 환경 및 설정")
    doc.paragraph("Docker / NVIDIA RTX 4080 SUPER / Ultralytics 8.4.218. DEIMv2-Pico (480, Confidence 0.15)의 동일 Detection CSV를 재생했다. Re-ID는 비활성화했다. Dynamic 2,764프레임과 Negative 822프레임을 사용했다.")
    make_setup(doc, stage, state, baselines)
    if stage == "gmc":
        run = next(r for r in state["runs"] if r["config"]["gmc_method"] == "sparseOptFlow")
        data = json.loads((Path(run["source"]) / "config.json").read_text())["gmc_frame_checks"]
        doc.table(["영상", "GMC 입력 프레임", "비항등 변환"], [
            (Path(video).parts[-2], values["calls"], values["non_identity"]) for video, values in data.items()])
    doc.heading("3. 실험 결과")
    doc.heading("3.1 전체 성능", 3)
    doc.table(["후보", "최초 ID (%)", "Coverage (%)", "최초 ID 프레임", "Track 출력 프레임", "Negative 출력 프레임"],
              [(key, fmt(r[RET]), fmt(r[COV]), r.initial_id_frames, r.tracked_frames,
                negative.loc[key, "tracked_frames"]) for key, r in active.iterrows()])
    doc.paragraph("최초 ID 유지율과 Coverage는 Dynamic 프레임 기준이다. Negative의 Track 출력은 별도로 집계했다.")
    if stage == "delta_t" or active.groupby("tracker")[RET].nunique().max() > 1:
        doc.figure("01_initial_id_retention.png", "후보별 최초 ID 유지율")
    if stage != "delta_t" and active.groupby("tracker")[COV].nunique().max() > 1:
        doc.figure("02_tracking_coverage.png", "후보별 Tracking Coverage")
    doc.heading("3.2 시나리오별 상세 분석", 3)
    values = scenario_values(scenarios, RET, active.index)
    deltas = pd.DataFrame({k: values[k] - values[baselines[t]] for k, t in active.tracker.items()})
    deltas.T.to_csv(directory / "scenario_delta.csv", index_label="candidate", float_format="%.12g")
    doc.table(["후보", *list(SCENARIOS.values())[:-1]], [(c, *(fmt(v, 2) for v in values[c])) for c in values])
    for tracker, base in baselines.items():
        changes = deltas.loc[:, active.tracker == tracker].drop(columns=[base])
        if changes.size:
            max_change = changes.stack().abs().idxmax()
            value = changes.loc[max_change[0], max_change[1]]
            if value:
                doc.paragraph(f"{DISPLAY[tracker]}에서 기준 대비 최대 변동은 {max_change[1]}의 {SCENARIOS[max_change[0]]} {value:+.2f}%p였다.")
            else:
                doc.paragraph(f"{DISPLAY[tracker]} 후보의 시나리오별 최초 ID 유지율은 기준과 동일했다.")
    if stage == "delta_t":
        doc.figure("08_scenario_retention_delta_heatmap.png", "시나리오별 최초 ID 유지율 변화")
        doc.figure("09_scenario_target_gap_heatmap.png", "시나리오별 최대 최초 ID 공백")
    elif (deltas.abs() > 1e-9).any().any():
        doc.figure("11_scenario_retention_delta_heatmap.png", "시나리오별 최초 ID 유지율 변화")
    if stage == "delta_t_inertia_interaction":
        doc.figure("13_parameter_interaction_heatmap.png", "Delta T와 Inertia 조합별 최초 ID 유지율")
    doc.heading("3.3 Track 유지 및 생성", 3)
    doc.table(["후보", "고유 ID", "단기 (%)", "평균 수명 (fr)", "재출력", "최대 공백 (fr)", "생성 실패", "생성 지연 (fr)"],
              [(key, r.unique_track_count, fmt(r.short_lived_track_ratio_percent, 2),
                fmt(r.mean_track_lifetime_frames, 2), r.initial_id_recovery_count, r[GAP], r.initial_creation_failures,
                fmt(r.initial_creation_delay_mean_frames, 2)) for key, r in active.iterrows()])
    doc.paragraph("단기 Track은 수명 10프레임 이하다. 생성 지연은 첫 검출부터 첫 Track 출력까지의 프레임 수이며 검출이 존재한 영상에서 평가했다.")
    if active.groupby("tracker").unique_track_count.nunique().max() > 1:
        doc.figure("03_unique_track_count.png", "후보별 고유 Track 수")
    if stage != "delta_t" and active.groupby("tracker")[GAP].nunique().max() > 1:
        doc.figure("06_max_initial_id_gap.png", "후보별 최대 최초 ID 공백")
    doc.heading("3.4 연산 비용", 3)
    doc.table(["후보", "평균 (ms)", "P95 (ms)", "P99 (ms)"],
              [(key, *(fmt(r[name]) for name in LATENCY)) for key, r in active.iterrows()])
    doc.paragraph("Latency는 프레임당 Tracker 업데이트 시간이다. 단일 실행 P99는 잠정 순위를 결정하는 기준에서 제외했다."
                  + (" 희소 옵티컬 플로 실행에는 GMC 입력 및 변환 확인 계측 비용도 포함된다." if stage == "gmc" else ""))
    doc.figure("06_p99_latency.png" if stage == "delta_t" else "09_p99_latency.png", "후보별 P99 Tracking Latency")
    doc.heading("3.5 기준 대비 변화", 3)
    names = [RET, COV, "unique_track_count", GAP, "avg_tracking_ms", "p99_tracking_ms"]
    differences = pd.DataFrame(
        [(key, baselines[r.tracker], *(r[n] - active.loc[baselines[r.tracker], n] for n in names)) for key, r in active.iterrows()],
        columns=["candidate", "baseline", *names])
    differences.to_csv(directory / "baseline_delta.csv", index=False, float_format="%.12g")
    doc.table(["후보", "기준", "최초 ID (%p)", "Coverage (%p)", "고유 ID", "최대 공백 (fr)", "평균 (ms)", "P99 (ms)"],
              [(key, base, *(f"{v:+.4f}" if i not in [2, 3] else f"{v:+.0f}" for i, v in enumerate(values)))
               for key, base, *values in differences.itertuples(index=False, name=None)])
    if stage == "gmc":
        doc.figure("12_retention_latency_tradeoff.png", "최초 ID 유지율과 평균 Latency")
    doc.heading("4. 파라미터 잠정 선정")
    for tracker, choice in state["selection"].items():
        first, second = choice["winner"], choice["runner_up"]
        doc.paragraph(f"{DISPLAY[tracker]} 잠정 설정 {first['key']}, 차선 {second['key']}. "
                      f"최초 ID 유지율 {first['retention']:.4f}% / {second['retention']:.4f}%, "
                      f"고유 ID {first['unique']} / {second['unique']}개, 최대 공백 {first['gap']} / {second['gap']}프레임.")
    doc.paragraph("Negative 출력과 최초 Track 생성 실패를 우선 확인했다. 직전 기준에서 최초 ID가 90% 이상 유지된 시나리오에서 2%p 이상 하락하면 큰 저하로 분류했다. "
                  "최고 전체 유지율과 0.5%p 이내인 후보는 고유 ID 수, 최대 공백, 시나리오별 하락, Crossing·Reappearance·Robot Moving 유지율, 기준 설정 유지, 평균 Latency의 순서로 비교했다. "
                  "0.5%p는 자동 선정을 위한 잠정 허용 범위다.")
    if stage == "final_validation":
        repeats = active[active.index.str.contains("_repeat_")]
        doc.table(["Tracker", "잠정 최종 설정"], [
            (DISPLAY[tracker], describe_config(choice["winner"]["config"]))
            for tracker, choice in state["selection"].items()
        ])
        doc.table(["Tracker", "최초 기준 ID (%)", "최종 3회 평균 ID (%)", "변화 (%p)", "반복 간 최대 편차 (%p)"], [
            (DISPLAY[tracker], fmt(active.loc[baselines[tracker], RET]), fmt(rows[RET].mean()),
             f"{rows[RET].mean() - active.loc[baselines[tracker], RET]:+.4f}", fmt(rows[RET].max() - rows[RET].min()))
            for tracker, rows in repeats.groupby("tracker", sort=False)
        ])
        doc.paragraph("최초 기준은 동일 Detection CSV를 사용한 처음 완료 실행이다. 최종 수치는 새로 실행한 세 번의 평균이다.")
        doc.table(["Tracker", "반복", "평균 Latency (평균 ± 표준편차)", "P95 (평균 ± 표준편차)", "P99 (평균 ± 표준편차)"], [
            (DISPLAY[tracker], len(rows), *(f"{rows[m].mean():.4f} ± {rows[m].std():.4f}" for m in LATENCY))
            for tracker, rows in repeats.groupby("tracker", sort=False)])
        for tracker, rows in repeats.groupby("tracker", sort=False):
            variation = rows[[RET, COV, "unique_track_count", GAP]].nunique().max() > 1
            outcome = ("반복 간 평가 결과가 달랐다. 이 실험에서 원인은 식별하지 못했다." if variation
                       else "반복 간 최초 ID 유지율, Coverage, 고유 ID 수 및 최대 공백이 일치했다.")
            doc.paragraph(f"{DISPLAY[tracker]}에서 {outcome}")
        doc.figure("14_baseline_vs_optimized.png", "최초 기준 대비 최종 설정 비교")
        doc.figure("15_repeated_stability.png", "반복 실행별 Tracking Latency")
    doc.heading("5. 한계 및 후속 실험")
    doc.paragraph("최초 ID 유지율은 최초 숫자 ID의 출력 연속성을 측정한다. 작업자 GT ID와 별도 검증 영상이 없어 동일인 추적 정확도와 다른 영상으로의 일반화 성능은 확인할 수 없다.")
    doc.paragraph(f"다음 실험은 {next_stage}이다." if next_stage else
                  "다음 단계에서는 동일 작업자를 라벨링한 별도 영상에서 Re-ID 적용 전후의 교차 및 재등장 성능을 검증한다.")
    if stage == "final_validation":
        for filename in ["14_baseline_vs_optimized.png", "15_repeated_stability.png"]:
            import shutil
            shutil.copy2(directory.parents[1] / "final_analysis" / filename, directory / filename)
    for graph in doc.graphs:
        png = directory / graph["filename"]
        with png.open("rb") as image:
            if image.read(8) != b"\x89PNG\r\n\x1a\n":
                raise RuntimeError(f"Invalid PNG: {png}")
        graph["size"] = png.stat().st_size
    doc.save(directory)
    return {"title": f"Tracking Hyperparameter Optimization – {title}", "graphs": doc.graphs}


def render_videos(replay, data_dir, source, target, video_names):
    frames = pd.read_csv(source / "frame_results.csv")
    cv2 = replay.cv2
    for name in video_names:
        output = target / name
        if output.is_file():
            continue
        output.parent.mkdir(parents=True, exist_ok=True)
        partial = output.with_suffix(".part.mp4")
        cap = cv2.VideoCapture(str(data_dir / name))
        size = (int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
        writer = cv2.VideoWriter(str(partial), cv2.VideoWriter_fourcc(*"mp4v"), cap.get(cv2.CAP_PROP_FPS), size)
        try:
            if not cap.isOpened() or not writer.isOpened():
                raise RuntimeError(f"Unable to create replay video: {name}")
            for row in frames.loc[frames.video == name].itertuples():
                ok, image = cap.read()
                if not ok:
                    raise RuntimeError(f"Video frame missing: {name} / {row.frame_index}")
                writer.write(replay.draw_tracks(image, json.loads(row.tracks)))
        finally:
            writer.release()
            cap.release()
        partial.replace(output)


def final_analysis(out, overall, scenarios, states, trackers, prior):
    directory = out / "final_analysis"
    directory.mkdir(exist_ok=True)
    overall = overall[overall.scope == "dynamic"].copy()
    repeat = overall[overall.candidate.str.contains("_repeat_")]
    base = overall[overall.candidate.str.endswith("_baseline")].set_index("tracker")
    performance = repeat.groupby("tracker")[CORE].mean().reindex(trackers)
    performance.to_csv(directory / "final_model_comparison.csv", float_format="%.12g")
    comparison = pd.concat({"baseline": base[CORE], "final_mean": performance, "delta": performance - base[CORE]}, axis=1)
    comparison.to_csv(directory / "baseline_vs_optimized.csv", float_format="%.12g")
    repetitions = repeat.groupby("tracker")[CORE].agg(["count", "mean", "std", "min", "max"])
    repetitions.to_csv(directory / "repeated_run_summary.csv", float_format="%.12g")
    dynamic = scenarios[scenarios.scope != "negative"].copy()
    dynamic["configuration"] = np.where(dynamic.candidate.str.endswith("_baseline"), "baseline", "final")
    scenario = dynamic.groupby(["tracker", "scope", "configuration"])[CORE].mean().unstack("configuration")
    scenario.to_csv(directory / "scenario_comparison.csv", float_format="%.12g")
    select_rows, history = [], []
    for tracker, row in base.iterrows():
        history.append(dict(stage="initial_baseline", tracker=tracker, retention=row[RET]))
    stages = list(dict.fromkeys(row["stage"] for row in prior))
    for stage in stages:
        history.extend({k: row[k] for k in ["stage", "tracker", "retention"]} for row in prior if row["stage"] == stage)
    for key, state in states.items():
        if key == "final_validation":
            continue
        for tracker, picked in state.get("selection", {}).items():
            winner, runner = picked["winner"], picked["runner_up"]
            history.append(dict(stage=key, tracker=tracker, retention=winner["retention"]))
            for label, result in [("provisional", winner), ("runner_up", runner)]:
                select_rows.append(dict(stage=key, tracker=tracker, rank=label, candidate=result["key"],
                                        retention=result["retention"], **result["config"]))
    for tracker, row in performance.iterrows():
        history.append(dict(stage="final_validation_mean", tracker=tracker, retention=row[RET]))
    history = pd.DataFrame(history)
    history.to_csv(directory / "optimization_history.csv", index=False, float_format="%.12g")
    pd.DataFrame(select_rows).to_csv(directory / "parameter_selection.csv", index=False, float_format="%.12g")
    fig, ax = plt.subplots(figsize=(8, 4))
    positions = np.arange(len(trackers))
    ax.bar(positions - .17, base.loc[trackers, RET], width=.34, label="Initial baseline", color="#315a89")
    ax.bar(positions + .17, performance.loc[trackers, RET], width=.34, label="Final repeat mean", color="#267963")
    ax.set_xticks(positions, [DISPLAY[t] for t in trackers])
    ax.set_ylabel("Initial ID Retention (%)")
    ax.legend()
    save(fig, directory / "14_baseline_vs_optimized.png")
    fig, axs = plt.subplots(1, 3, figsize=(12, 3.7), sharex=True)
    for axis, metric, title in zip(axs, LATENCY, ["Mean", "P95", "P99"]):
        for tracker in trackers:
            axis.plot([1, 2, 3], repeat.loc[repeat.tracker == tracker, metric], "o-", label=DISPLAY[tracker])
        axis.set(title=title, xlabel="Repeat", ylabel="ms/frame", xticks=[1, 2, 3])
    axs[-1].legend()
    save(fig, directory / "15_repeated_stability.png")
    fig, ax = plt.subplots(figsize=(10, 4.5))
    steps = list(dict.fromkeys(history.stage))
    for tracker, data in history.groupby("tracker", sort=False):
        ax.plot([steps.index(v) for v in data.stage], data.retention, "o-", label=DISPLAY[tracker])
    ax.set_xticks(range(len(steps)), steps, rotation=30, ha="right", fontsize=8)
    ax.set_ylabel("Initial ID Retention (%)")
    ax.legend()
    save(fig, directory / "16_optimization_progress.png")


def write_publication_index(out, publication):
    links, missing = ["# Confluence 실험 문서"], ["# Confluence 게시 실패 및 미완료"]
    for record in publication.values():
        if record["url"]:
            links.append(f"- [{record['title']}]({record['url']}) ({record['status']})")
        if not record["published"]:
            missing.append(f"- {record['title']} ({record['status']}) — {record['error'] or '검증 미완료'}")
    if len(missing) == 1:
        missing.append("모든 실험 문서의 게시 검증을 완료했다.")
    for name, lines in [("confluence_links.md", links), ("confluence_incomplete.md", missing)]:
        (out / name).write_text("\n\n".join(lines) + "\n", encoding="utf-8")


def write_final_report(out, states):
    work = out / "experiment_results" / "final_validation" / "REPORT.md"
    if states.get("final_validation", {}).get("status") == "complete" and work.is_file():
        content = work.read_text(encoding="utf-8")
        content = re.sub(r"\]\(([^/()]+\.png)\)", r"](experiment_results/final_validation/\1)", content)
    else:
        content = "최종 반복 검증 결과를 확보할 수 없었다.\n"
    status = ["## 실험 이력", "", "기존 순차 탐색은 Track Buffer, Matching Threshold, Track High Threshold, "
              "New Track Threshold, Fuse Score 및 Low Confidence Association 순서로 수행되었다. "
              "각 실행의 설정·프레임 검증 결과는 optimization_manifest.json에 있다.", ""]
    history_path = out / "final_analysis/optimization_history.csv"
    if history_path.is_file():
        history = pd.read_csv(history_path)
        values = history.pivot(index="stage", columns="tracker", values="retention").reindex(history.stage.unique())
        status.extend(["| 단계 | ByteTrack (%) | FastTracker (%) | Deep OC-SORT (%) |",
                       "| --- | --- | --- | --- |",
                       *["| " + " | ".join([stage] + [fmt(row[tracker]) for tracker in DISPLAY]) + " |"
                         for stage, row in values.iterrows()], ""])
    for stage, state in states.items():
        status.append(f"- {stage} · {state['status']}. {state.get('error', '')}")
        for tracker, pick in state.get("selection", {}).items():
            if stage != "final_validation":
                status.append(f"  - {DISPLAY[tracker]} {pick['winner']['key']} ({pick['winner']['retention']:.4f}%), "
                              f"차선 {pick['runner_up']['key']} ({pick['runner_up']['retention']:.4f}%)")
    (out / "FINAL_REPORT.md").write_text("# Person Tracking 최종 검증\n\n" + content + "\n" +
        "\n".join(status) + "\n\n![단계별 최초 ID 유지율](final_analysis/16_optimization_progress.png)\n"
        "\n[Confluence 게시 상태](confluence_links.md)\n", encoding="utf-8")
    (out / "README.md").write_text(
        "# Person Tracking 최적화 결과\n\n"
        "`experiment_results/`의 REPORT.md, CSV, PNG 및 매니페스트에서 후보와 비교 기준을 확인할 수 있다. "
        "`final_configs/`와 `final_analysis/`에는 잠정 최종 설정과 최초 기준 대비 결과가 있다. "
        "영상 원본 경로는 실험 매니페스트에 기록했다. 각 ZIP은 프로젝트의 `tmp/`에 저장한다.\n\n"
        "`python experiments/tracking/optimize_remaining.py --resume`으로 재개한다. "
        "`--analyze-only`는 신규 실행 없이 보존된 결과를 분석한다. "
        "REST 자동 게시에는 기존 CONFLUENCE_EMAIL과 CONFLUENCE_API_TOKEN 환경 변수를 사용한다. "
        "인증을 복구한 후 `--resume --retry-publication`으로 미완료 문서를 다시 처리할 수 있다. "
        "MCP 연동에서는 `--mcp-step`으로 보고서 단위로 넘기고 `--publication-result`로 검증 결과를 기록한다.\n",
        encoding="utf-8")


def publish_rest(directory, current):
    import requests

    email = os.getenv("CONFLUENCE_EMAIL")
    token = os.getenv("CONFLUENCE_API_TOKEN")
    result = dict(page_id=current["page_id"], url=current["url"], attachments=current["attachments"],
                  status="failed", verification={})
    if not email or not token:
        return dict(result, error="Confluence REST 인증 환경 변수가 없다. 로컬 보고서와 PNG에서 MCP로 재시도할 수 있다.")
    session = requests.Session()
    session.auth = (email, token)
    session.headers["Accept"] = "application/json"
    def api(method, route, **kwargs):
        response = session.request(method, SITE + route, timeout=30, **kwargs)
        if not response.ok:
            raise RuntimeError(f"Confluence {method} HTTP {response.status_code}")
        return response
    def matches():
        pages = api("GET", "/wiki/api/v2/pages", params={"space-id": SPACE, "title": current["title"]}).json()["results"]
        return [p for p in pages if p["title"] == current["title"]]
    try:
        previous = matches()
        if previous and (len(previous) != 1 or previous[0]["id"] != result["page_id"]):
            return dict(result, status="existing_unverified", page_id=previous[0]["id"],
                        url=f"{SITE}/wiki/spaces/PORYGON/pages/{previous[0]['id']}",
                        error="기존 페이지가 있다. 기존 본문과 첨부를 검증한 후 상태를 기록한다.")
        body = (directory / "confluence_body.html").read_text(encoding="utf-8")
        if not previous:
            page = api("POST", "/wiki/api/v2/pages", json={"spaceId": SPACE, "status": "current", "title": current["title"],
                "parentId": PARENT, "body": {"representation": "storage", "value": body}}).json()
            result.update(page_id=page["id"], url=f"{SITE}/wiki/spaces/PORYGON/pages/{page['id']}")
        page_id = result["page_id"]
        attachments_route = f"/wiki/rest/api/content/{page_id}/child/attachment"
        existing = {a["title"]: a for a in api("GET", attachments_route, params={"limit": 100}).json()["results"]}
        result["attachments"] = []
        graphs = json.loads((directory / "experiment_manifest.json").read_text(encoding="utf-8"))["graphs"]
        for graph in graphs:
            name = graph["filename"]
            if name not in existing:
                with (directory / name).open("rb") as image:
                    uploaded = api("POST", attachments_route, headers={"X-Atlassian-Token": "no-check"},
                                   files={"file": (name, image, "image/png")}).json()["results"][0]
            else:
                uploaded = existing[name]
            result["attachments"].append(dict(filename=name, id=uploaded["id"]))
            body = body.replace(f"<!-- PNG:{name} -->",
                f'<ac:image ac:alt="{html.escape(graph["alt"], quote=True)}"><ri:attachment ri:filename="{html.escape(name)}" /></ac:image>')
        route = f"/wiki/api/v2/pages/{page_id}"
        page = api("GET", route).json()
        api("PUT", route, json={"id": page_id, "status": "current", "title": current["title"],
                               "version": {"number": page["version"]["number"] + 1, "message": "실험 그래프 삽입"},
                               "body": {"representation": "storage", "value": body}})
        verify = api("GET", f"/wiki/rest/api/content/{page_id}", params={"expand": "body.storage,body.view"}).json()
        attachments = {a["title"]: a for a in api("GET", attachments_route, params={"limit": 100}).json()["results"]}
        storage = verify["body"]["storage"]["value"]
        rendered = verify["body"]["view"]["value"]
        result["verification"] = dict(page_exists=verify["id"] == page_id, correct_parent=page["parentId"] == PARENT,
            unique_title=len(matches()) == 1, png_attachments=all(
                a["filename"] in attachments and attachments[a["filename"]]["metadata"]["mediaType"] == "image/png"
                for a in result["attachments"]),
            inline_images=all(f'ri:filename="{a["filename"]}"' in storage and a["filename"] in rendered for a in result["attachments"]))
        result.update(status="attempted", error=None if all(result["verification"].values()) else "게시 검증 일부 실패")
    except (RuntimeError, ValueError, KeyError, requests.RequestException) as error:
        result["error"] = str(error) if type(error) is RuntimeError else f"Confluence request failed ({type(error).__name__})"
    return result
