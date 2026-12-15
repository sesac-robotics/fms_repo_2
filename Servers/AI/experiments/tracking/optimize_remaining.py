"""Replay the fixed detections and document each remaining tracking experiment."""

import argparse
import contextlib
import hashlib
import itertools
import json
import shutil
import traceback
import zipfile
from collections import Counter
from pathlib import Path
from unittest.mock import patch

import numpy as np
import pandas as pd
import yaml

import analyze_tuning as metrics
import evaluate_tracking as replay
from tune_new_track_thresh import analyze_creation_delay
import optimization_reports as reports


ROOT = Path(__file__).resolve().parents[2]
TUNING = ROOT / "results/tracking/tuning"
OUT = TUNING / "final_optimization"
ZIP_DIR = ROOT / "tmp"
DETECTION = ROOT / "results/detection/deimv2-pico_imgsz480_conf0.15_20261125_062815/frame_results.csv"
DATA = ROOT / "data/test_dataset"
HISTORY = ["track_buffer", "match_thresh", "track_high_thresh", "new_track_thresh", "fuse_score", "use_byte", "delta_t"]
TRACKERS = ["bytetrack", "fasttrack", "deepocsort"]
FRAMES = dict(zip(metrics.SCENARIOS + ["negative"], (545, 337, 368, 503, 504, 507, 822)))
STAGES = {
    "delta_t": ("Delta T", [], "관측 간격을 바꾸면 OCM에서 사용하는 이동 방향이 달라진다."),
    "inertia": ("Inertia", [], "OCM 방향 일관성 비용의 가중치를 조정한다. delta_t는 3으로 고정한다."),
    "gmc": ("GMC Ablation", ["inertia"], "희소 옵티컬 플로로 인접 프레임의 전역 변환을 추정하고 Track 상태 좌표에 적용한다."),
    "delta_t_inertia_interaction": ("Delta T & Inertia Interaction", ["inertia", "gmc"], "관측 간격과 방향 일관성 비용 가중치를 함께 바꿔 조합의 영향을 비교한다."),
    "occ_reappear_window": ("Occlusion Reappearance Window", [], "최근 가려진 Lost Track을 재연결할 수 있는 기간을 프레임 단위로 조정한다."),
    "enlarge_bbox_occ": ("Enlarge BBox Occlusion", ["occ_reappear_window"], "가림을 처음 감지하면 Kalman 상태의 바운딩 박스 높이에 배율을 한 번 적용한다."),
    "occ_cover_thresh": ("Occlusion Cover Threshold", ["enlarge_bbox_occ"], "다른 활성 Track에 가려진 면적 비율이 이 기준을 초과하면 가림으로 판정한다."),
    "final_parameter_combination": ("Final Parameter Combination", ["delta_t_inertia_interaction", "occ_cover_thresh"], "Deep OC-SORT와 FastTracker의 상위 조합을 비교하고, ByteTrack에서 점수 융합을 끈 상태로 매칭 비용 임계값을 재검증한다."),
    "final_validation": ("Final Validation & Summary", ["final_parameter_combination"], "최초 기본 설정과 비교하고 동일한 영상에서 최종 조합을 Tracker별로 세 번 새로 실행한다."),
}
RET = "initial_id_retention_percent"
COV = "tracking_coverage_percent"
GAP = "max_target_gap_frames"


def load(path):
    return json.loads(path.read_text(encoding="utf-8"))


def write(path, obj):
    path.parent.mkdir(parents=True, exist_ok=True)
    pending = path.with_suffix(path.suffix + ".part")
    pending.write_text(json.dumps(obj, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    pending.replace(path)


def signature(config):
    return json.dumps(config, sort_keys=True)


def candidate(key, config, **options):
    return dict(key=key, tracker=config["tracker_type"], config=config, **options)


def configs_equal(actual, expected):
    return signature(actual) == signature(expected)


def source_config(path):
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def check(condition, message):
    if not condition:
        raise RuntimeError(message)


class Pipeline:
    def __init__(self, args):
        self.args = args
        self.manifest_path = OUT / "optimization_manifest.json"
        self.publication_path = OUT / "confluence_manifest.json"
        self.manifest = load(self.manifest_path) if self.manifest_path.exists() else {}
        self.publication = load(self.publication_path) if self.publication_path.exists() else {}
        for key, (title, _, _) in STAGES.items():
            self.publication.setdefault(key, reports.publication_record(key, title))
        self.videos = replay.load_detections(DETECTION)
        self.reference = pd.DataFrame(
            (name, row["frame_index"], len(row["detections"]))
            for name, rows in self.videos.items() for row in rows
        )
        self.reference.columns = ["video", "frame_index", "reference_detections"]
        check(len(self.videos) == 7, "Expected exactly seven replay videos")
        check(Counter({metrics.get_scenario(k): len(v) for k, v in self.videos.items()}) == FRAMES,
              "Frame counts differ from the approved replay dataset")
        for name, rows in self.videos.items():
            check([r["frame_index"] for r in rows] == list(range(len(rows))), f"Non-contiguous reference: {name}")
            check((DATA / name).is_file(), f"Missing video: {name}")
        digest = hashlib.sha256(DETECTION.read_bytes()).hexdigest()
        check(self.manifest.get("detection_sha256", digest) == digest, "Detection CSV changed since prior run")
        self.manifest.update(detection_csv=str(DETECTION), detection_sha256=digest, dataset=str(DATA))
        self.states = self.manifest.setdefault("experiments", {})
        self.cache = {}
        self.audit = []
        self.load_history()
        for state in self.states.values():
            if state.get("status") == "complete":
                for run in state["runs"]:
                    if not run.get("fresh"):
                        self.cache.setdefault(signature(run["config"]), Path(run["source"]))
        self.inspect_tracker_support()

    def inspect_tracker_support(self):
        import inspect
        import ultralytics
        from ultralytics.trackers.utils.gmc import GMC

        check(ultralytics.__version__ == "8.4.218", "Unexpected Ultralytics version")
        fast = replay.create_tracker(self.start["fasttrack"])
        fast_source = Path(inspect.getfile(type(fast)))
        fast_yaml = Path(ultralytics.__file__).parent / "cfg/trackers/fasttrack.yaml"
        deep = replay.create_tracker(self.start["deepocsort"])
        deep_source = Path(inspect.getfile(type(deep)))
        gmc_source = Path(inspect.getfile(GMC))
        assets = [fast_source, fast_yaml, deep_source, gmc_source, Path(replay.__file__)]
        installed = source_config(fast_yaml)
        source = fast_source.read_text(encoding="utf-8")
        for name in ["enlarge_bbox_occ", "occ_cover_thresh", "occ_reappear_window"]:
            check(name in installed and source.count(f"self.{name}") >= 2 and
                  getattr(fast, name) == self.start["fasttrack"][name], f"Tracker does not apply {name}")
        check("self.gmc.apply(img," in deep_source.read_text(encoding="utf-8"), "Missing Deep OC-SORT GMC frame path")
        current = {str(path): hashlib.sha256(path.read_bytes()).hexdigest() for path in assets}
        check(self.manifest.get("implementation_sha256", current) == current, "Replay or tracker code changed")
        self.manifest["implementation_sha256"] = current
        self.manifest["ultralytics"] = ultralytics.__version__

    def load_history(self):
        self.prior = {}
        self.history_runs = {}
        for stage in HISTORY:
            doc = load(TUNING / stage / "tuning_manifest.json")
            self.prior[stage] = doc
            self.history_runs[stage] = {}
            for entry in doc["runs"]:
                try:
                    folder = ROOT / entry["result_dir"]
                    config = load(folder / "config.json")["tracker_config"]
                    yaml_path = ROOT / entry["config_path"]
                    check(configs_equal(config, source_config(yaml_path)), "Manifest YAML and run config differ")
                    check(configs_equal(config, entry.get("tracker_config", config)), "Manifest and run config differ")
                    self.validate(folder, config)
                    self.cache.setdefault(signature(config), folder)
                    self.history_runs[stage][signature(config)] = folder
                    self.audit.append(dict(stage=stage, run=str(folder), status="verified"))
                except (OSError, ValueError, RuntimeError, KeyError) as error:
                    self.audit.append(dict(stage=stage, run=entry.get("result_dir"), status="excluded", error=str(error)))
        self.manifest["previous_run_audit"] = self.audit
        self.start = {}
        self.original = {}
        common = dict(match_thresh=.90, track_low_thresh=.10, new_track_thresh=.70)
        for tracker, buffer, high, fuse in zip(TRACKERS, [30, 30, 60], [.40, .40, .30], [False, True, True]):
            vanilla = source_config(ROOT / "experiments/tracking/configs" / f"{tracker}.yaml")
            self.start[tracker] = {**vanilla, **common, "track_buffer": buffer, "track_high_thresh": high, "fuse_score": fuse}
            check(signature(self.start[tracker]) in self.cache, f"Provisional setting unverified for {tracker}")
            for folder in sorted((ROOT / "results/tracking").glob(f"{tracker}_pico480_*")):
                try:
                    self.validate(folder, vanilla)
                except (OSError, ValueError, RuntimeError, KeyError):
                    continue
                self.original[tracker] = (vanilla, folder)
                break
            check(tracker in self.original, f"Initial baseline missing for {tracker}")

    def previous_selections(self):
        rows = []
        for tracker in TRACKERS:
            config = dict(self.original[tracker][0])
            for stage in HISTORY[:-1]:
                if stage == "use_byte" and tracker != "deepocsort":
                    continue
                config[stage] = self.start[tracker][stage]
                folder = self.history_runs[stage].get(signature(config))
                check(folder is not None, f"Missing historically selected configuration: {stage} / {tracker}")
                csv_path = TUNING / stage / "analysis/overall_summary.csv"
                table = pd.read_csv(csv_path)
                selected = table[(table.tracker == tracker) & (table.scope == "dynamic") &
                                 (table[stage] == config[stage])]
                check(len(selected) == 1, f"Historical candidate is ambiguous: {stage} / {tracker}")
                entry = {"result_dir": folder, "tracker": tracker, "track_buffer": config["track_buffer"]}
                dynamic = metrics.analyze_run(entry, self.reference)[0][0]
                actual = selected.iloc[0]
                for metric in ["total_frames", "tracked_frames", "initial_id_frames", RET, COV, "unique_track_count"]:
                    check(np.isclose(dynamic[metric], actual[metric], atol=1e-7, rtol=0),
                          f"Historical CSV differs from raw replay: {stage} / {tracker} / {metric}")
                rows.append(dict(stage=stage, tracker=tracker, retention=dynamic[RET],
                                 parameter=stage, value=config[stage], csv=str(csv_path), run=str(folder)))
        return rows

    def validate(self, folder, config):
        meta = load(folder / "config.json")
        check(Path(meta["detection_csv"]).resolve() == DETECTION, f"Different detections: {folder}")
        check(meta["ultralytics_version"] == "8.4.218", f"Different tracker version: {folder}")
        check(meta["scenario"] == "all" and meta["total_videos"] == 7, f"Different dataset scope: {folder}")
        check(configs_equal(meta["tracker_config"], config) and not config.get("with_reid", False),
              f"Invalid config or Re-ID enabled: {folder}")
        frames = pd.read_csv(folder / "frame_results.csv")
        metrics.validate_reference(frames, self.reference)
        check((frames["tracking_ms"] >= 0).all() and np.isfinite(frames["tracking_ms"]).all(),
              f"Invalid timings: {folder}")
        for _, rows in frames.groupby("video", sort=False):
            check(rows["frame_index"].tolist() == list(range(len(rows))), f"Invalid frame order: {folder}")
        check((folder / "video_summary.csv").is_file(), f"Missing video summary: {folder}")

    def save(self):
        write(self.manifest_path, self.manifest)
        write(self.publication_path, self.publication)

    def run(self, stage, item):
        config, key = item["config"], item["key"]
        directory = OUT / "experiment_results" / stage
        run_dir = directory / "runs" / key
        yaml_path = directory / "configs" / f"{key}.yaml"
        yaml_path.parent.mkdir(parents=True, exist_ok=True)
        if yaml_path.exists():
            check(configs_equal(config, source_config(yaml_path)), f"Saved YAML changed: {yaml_path}")
        else:
            yaml_path.write_text(yaml.safe_dump(config, sort_keys=False), encoding="utf-8")
        source = item.get("source")
        if run_dir.is_dir():
            source = run_dir
        if source is None and not item.get("fresh"):
            source = self.cache.get(signature(config))
        if source is not None:
            self.validate(source, config)
        else:
            check(not self.args.analyze_only, f"Missing existing run for {key}")
            self.measure(stage, run_dir, config)
            source = run_dir
        if not item.get("fresh"):
            self.cache[signature(config)] = source
        return dict(item, source=str(source), yaml=str(yaml_path), reused=source != run_dir)

    def measure(self, stage, run_dir, config):
        partial = run_dir.with_name(run_dir.name + ".incomplete")
        if partial.exists():
            partial.rename(partial.with_name(f"{partial.name}.{pd.Timestamp.now().value}"))
        partial.mkdir(parents=True)
        log = OUT / "logs" / f"{stage}_{run_dir.name}.log"
        log.parent.mkdir(parents=True, exist_ok=True)
        all_frames, summaries = [], []
        gmc_stats = {}
        for name, rows in sorted(self.videos.items()):
            with log.open("a", encoding="utf-8") as log_file, contextlib.redirect_stdout(log_file):
                if config.get("gmc_method") == "sparseOptFlow":
                    from ultralytics.trackers.utils.gmc import GMC

                    original = GMC.apply
                    warps = []

                    def observed(instance, image, detections=None):
                        check(image is not None and image.ndim == 3 and image.size, "GMC received an invalid image")
                        result = original(instance, image, detections)
                        warps.append(result)
                        return result

                    with patch.object(GMC, "apply", observed):
                        frames, summary = replay.evaluate_video(name, rows, DATA, partial, config, self.args.save_video)
                    check(len(warps) == len(rows), f"GMC did not receive every frame: {name}")
                    gmc_stats[name] = dict(calls=len(warps), non_identity=sum(
                        not np.allclose(warp, np.eye(2, 3)) for warp in warps))
                else:
                    frames, summary = replay.evaluate_video(name, rows, DATA, partial, config, self.args.save_video)
            all_frames.extend(frames)
            summaries.append(summary)
        write(partial / "config.json", dict(tracker=config["tracker_type"], tracker_config=config,
              detection_csv=str(DETECTION), ultralytics_version="8.4.218", scenario="all",
              total_videos=len(self.videos), gmc_frame_checks=gmc_stats))
        replay.write_csv(partial / "frame_results.csv", all_frames)
        replay.write_csv(partial / "video_summary.csv", summaries)
        self.validate(partial, config)
        if gmc_stats:
            check(sum(v["non_identity"] for v in gmc_stats.values()) > 0, "GMC never produced a non-identity warp")
        partial.rename(run_dir)

    def selected(self, key, tracker=None):
        values = self.states[key]["selection"]
        return values[tracker or next(iter(values))]

    def candidates(self, stage):
        deep, fast, byte = (self.start[k] for k in ["deepocsort", "fasttrack", "bytetrack"])
        if stage == "delta_t":
            return [candidate(f"delta_t_{r['delta_t']}", r["tracker_config"],
                              source=Path(r["result_dir"])) for r in self.prior[stage]["runs"]], {"deepocsort": "delta_t_3"}
        if stage == "inertia":
            items = [candidate(f"inertia_{v:.2f}", {**deep, "inertia": v}) for v in [.10, .20, .30, .40]]
            return items, {"deepocsort": "inertia_0.20"}
        if stage == "gmc":
            deep = self.selected("inertia")["winner"]["config"]
            return [candidate(v, {**deep, "gmc_method": v}) for v in ["none", "sparseOptFlow"]], {"deepocsort": "none"}
        if stage == "delta_t_inertia_interaction":
            base = self.selected("gmc")["winner"]["config"]
            ranked = self.selected("inertia")
            weights = sorted({ranked[x]["config"]["inertia"] for x in ["winner", "runner_up"]})
            items = [candidate(f"delta_{d}_inertia_{w:.2f}", {**base, "delta_t": d, "inertia": w})
                     for d, w in itertools.product([1, 3, 5], weights)]
            return items, {"deepocsort": f"delta_3_inertia_{base['inertia']:.2f}"}
        if stage in ("occ_reappear_window", "enlarge_bbox_occ", "occ_cover_thresh"):
            options = {
                "occ_reappear_window": [20, 40, 60, 90],
                "enlarge_bbox_occ": [1.00, 1.10, 1.20, 1.30],
                "occ_cover_thresh": [.50, .60, .70, .80],
            }
            if STAGES[stage][1]:
                fast = self.selected(STAGES[stage][1][0])["winner"]["config"]
            items = [candidate(f"{stage}_{v:g}", {**fast, stage: v}) for v in options[stage]]
            return items, {"fasttrack": f"{stage}_{fast[stage]:g}"}
        if stage == "final_parameter_combination":
            items = [candidate(f"byte_match_{v:.2f}", {**byte, "match_thresh": v}) for v in [.70, .80, .90]]
            base = self.selected("delta_t_inertia_interaction")["winner"]["config"]
            alt_gmc = self.selected("gmc")["runner_up"]["config"]["gmc_method"]
            ranked = self.selected("inertia")
            deep_candidates = [base]
            deep_candidates.extend({**base, "delta_t": d, "inertia": ranked[w]["config"]["inertia"]}
                                   for d, w in itertools.product([1, 3, 5], ["winner", "runner_up"]))
            deep_candidates.extend([{**base, "gmc_method": alt_gmc}, deep])
            fast_base = self.selected("occ_cover_thresh")["winner"]["config"]
            fast_candidates = [fast_base]
            changes = {p: self.selected(p)["runner_up"]["config"][p]
                       for p in ["occ_reappear_window", "enlarge_bbox_occ", "occ_cover_thresh"]}
            fast_candidates.extend({**fast_base, p: v} for p, v in changes.items())
            fast_candidates.extend([{**fast_base, **changes}, fast])
            for tracker, configs in [("deepocsort", deep_candidates), ("fasttrack", fast_candidates)]:
                for index, config in enumerate({signature(c): c for c in configs}.values(), 1):
                    items.append(candidate(f"{tracker}_{index}", config))
            return items, {"bytetrack": "byte_match_0.90", "deepocsort": "deepocsort_1", "fasttrack": "fasttrack_1"}
        items = []
        for tracker in TRACKERS:
            winner = self.selected("final_parameter_combination", tracker)["winner"]["config"]
            config, folder = self.original[tracker]
            items.append(candidate(f"{tracker}_baseline", config, source=folder, group="initial baseline"))
            items.extend(candidate(f"{tracker}_repeat_{i}", winner, fresh=True, group="provisional final")
                         for i in range(1, 4))
        return items, {name: f"{name}_baseline" for name in TRACKERS}

    def analyze(self, stage, runs):
        overall, scenarios, videos = [], [], []
        for run in runs:
            name = run["key"]
            config = run["config"]
            source = Path(run["source"])
            entry = {"result_dir": source, "tracker": run["tracker"], "track_buffer": config["track_buffer"]}
            groups = metrics.analyze_run(entry, self.reference)
            delays = analyze_creation_delay(source)
            for aggregates, destination in zip(groups, [overall, scenarios, videos]):
                for row in aggregates:
                    scope = row["scope"]
                    selected = [
                        delay for video, delay in delays.items()
                        if (row.get("video") == video if "video" in row else
                            (delay["scenario"] != "negative" if scope == "dynamic" else delay["scenario"] == scope))
                    ]
                    row["initial_creation_failures"] = sum(d["creation_failed"] for d in selected)
                    row["initial_creation_no_detection"] = sum(not d["creation_eligible"] for d in selected)
                    observed = [d["initial_track_creation_delay_frames"] for d in selected if d["creation_success"]]
                    row["initial_creation_delay_mean_frames"] = np.mean(observed) if observed else np.nan
                    row.update(candidate=name, **{k: v for k, v in config.items() if k != "track_buffer"})
                    destination.append(row)
            dynamic, negative = groups[0]
            scenario_dynamic = [r for r in groups[1] if r["scope"] != "negative"]
            check(dynamic["total_frames"] == 2764 and negative["total_frames"] == 822, "Invalid aggregate scope")
            for metric in ("total_frames", "initial_id_frames", "tracked_frames", "unique_track_count"):
                check(dynamic[metric] == sum(row[metric] for row in scenario_dynamic), f"Aggregation mismatch: {metric}")
        tables = [pd.DataFrame(rows) for rows in (overall, scenarios, videos)]
        folder = OUT / "experiment_results" / stage
        names = ["overall_summary.csv", "scenario_comparison.csv", "video_comparison.csv"]
        for df, name in zip(tables, names):
            df.to_csv(folder / name, index=False, float_format="%.12g")
        return tuple(pd.read_csv(folder / name) for name in names)

    def rank(self, stage, runs, totals, scenarios, baselines):
        if stage == "final_validation":
            return self.states["final_parameter_combination"]["selection"]
        totals = totals.set_index(["candidate", "scope"])
        runs = {r["key"]: r for r in runs}
        selection = {}
        for tracker, baseline in baselines.items():
            candidates = []
            base = scenarios[(scenarios.candidate == baseline) & (scenarios.scope != "negative")].set_index("scope")
            base_ret = totals.loc[(baseline, "dynamic"), RET]
            for key, run in runs.items():
                if run["tracker"] != tracker:
                    continue
                row = totals.loc[(key, "dynamic")]
                scopes = scenarios[(scenarios.candidate == key) & (scenarios.scope != "negative")].set_index("scope")
                drops = (base[RET] - scopes[RET]).clip(lower=0)
                severe = drops[(drops >= 2) & (base[RET] >= 90)]
                negatives = int(totals.loc[(key, "negative"), "tracked_frames"])
                priority = scopes.loc[["crossing", "reappearance", "robot_moving"], RET]
                candidates.append(dict(
                    key=key, config=run["config"], retention=float(row[RET]), change_pp=float(row[RET] - base_ret),
                    negative_tracked_frames=negatives, creation_failed=int(row.initial_creation_failures),
                    severe_regressions={s: float(v) for s, v in severe.items()}, unique=int(row.unique_track_count),
                    gap=int(row[GAP]), priority_scenarios={s: float(v) for s, v in priority.items()},
                    worst_scenario_drop=float(drops.max()), mean_ms=float(row.avg_tracking_ms)))
            ranked = []
            while candidates:
                safe = min((v["creation_failed"] + v["negative_tracked_frames"], len(v["severe_regressions"])) for v in candidates)
                pool = [v for v in candidates if (v["creation_failed"] + v["negative_tracked_frames"],
                        len(v["severe_regressions"])) == safe]
                best = max(v["retention"] for v in pool)
                pool = [v for v in pool if best - v["retention"] <= .5000001]
                chosen = min(pool, key=lambda v: (
                    v["unique"], v["gap"], v["worst_scenario_drop"], -sum(v["priority_scenarios"].values()),
                    v["key"] != baseline, v["mean_ms"], v["key"]))
                if stage == "delta_t" and not ranked:
                    chosen = next(v for v in pool if v["key"] == baseline)
                ranked.append(chosen)
                candidates.remove(chosen)
            selection[tracker] = dict(baseline=baseline, winner=ranked[0], runner_up=ranked[1], ranking=ranked)
        return selection

    def preserve_videos(self, stage, runs, selection, totals, scenarios, baselines):
        if stage == "delta_t":
            return
        by_key = {r["key"]: r for r in runs}
        selected = [s["winner"]["key"] for s in selection.values()]
        dynamic = totals[totals.scope == "dynamic"].set_index("candidate")
        scenario = reports.scenario_values(scenarios, RET, dynamic.index)
        for item in runs:
            key = item["key"]
            base = baselines[item["tracker"]]
            notable = (abs(dynamic.loc[key, RET] - dynamic.loc[base, RET]) >= .5
                       or (scenario[key] - scenario[base]).abs().max() >= 2
                       or abs(dynamic.loc[key, GAP] - dynamic.loc[base, GAP]) >= 20)
            if (stage == "final_validation" and key.endswith("repeat_1")) or (stage != "final_validation" and notable):
                selected.append(key)
        for key in sorted(set(selected).intersection(by_key)):
            item = by_key[key]
            if item.get("group") == "initial baseline":
                continue
            source = Path(item["source"])
            video_dir = source / "videos"
            if not all((video_dir / name).is_file() for name in self.videos):
                video_dir = OUT / "experiment_results" / stage / "review_videos" / key
                reports.render_videos(replay, DATA, source, video_dir, self.videos)
            item["videos"] = str(video_dir)

    def execute(self, stage):
        dependencies = STAGES[stage][1]
        if any(self.states.get(item, {}).get("status") != "complete" for item in dependencies):
            self.states[stage] = dict(status="skipped", error="필수 선행 실험 미완료")
            self.publication[stage]["error"] = self.states[stage]["error"]
            self.save()
            return
        state = self.states.setdefault(stage, {})
        items, baselines = self.candidates(stage)
        runs = [self.run(stage, item) for item in items]
        totals, scenarios, _ = self.analyze(stage, runs)
        selection = self.rank(stage, runs, totals, scenarios, baselines)
        state.update(status="complete", runs=runs, baselines=baselines, selection=selection)
        state.pop("error", None)
        if not self.args.analyze_only:
            self.preserve_videos(stage, runs, selection, totals, scenarios, baselines)
        directory = OUT / "experiment_results" / stage
        if stage == "delta_t":
            for png in (TUNING / stage / "analysis").glob("*.png"):
                shutil.copy2(png, directory / png.name)
        if stage == "final_validation":
            prior = self.previous_selections()
            self.manifest["previous_selections"] = prior
            reports.final_analysis(OUT, totals, scenarios, self.states, TRACKERS, prior)
        if stage == "final_parameter_combination":
            configs = OUT / "final_configs"
            configs.mkdir(exist_ok=True)
            for tracker, result in selection.items():
                (configs / f"{tracker}.yaml").write_text(yaml.safe_dump(result["winner"]["config"], sort_keys=False), encoding="utf-8")
        stage_info = STAGES[stage]
        next_stage = next(itertools.islice(STAGES, list(STAGES).index(stage) + 1, None), None)
        stage_manifest = reports.write_report(directory, stage, stage_info, state, totals, scenarios, baselines,
                                              STAGES[next_stage][0] if next_stage else None)
        write(directory / "experiment_manifest.json", dict(state, **stage_manifest))
        self.publication[stage]["verification"]["csv_match"] = True
        self.publication[stage]["markdown"] = str((directory / "REPORT.md").relative_to(OUT))
        self.save()

    def publication_result(self, stage, record):
        current = self.publication[stage]
        current.update({k: v for k, v in record.items() if k in {"page_id", "url", "attachments", "error", "status"}})
        current["verification"].update(record.get("verification", {}))
        current["published"] = bool(
            current["page_id"] and current["attachments"] and all(current["verification"].values()))
        if current["published"]:
            current.update(status="verified", error=None)
        self.save()

    def pack(self, stage=None):
        ZIP_DIR.mkdir(parents=True, exist_ok=True)
        if stage:
            folder = OUT / "experiment_results" / stage
            target = ZIP_DIR / f"{'delta_t_verified' if stage == 'delta_t' else stage}_analysis.zip"
            publication = folder / "confluence_publication.json"
            write(publication, self.publication[stage])
            files = list(folder.rglob("*"))
            for run in self.states[stage]["runs"]:
                for name in ["config.json", "frame_results.csv", "video_summary.csv"]:
                    src = Path(run["source"]) / name
                    if not src.is_relative_to(folder):
                        files.append((src, f"reused_runs/{run['key']}/{name}"))
        else:
            folder = OUT
            target = ZIP_DIR / "final_tracking_optimization.zip"
            files = list(OUT.rglob("*"))
            for stage_key, state in self.states.items():
                for run in state.get("runs", []):
                    for name in ["config.json", "frame_results.csv", "video_summary.csv"]:
                        src = Path(run["source"]) / name
                        if not src.is_relative_to(OUT):
                            files.append((src, f"reused_runs/{stage_key}/{run['key']}/{name}"))
        pending = target.with_suffix(".part")
        with zipfile.ZipFile(pending, "w", zipfile.ZIP_DEFLATED) as zipped:
            for item in sorted(files, key=str):
                path, name = item if isinstance(item, tuple) else (item, item.relative_to(folder))
                if path.is_file() and path.suffix.lower() != ".mp4" and ".incomplete" not in str(path):
                    zipped.write(path, name)
        with zipfile.ZipFile(pending) as zipped:
            check(zipped.testzip() is None, f"Invalid ZIP: {pending}")
        if target.exists() and target.resolve().is_relative_to(ZIP_DIR):
            backup = target.with_name(f"{target.stem}_{pd.Timestamp.now().strftime('%Y%m%d_%H%M%S_%f')}{target.suffix}")
            shutil.copy2(target, backup)
        pending.replace(target)
        print(f"ZIP verified: {target}", flush=True)

    def finish(self):
        reports.write_publication_index(OUT, self.publication)
        reports.write_final_report(OUT, self.states)
        self.save()
        self.pack()

    def main(self):
        import sys

        if self.args.publication_result:
            stage = self.args.publication_result
            check(self.states[stage]["status"] == "complete", "Experiment has no complete report")
            self.publication_result(stage, json.loads(sys.stdin.read().lstrip("\ufeff")))
            self.pack(stage)
            return
        if self.args.finish:
            self.finish()
            return
        if self.manifest_path.exists() and not (self.args.resume or self.args.analyze_only):
            raise SystemExit("Use --resume to continue the existing optimization run")
        write(OUT / "experiment_plan.json", plan())
        self.save()
        for stage in STAGES:
            state = self.states.get(stage, {})
            if state.get("status") != "complete" or self.args.analyze_only:
                print(f"Starting: {stage}", flush=True)
                try:
                    self.execute(stage)
                except Exception as error:
                    self.states[stage] = dict(state, status="failed", error=str(error))
                    self.publication[stage].update(status="blocked", error=str(error))
                    path = OUT / "logs" / f"{stage}_error.log"
                    path.parent.mkdir(parents=True, exist_ok=True)
                    path.write_text(traceback.format_exc(), encoding="utf-8")
                    self.save()
                    print(f"Failed: {stage}: {error}", flush=True)
                if self.states[stage]["status"] != "complete":
                    continue
            current = self.publication[stage]
            if current["status"] == "pending" or (self.args.retry_publication and not current["published"]):
                if self.args.mcp_step:
                    print(f"PUBLICATION_READY {stage}", flush=True)
                    return
                record = reports.publish_rest(OUT / "experiment_results" / stage, current)
                self.publication_result(stage, record)
                self.pack(stage)
        self.finish()


def plan():
    return {
        "project_root": str(ROOT), "detection_csv": str(DETECTION), "dataset": str(DATA),
        "zip_dir": str(ZIP_DIR), "frames_by_scenario": FRAMES,
        "experiments": [{"key": key, "title": title, "requires": dependencies, "method": method}
                        for key, (title, dependencies, method) in STAGES.items()],
        "ranges": {"delta_t": [1, 3, 5, 7], "inertia": [.10, .20, .30, .40],
                   "gmc": ["none", "sparseOptFlow"], "interaction_delta_t": [1, 3, 5],
                   "interaction_inertia": "top 2", "occ_reappear_window": [20, 40, 60, 90],
                   "enlarge_bbox_occ": [1, 1.1, 1.2, 1.3], "occ_cover_thresh": [.5, .6, .7, .8],
                   "final_bytetrack_match_thresh": [.7, .8, .9], "final_repeats_per_tracker": 3},
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--resume", action="store_true")
    parser.add_argument("--analyze-only", action="store_true")
    parser.add_argument("--save-video", action="store_true")
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--mcp-step", action="store_true", help="Yield each completed report to the connected publisher")
    parser.add_argument("--retry-publication", action="store_true", help="Retry incomplete Confluence publications with --resume")
    parser.add_argument("--publication-result", choices=STAGES, help="Record publication verification JSON from stdin")
    parser.add_argument("--finish", action="store_true", help="Rebuild the consolidated package")
    options = parser.parse_args()
    if options.dry_run:
        print(json.dumps(plan(), indent=2, ensure_ascii=False))
    else:
        Pipeline(options).main()
