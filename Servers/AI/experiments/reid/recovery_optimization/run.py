"""Reanalyze a frozen run and optimize Target recovery using its frame-local embeddings."""
import argparse
from collections import Counter, defaultdict
from dataclasses import asdict
import gc
import json
import os
from pathlib import Path
from statistics import mean, median
from time import perf_counter
from zipfile import ZIP_DEFLATED, ZipFile

os.environ.setdefault("OMP_NUM_THREADS","1")
os.environ.setdefault("MKL_NUM_THREADS","1")

import cv2
import numpy as np
import psutil
import yaml

from protocol import BUDGETS, MODELS, audit, outcome, recovery_transitions, totals
from io_data import (DATA, DETECTION, OUT as TRACKING, ROOT, TRACKER_YAML, VIDEO,
                     atomic_write, load_videos, read_csv, records, sha256, valid_detections, write_json)
from analysis import percentiles, rate, save_rows

HERE = Path(__file__).resolve().parent
OUT = TRACKING.parent/"recovery_optimization"
CONFIG = HERE/"config.yaml"


def checked_rows(path):
    rows = read_csv(path)
    if [int(r["frame_index"]) for r in rows] != list(range(len(rows))):
        raise ValueError(f"Noncontiguous saved frames: {path}")
    return rows


class Study:
    def __init__(self, out=OUT):
        self.config = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))
        self.out = out
        self.source = TRACKING/"runs"/self.config["source_run"]
        self.old = json.loads((self.source/"run_manifest.json").read_text())
        verified = self.old["inputs"]
        if (self.old["state"]!="complete" or sha256(DETECTION)!=verified["detection_sha256"] or
                sha256(TRACKER_YAML)!=verified["tracker_sha256"]):
            raise ValueError("Phase 4 source run or tracker/detector inputs do not match")
        self.policy = yaml.safe_load((self.source/"inputs/experiment.yaml").read_text())["gallery"]
        self.policy["recovery_threshold"] = self.config["starting_threshold"]
        for name,digest in verified["review"].items():
            if sha256(self.source/"inputs"/name)!=digest:
                raise ValueError(f"Ground-truth snapshot checksum mismatch: {name}")
        review = records(self.source/"inputs")
        self.initial = {r["video"]:(int(r["initialization_frame"]),int(r["detection_index"]))
                        for r in review["initialization"]}
        self.labels,self.events = defaultdict(dict),defaultdict(list)
        for r in review["ground_truth"]:
            self.labels[r["video"]][int(r["frame_index"])] = r
        for r in review["events"]:
            self.events[r["video"]].append(r)
        self.videos = load_videos()
        if set(self.videos)!=set(verified["videos"]) or any(sha256(VIDEO/v)!=digest for v,digest in verified["videos"].items()):
            raise ValueError("The approved video corpus differs from the source run")
        self.episodes, self.issues = {}, []
        for path,item in self.videos.items():
            found,issues = audit(path,self.labels[path],self.events[path])
            self.episodes[item["scenario"]] = found
            self.issues.extend(issues)
        self.fingerprint = dict(source=self.source.name,source_manifest_sha256=sha256(self.source/"run_manifest.json"),
                                config_sha256=sha256(CONFIG), scoring_sha256=sha256(HERE/"protocol.py"),
                                runner_sha256=sha256(HERE/"run.py"), consent_sha256=sha256(DATA/"consented_videos.csv"))
        self.collection = {}

    def review(self, video):
        start = self.initial.get(video,(-1,0))[0]
        return {i:r for i,r in self.labels[video].items() if i>start}

    def reanalyze(self):
        revised,transitions,summary,suggestions = [],[],[],[]
        legacy = read_csv(self.source/"analysis/model_comparison.csv")
        for name in MODELS:
            aggregate = Counter()
            for video,item in self.videos.items():
                scenario = item["scenario"]
                directory = self.source/"comparison"/name/scenario
                rows = checked_rows(directory/"frames.csv")
                for row in rows:
                    margin = row["margin"]
                    row["rival_higher"] = bool(margin and float(margin)<0 and not row["event"])
                fps = json.loads((directory/"complete.json").read_text())["fps"]
                labels = self.review(video)
                current = recovery_transitions(rows,labels)
                transitions.extend(dict(model=name,scenario=scenario,**r) for r in current)
                aggregate.update(totals(rows,labels,current))
                for episode in self.episodes[scenario]:
                    revised.extend(dict(model=name,**outcome(episode,fps,current,t)) for t in BUDGETS)
            summary.append(dict(model=name,**aggregate))
        focus = [r for r in revised if r["model"] in self.config["models"] and r["allowance_s"]==2]
        for scenario,episodes in self.episodes.items():
            for e in episodes:
                if e.earliest<e.latest:
                    suggestions.append(dict(scenario=scenario,frame=(e.absence+e.latest)//2,
                                            reason="Narrow the manually bounded reappearance interval."))
        for row in focus:
            f = row["recovered_frame"]
            if row["exact_frame_evidence"]=="unverified" and f is not None:
                suggestions.append(dict(scenario=row["scenario"],frame=f,
                                        reason="Verify the actual recovered output at the transition."))
        save_rows(self.out/"legacy_recovery_summary.csv",[
            {k:r[k] for k in ("pipeline","recovery_success","reappearance_events","recovery_time_s",
                              "unverified_recoveries","false_recovery_count")} for r in legacy])
        save_rows(self.out/"review_conflicts.csv",self.issues)
        save_rows(self.out/"review_suggestions.csv",list({(r["scenario"],r["frame"],r["reason"]):r for r in suggestions}.values()))
        save_rows(self.out/"revised_recovery_windows.csv",revised)
        save_rows(self.out/"all_recovery_transitions.csv",transitions)
        save_rows(self.out/"revised_transition_totals.csv",summary)
        if not revised:
            raise ValueError("Insufficient reviewed onset/visibility evidence to score a recovery episode")
        if not any(r["status"]=="verified_within_budget" for r in revised):
            print("No verified recovery under the revised window",flush=True)
        write_json(self.out/"protocol_manifest.json",dict(
            **self.fingerprint,mode="exploratory, same reviewed videos",allowances=list(BUDGETS),
            episodes=[asdict(e) for cases in self.episodes.values() for e in cases],
            exact_output_and_later_continuity_evidence_separate=True,original_run_unchanged=True))
        print("Reanalyzed",len(revised),"existing model×episode×deadline rows",flush=True)

    def corpus(self, name, *, cache_features=True):
        key = name,cache_features
        if key in self.collection:
            return self.collection[key]
        result = {}
        for video,item in self.videos.items():
            scenario = item["scenario"]
            source = self.source/"comparison"/name/scenario
            meta = json.loads((source/"complete.json").read_text())
            cache = Path(meta["embedding_cache"])
            if not cache.is_relative_to(TRACKING/"embedding_cache"):
                raise ValueError("Unexpected embedding location")
            capture = cv2.VideoCapture(str(VIDEO/video))
            try:
                shape = (int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT)),int(capture.get(cv2.CAP_PROP_FRAME_WIDTH)),3)
                if not capture.isOpened() or min(shape)<1:
                    raise ValueError("Invalid frame dimensions")
            finally:
                capture.release()
            if cache_features:
                with np.load(cache,allow_pickle=False) as source_cache:
                    vectors,offsets,indices = (source_cache[k] for k in ("features","offsets","indices"))
                if len(offsets)!=1+len(item["frames"]) or offsets[0]!=0 or offsets[-1]!=len(vectors):
                    raise ValueError("Invalid cache frame index")
                if len(vectors) and (not np.isfinite(vectors).all() or
                                     not np.allclose(np.linalg.norm(vectors,axis=1),1,atol=1e-4)):
                    raise ValueError("Invalid normalized embedding cache")
            frames = []
            for i,raw in sorted(item["frames"].items()):
                detections = valid_detections(raw,shape)
                if cache_features:
                    a,b = offsets[i:i+2]
                    if [d["index"] for d in detections]!=indices[a:b].tolist():
                        raise ValueError(f"Cache/detection mismatch in {scenario}:{i}")
                    frames.append((detections,vectors[a:b]))
                else:
                    frames.append((detections,None))
            result[video] = (scenario,meta["fps"],shape,frames)
        self.collection[key] = result
        return result

    def candidate(self, name, policy, stage, encoder=None, retain=False):
        from pipeline import ExternalDeepOCSORT, Target
        aggregate = Counter()
        windows,events,timing = [],[],[]
        live = encoder is not None
        proc = psutil.Process()
        ram_peak = proc.memory_info().rss
        gpu = live and encoder.device.type=="cuda"
        if gpu:
            encoder.torch.cuda.empty_cache()
            encoder.torch.cuda.reset_peak_memory_stats(encoder.device)
        trace = {}
        for video,(scenario,fps,shape,frames) in self.corpus(name,cache_features=not live).items():
            if sha256(DATA/"consented_videos.csv")!=self.fingerprint["consent_sha256"]:
                raise ValueError("Video consent changed during the study")
            tracker = ExternalDeepOCSORT(True)
            first = self.initial.get(video)
            target = Target(first,policy,True)
            image = np.zeros(shape,dtype=np.uint8)
            capture = cv2.VideoCapture(str(VIDEO/video)) if live else None
            rows = []
            try:
                for i,(detections,embedding) in enumerate(frames):
                    if live:
                        ok,image = capture.read()
                        if not ok:
                            raise OSError(f"Video ended early: {scenario}:{i}")
                    start = perf_counter()
                    due = i % policy["inference_interval"]==0 or (first is not None and i==first[0])
                    observed = due and bool(detections)
                    reid_ms = None
                    if observed and live:
                        embedding,reid_ms,_ = encoder(image,detections)
                    tracks,ids = tracker.frame(detections,image,embedding if observed else None)
                    before = target.state
                    matches_before = target.confirmations
                    result = target.step(i,detections,tracks,ids,embedding if observed else None)
                    elapsed = (perf_counter()-start)*1000
                    selected = result["target"] or {}
                    retained = before=="TRACKING" and bool(selected) and result["event"]==""
                    if result["event"]=="recovered" and not observed:
                        raise AssertionError("Recovery on a skipped Re-ID observation")
                    row = dict(frame_index=i,state=result["state"],event=result["event"],
                               target_track_id=str(selected.get("track_id") or ""),
                               target_detection_index=str(selected["detection_index"]) if selected else "",
                               target_bbox=json.dumps(selected["bbox"]) if selected else "",
                               appearance_observation=int(observed),motion_only_output=int(bool(selected) and not observed),
                               confirmation_observations=policy["confirmation_frames"] if result["event"]=="recovered" else target.confirmations,
                               confirmation_before=matches_before,similarity=result["similarity"],
                               margin=result["margin"],rival_higher=retained and observed and result["margin"] is not None and result["margin"]<0,
                               pipeline_ms=elapsed,reid_ms=reid_ms)
                    rows.append(row)
                    if live and scenario!="negative":
                        timing.append(row)
                    if live and i%8==0:
                        ram_peak=max(ram_peak,proc.memory_info().rss)
            finally:
                if capture is not None:
                    capture.release()
            labels = self.review(video)
            recovered = recovery_transitions(rows,labels)
            aggregate.update(totals(rows,labels,recovered))
            aggregate["reid_frames"]+=sum(r["appearance_observation"] for r in rows)
            aggregate["motion_only_outputs"]+=sum(r["motion_only_output"] for r in rows)
            events.extend(dict(scenario=scenario,**r) for r in recovered)
            windows.extend(outcome(e,fps,recovered,t) for e in self.episodes[scenario] for t in BUDGETS)
            if retain:
                trace[scenario] = rows
        if live:
            fields = {}
            for src in ("pipeline_ms","reid_ms"):
                for which,value in zip(("mean","p95","p99"),percentiles(timing,src)):
                    fields[f"{which}_{src}"] = value
            resources = dict(**fields,ram_peak_sampled_bytes=ram_peak,
                             vram_peak_allocated_bytes=encoder.torch.cuda.max_memory_allocated(encoder.device) if gpu else None,
                             vram_peak_reserved_bytes=encoder.torch.cuda.max_memory_reserved(encoder.device) if gpu else None)
        else:
            resources = {}
        budget = Counter((w["allowance_s"],w["status"]) for w in windows)
        confirmed = [w for w in windows if w["allowance_s"]==2 and w["status"]=="verified_within_budget"]
        counts = {key:aggregate[key] for key in ("evaluable","present","correct","wrong","miss","absent","absent_output",
                  "outputs","post_init_frames","transitions","exact_unverified","verified_transitions","unverified",
                  "false_recovery","continuity_conflict","lost_frames","aliases","aliases_reviewed","aliases_wrong",
                  "reid_frames","motion_only_outputs")}
        result = dict(model=name,stage=stage,mode="live" if live else "cached",**policy,**counts,**resources,
                      wrong_target_rate=rate(counts["wrong"],counts["evaluable"]),
                      correct_target_rate=rate(counts["correct"],counts["present"]),
                      target_miss_rate=rate(counts["miss"],counts["present"]),
                      target_output_coverage=rate(counts["outputs"],counts["post_init_frames"]),
                      target_absent_false_activation=rate(counts["absent_output"],counts["absent"]),
                      recovery_time_upper_s=median(w["recovery_upper_s"] for w in confirmed) if confirmed else None,
                      **{f"verified_recovery_{str(t).replace('.','p')}s":budget[t,"verified_within_budget"] for t in BUDGETS},
                      timing_uncertain_2s=budget[2.,"verified_timing_uncertain"],unverified_2s=budget[2.,"unverified"],
                      recovery_episodes=sum(w["allowance_s"]==2 for w in windows))
        return result,windows,events,trace

    def baseline_matches(self,name):
        _,_,_,trace = self.candidate(name,self.policy,"reference",retain=True)
        for scenario,rows in trace.items():
            source = checked_rows(self.source/"comparison"/name/scenario/"frames.csv")
            keys = ("state","event","target_track_id","target_detection_index")
            for test,old in zip(rows,source,strict=True):
                if any(test[key]!=old[key] for key in keys):
                    raise ValueError(f"Cached reference differs from saved Phase 4 output: {name}/{scenario}/{test['frame_index']}")
        return sum(map(len,trace.values()))

    def sweep(self):
        from replay import signature

        candidates, all_windows, final, interval_rows, interval_windows, matches = [],[],[],[],[],[]
        for name in self.config["models"]:
            matches.append(dict(model=name,matched_frames=self.baseline_matches(name)))
            print(name,"reference replay matched",flush=True)
            memo = {}
            base = self.policy

            def metrics(policy,stage):
                key = tuple(sorted(policy.items()))
                if key not in memo:
                    checkpoint = self.out/"cached_trials"/(signature([self.fingerprint,name,policy])+".json")
                    if checkpoint.is_file():
                        payload = json.loads(checkpoint.read_text(encoding="utf-8"))
                        memo[key] = payload["summary"],payload["windows"]
                    else:
                        summary,windows,_,_ = self.candidate(name,policy,stage)
                        write_json(checkpoint,dict(summary=summary,windows=windows))
                        memo[key] = summary,windows
                return memo[key]

            def record(policy,stage,axis="",level=""):
                cached,windows = metrics(policy,stage)
                row = dict(cached,stage=stage,axis=axis,level=level)
                candidates.append(row)
                cid = len(candidates)
                row["trial_id"] = cid
                all_windows.extend(dict(trial_id=cid,model=name,stage=stage,**w) for w in windows)
                return row

            references = [record(base,"reference")]
            best_axes = []
            for axis,levels in self.config["parameters"].items():
                group = [record(dict(base,**{axis:level}),"one_factor",axis,level) for level in levels]
                best = min(group,key=ranking)
                if best[axis]!=base[axis]:
                    best_axes.append((axis,best[axis],best))
                references.extend(group)
            print(name,"one-factor sweeps complete",flush=True)
            interaction = [record(dict(base,anchor_floor=floor,recovery_threshold=threshold),
                                  "threshold_anchor","anchor_floor",floor)
                           for floor in self.config["parameters"]["anchor_floor"]
                           for threshold in self.config["interaction_thresholds"]]
            references.extend(interaction)
            pair = min(interaction,key=ranking)
            ranked_axes = sorted((item for item in best_axes if item[0]!="anchor_floor"),
                                 key=lambda x:ranking(x[2]))
            combined = dict(base,anchor_floor=pair["anchor_floor"],recovery_threshold=pair["recovery_threshold"])
            for axis,value,_ in ranked_axes[:self.config["limited_combinations"]]:
                combined[axis] = value
                trial=record(combined.copy(),"limited_combination",axis,value)
                references.append(trial)
                if ranking(trial)>ranking(pair):
                    combined = {key:pair[key] for key in base}
                else:
                    pair = trial
            best = min(references,key=ranking)
            chosen = {key:best[key] for key in base}
            for interval in self.config["inference_intervals"]:
                row,windows = metrics(dict(chosen,inference_interval=interval),"interval")
                interval_rows.append(dict(row,stage="interval"))
                interval_windows.extend(dict(model=name,inference_interval=interval,**w) for w in windows)
            group = [row for row in interval_rows if row["model"]==name]
            # On equal review scores, prefer fewer invocations after the safety/recovery policy is fixed.
            choice = min(group,key=lambda row:(ranking(row),row["reid_frames"],row["inference_interval"]))
            final.append(dict(model=name,policy_trial_id=best["trial_id"],
                              policy={key:choice[key] for key in base},
                              cached_validation=choice))
            print(name,"cached policy and cadence sweeps complete",flush=True)
            save_rows(self.out/"cache_reference_check.csv",matches)
            save_rows(self.out/"policy_sweep.csv",candidates)
            save_rows(self.out/"policy_recovery_windows.csv",all_windows)
            save_rows(self.out/"interval_cached.csv",interval_rows)
            save_rows(self.out/"interval_cached_windows.csv",interval_windows)
            write_json(self.out/"cached_selection.json",final)
        return final

    def live(self, selected, device):
        from pipeline import Encoder
        results, events, audited = [],[],[]
        for entry in selected:
            name,chosen=entry["model"],entry["policy"]
            encoder = Encoder(name,device)
            first=next(video for video,item in self.videos.items() if item["category"]=="dynamic")
            sample=cv2.VideoCapture(str(VIDEO/first))
            try:
                ok,image=sample.read()
                if not ok:
                    raise OSError("Cannot read warmup frame")
                detections=self.corpus(name,cache_features=False)[first][3][0][0]
                for _ in range(8):
                    encoder(image,detections)
            finally:
                sample.release()
            for interval in self.config["inference_intervals"]:
                keep=interval==chosen["inference_interval"]
                row,windows,transitions,trace=self.candidate(name,dict(chosen,inference_interval=interval),
                                                             "interval_live",encoder=encoder,retain=keep)
                results.append(row)
                events.extend(dict(model=name,inference_interval=interval,**w) for w in windows)
                if keep:
                    for scenario,frames in trace.items():
                        save_rows(self.out/"selected_traces"/name/f"{scenario}.csv",frames)
                    save_rows(self.out/"selected_traces"/name/"recovery_transitions.csv",transitions)
                    audited.append(dict(model=name,inference_interval=interval,
                                        cached_wrong=entry["cached_validation"]["wrong"],live_wrong=row["wrong"],
                                        cached_correct=entry["cached_validation"]["correct"],live_correct=row["correct"],
                                        cached_verified_2s=entry["cached_validation"]["verified_recovery_2p0s"],
                                        live_verified_2s=row["verified_recovery_2p0s"]))
                print(name,"live cadence",interval,"complete",flush=True)
                save_rows(self.out/"interval_live.csv",results)
                save_rows(self.out/"interval_live_windows.csv",events)
            torch = encoder.torch
            del encoder
            self.collection.pop((name,False),None)
            gc.collect()
            if device.startswith("cuda"):
                torch.cuda.empty_cache()
        save_rows(self.out/"selected_cache_live_audit.csv",audited)
        return results


def ranking(row):
    return (row["wrong"],row["false_recovery"],row["continuity_conflict"],
            -row["verified_recovery_2p0s"],-row["verified_recovery_1p0s"],
            row["unverified"],-row["correct"],row["absent_output"],row["lost_frames"],
            row["recovery_time_upper_s"] if row["recovery_time_upper_s"] is not None else float("inf"))


def bundle(out=OUT):
    path=ROOT/"tmp/reid_recovery_optimization.zip"
    files=[*HERE.glob("*.py"),CONFIG,HERE/"README.md"]
    files.extend(p for p in out.rglob("*") if p.is_file() and "cached_trials" not in p.parts
                 and p.suffix in {".png",".csv",".yaml",".json",".md"})
    def create(handle):
        with ZipFile(handle,"w",ZIP_DEFLATED) as z:
            for p in sorted(set(files)):
                if p.is_file():
                    z.write(p,p.relative_to(ROOT).as_posix())
    atomic_write(path,create,binary=True)
    with ZipFile(path) as z:
        if z.testzip() is not None:
            raise OSError("ZIP verification failed")
    print(path,flush=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stage",choices=("protocol","cached","live","report","all"),default="all")
    parser.add_argument("--device",default="cuda:0")
    args=parser.parse_args()
    study=Study()
    if args.stage in {"protocol","all"}:
        study.reanalyze()
    if args.stage in {"cached","all"}:
        manifest=study.out/"protocol_manifest.json"
        if not manifest.is_file():
            raise ValueError("Validate the revised protocol before optimizing")
        study.sweep()
    if args.stage in {"live","all"}:
        selected=json.loads((study.out/"cached_selection.json").read_text())
        study.live(selected,args.device)
    if args.stage in {"report","all"}:
        from figures import generate
        generate(study)
        bundle(study.out)


if __name__=="__main__":
    main()
