"""Prepare or run the target tracking experiment after mandatory human review."""
import argparse
from datetime import datetime, timezone
import json
import os
import re
from pathlib import Path
import shutil
from zipfile import ZIP_DEFLATED, ZipFile

from io_data import (DATA, DETECTION, HERE, OUT, RESULTS, REVIEW, ROOT, SETTINGS, TRACKER_YAML, VIDEO,
                     atomic_write, load_videos, read_csv, records, settings, sha256, tracker_settings, validate_review,
                     write_csv, write_json)

RUN_ID = re.compile(r"[0-9]{8}T[0-9]{12}Z")
NAME = "reid_target_tracking"
MODELS_FILE = RESULTS/"model_manifest.json"


def new_id():
    return datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")


def review_checksums():
    return {file.name:sha256(file) for file in REVIEW.glob("*.csv")}


def read_review_snapshot():
    for _ in range(5):
        hashes = review_checksums()
        review = records()
        if hashes == review_checksums():
            return review, hashes
    raise ValueError("The review CSVs changed repeatedly while taking a snapshot.")


def cache_key_for(video_hash, detection_hash, adapter_hash, replay_hash, device, model, policy, first, model_records):
    return dict(video=video_hash,detection=detection_hash,adapter=adapter_hash,encoding=replay_hash,
                device=device,model=model,cadence=policy["inference_interval"],seed_frame=first[0] if first else None,
                checkpoint=model_records[model]["sha256"] if model else None)


def staged_live_path(video, first, policy, cache_key, tracker_hash, pipeline_hash):
    from replay import signature
    return OUT/"prepared_live"/signature([video, first, policy, cache_key, tracker_hash, pipeline_hash])


def prepare_live(videos, review, cfg, device):
    """Run the shared, unscored live pass for videos with usable initialization."""
    import gc
    from models.adapters import MODELS
    from pipeline import Encoder
    from replay import Cached, run_video

    initial, gt, _, _, _ = validate_review(videos,review,cfg)
    ready = {video:item for video,item in videos.items() if item["category"]=="negative" or
             (video in initial and any(k>int(initial[video]["initialization_frame"]) and
              entry["status"] in {"present","present_missed"} for k,entry in gt[video].items()))}
    approved_path = DATA/"consented_videos.csv"
    reviewed_videos = {video:sha256(VIDEO/video) for video in ready}
    model_records = {r["model"]:r for r in json.loads(MODELS_FILE.read_text())["models"]}
    if any(model_records[name]["status"] != "verified_smoke_and_benchmark" for name in MODELS):
        raise ValueError("Six existing verified model records are required")
    detector_hash, adapters_hash, replay_hash, tracker_hash, pipeline_hash = (
        sha256(file) for file in (DETECTION,HERE.parent/"models/adapters.py",HERE/"replay.py",
                                  TRACKER_YAML,HERE/"pipeline.py"))
    policy = cfg["gallery"]
    for name in ("baseline",*MODELS):
        model = None if name=="baseline" else name
        encoder = None
        for video,item in ready.items():
            from io_data import approved_videos
            if video not in approved_videos(approved_path):
                raise ValueError("Consent changed while preparing the common pass")
            selected = initial.get(video) if item["category"]=="dynamic" else None
            first = (int(selected["initialization_frame"]),int(selected["detection_index"])) if selected else None
            key = cache_key_for(reviewed_videos[video],detector_hash,adapters_hash,replay_hash,
                                device,model,policy,first,model_records)
            folder = staged_live_path(video,first,policy,key,tracker_hash,pipeline_hash)
            if (folder/"complete.json").is_file() and (folder/"frames.csv").is_file() and (
                    not model or Cached(key,read=False).file.is_file()):
                continue
            if model and encoder is None:
                encoder = Encoder(model,device)
            run_video(video,item,first,policy,folder,model,encoder,key,force_live=True)
        if encoder is not None:
            torch = encoder.torch
            encoder = None
            gc.collect()
            if device.startswith("cuda"):
                torch.cuda.empty_cache()
        print(name,f"common pass prepared for {len(ready)} videos",flush=True)


def bundle(out, preparation=False):
    name = "preparation" if preparation else "comparison"
    target = ROOT/"tmp"/f"{NAME}_{name}.zip"
    shared = [*HERE.glob("*.py"),HERE/"README.md",SETTINGS,HERE/"review.html",TRACKER_YAML,
              OUT/"preparation/integration_manifest.json",OUT/"preparation/integration_smoke.csv",
              OUT/"confluence_manifest.json",OUT/"preparation_manifest.json",
              RESULTS/"benchmark/resource_benchmark.csv",RESULTS/"inference_parameters.csv",MODELS_FILE]
    allowed = {".csv",".png",".yaml",".json",".md"}
    roots = [out] if preparation else [out/"comparison",out/"analysis",out/"inputs"]
    if not preparation:
        shared.extend([out/"run_manifest.json",out/"MODEL_COMPARISON.md"])
    entries = shared+[file for directory in roots for file in directory.rglob("*")
                      if file.is_file() and file.suffix in allowed]
    def archive(handle):
        with ZipFile(handle,"w",ZIP_DEFLATED) as zip_file:
            for file in sorted(set(entries)):
                if file.is_file():
                    zip_file.write(file,file.relative_to(ROOT).as_posix())
    atomic_write(target,archive,binary=True)
    with ZipFile(target) as output:
        if output.testzip() is not None:
            raise OSError("Damaged result ZIP")
    print(target,flush=True)


def prepare(videos, cfg, review, issues):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    folder = OUT/"preparation"
    folder.mkdir(parents=True,exist_ok=True)
    rows = [dict(scenario=item["scenario"],frames=len(item["frames"]),
                 detections=sum(len(x) for x in item["frames"].values())) for item in videos.values()]
    write_csv(folder/"video_inventory.csv",rows,("scenario","frames","detections"))
    smoke = read_csv(folder/"integration_smoke.csv") if (folder/"integration_smoke.csv").exists() else []
    if smoke:
        fig,ax = plt.subplots(figsize=(8.8,3.8))
        ax.barh([r["pipeline"] for r in smoke],[int(r["status"]=="passed") for r in smoke],color="#2f7b65")
        ax.set(xlim=(0,1.12),xticks=(0,1),xticklabels=("Failed","Passed"),
               title="Deep OC-SORT integration on synthetic inputs")
        fig.tight_layout();fig.savefig(folder/"integration_smoke.png",dpi=150);plt.close(fig)
    manifest = dict(state="awaiting_human_review" if issues else "review_complete",
                    authorized_videos=len(videos),source_frames=sum(r["frames"] for r in rows),scope=rows,
                    initializations=len(review["initialization"]),ground_truth=len(review["ground_truth"]),
                    detection_sha256=sha256(DETECTION),tracker_yaml_sha256=sha256(TRACKER_YAML),
                    tracker_configuration=tracker_settings(),review_schema=str(REVIEW),
                    issues=issues,sampling=cfg["review"],integration_passed=sum(r["status"]=="passed" for r in smoke),
                    video_storage=str(VIDEO),crop_storage=str(DATA/"crops"),cache_storage=str(OUT/"embedding_cache"),
                    result_video_storage=str(OUT/"runs"),weight_storage=str(HERE.parent/"models/checkpoints"))
    write_json(OUT/"preparation_manifest.json",manifest)
    bundle(folder,preparation=True)


def analysis_for(root, videos, ground_truth, events, output=None):
    from analysis import combine, observe, save_rows
    entries, scenarios, event_rows = [], {}, []
    for video,item in videos.items():
        slug = item["scenario"]
        entry = observe(root/slug,ground_truth[video],events[video])
        entries.append(entry)
        scenarios[slug] = entry
        event_rows.extend(dict(scenario=slug,**event) for event in entry[4])
    primary = [entry for entry in entries if entry[0]["category"]=="dynamic"]
    row = combine(primary)
    negative = [entry for entry in entries if entry[0]["category"]=="negative"]
    row.update(negative_frames=sum(entry[2]["decoded"] for entry in negative),
               negative_track_frames=sum(entry[2]["tracks_on_negative"] for entry in negative),
               negative_unique_tracks=sum(entry[2]["negative_unique_tracks"] for entry in negative),
               negative_target_output_frames=sum(entry[2]["unexpected_negative_output"] for entry in negative))
    if output:
        save_rows(output,event_rows)
    return row,scenarios


def rank_key(r, include_latency=True):
    latency = [r.get("pipeline_p99_ms")] if include_latency else []
    ordered = [r.get("wrong_target_rate"),r.get("false_recovery_count"),
               *[-r[key] if r.get(key) is not None else None for key in
                 ("crossing_success","recovery_success","robot_correct","correct_target_rate")],
               r.get("recovery_time_s"),*latency]
    return tuple(float("inf") if value is None else value for value in ordered)


def make_report(folder, state, selection, summary):
    rows = ["# Person Re-ID Target-centric Tracking Comparison","",
            f"평가 구분은 **{state['evaluation_mode']}**이다. 대상 정확도는 수동 검증 프레임만 사용했다.",
            "숫자 Track ID는 판정 근거가 아니다. 시간은 원본 FPS 기준 첫 수동 확인 프레임까지의 관측 상한이다.",
            "실시간 재생 지연은 고정 Detection CSV와 실제 Re-ID를 사용한 공통 실행의 수치다. Detector 추론, 디코딩, 시각화는 제외했다.",
            "Negative는 검출이 없는 빈 장면이다. 다른 인물의 오추종 억제는 대상 부재로 검증한 프레임에서 집계한다.","",
            "| 모델 | Wrong Target | 확인된 False Recovery | Correct Target | 회복 임계값 |",
            "|---|---:|---:|---:|---:|"]
    for row in summary:
        pct=lambda k: f"{row[k]:.2%}" if row.get(k) is not None else "미평가"
        rows.append(f"| {row['pipeline']} | {pct('wrong_target_rate')} | {row['false_recovery_count']} | {pct('correct_target_rate')} | {row.get('threshold') or '–'} |")
    if state.get("review_limitations"):
        rows.extend(["", "검증 범위", *[f"- {item}" for item in state["review_limitations"]]])
    rows += ["", f"서버 우선 후보는 **{selection['server_candidate']}**다. {selection['interpretation']}",
             "On-device 순위는 검증 결과와 추론 파라미터를 참고한 후보다. Pinky Pro 실측 이후 확정한다.",""]
    atomic_write(folder/"MODEL_COMPARISON.md",lambda handle: handle.write("\n".join(rows)))


def run(folder, videos, review, cfg, device, allow_sparse_events=False, freeze_review=False,
        review_hashes=None):
    import gc
    from analysis import combine, plots, save_rows
    from models.adapters import MODELS
    from pipeline import Encoder
    from replay import Cached, run_video, signature

    init, gt, events, calibration, issues = validate_review(videos,review,cfg,allow_sparse_events=allow_sparse_events)
    if issues:
        raise ValueError("\n".join(issues))
    model_records = {row["model"]:row for row in json.loads(MODELS_FILE.read_text())["models"]}
    parameter_file = RESULTS/"inference_parameters.csv"
    parameters = {r["model"]:int(r["inference_parameters"]) for r in read_csv(parameter_file)} if parameter_file.is_file() else {}
    if any(model_records[name]["status"]!="verified_smoke_and_benchmark" for name in MODELS):
        raise ValueError("Six existing verified model records are required")
    snapshot = review_checksums() if review_hashes is None else review_hashes
    video_hashes = {video:sha256(VIDEO/video) for video in videos}
    signals = dict(detection_sha256=sha256(DETECTION),tracker_sha256=sha256(TRACKER_YAML),
                   config_sha256=sha256(SETTINGS),adapters_sha256=sha256(HERE.parent/"models/adapters.py"),
                   replay_sha256=sha256(HERE/"replay.py"),pipeline_sha256=sha256(HERE/"pipeline.py"),
                   consent_sha256=sha256(DATA/"consented_videos.csv"),models_sha256=sha256(MODELS_FILE),
                   videos=video_hashes,review=snapshot,device=device,allow_sparse_events=allow_sparse_events,
                   freeze_review=freeze_review)
    state_path = folder/"run_manifest.json"
    if state_path.exists():
        old = json.loads(state_path.read_text())
        if old["inputs"] != signals:
            raise ValueError("Input configuration changed. Create a new run.")
    else:
        (folder/"inputs").mkdir(parents=True,exist_ok=True)
        for file in (SETTINGS,TRACKER_YAML,*(REVIEW/name for name in snapshot)):
            shutil.copy2(file,folder/"inputs"/file.name)
    for name,digest in snapshot.items():
        if sha256(folder/"inputs"/name) != digest:
            raise ValueError("The stored evaluation snapshot did not match the validated review CSVs.")
    separate = bool(calibration)
    mode = "held-out video test" if separate else "exploratory same-video threshold selection"
    limitations = []
    if allow_sparse_events:
        limitations.append("기본 추천 프레임을 검증했다. 이벤트 주변의 추가 추천 프레임은 저장된 판정만 사용했다.")
        if not any(e["event"]=="crossing" for cases in events.values() for e in cases):
            limitations.append("Crossing 영상의 프레임 지표는 포함했다. 교차 구간 주석이 없어 구간 성공률은 미평가다.")
    state = dict(state="running",run=folder.name,inputs=signals,evaluation_mode=mode,
                 review_limitations=limitations,
                 calibration_videos=sorted(calibration),video_storage="comparison/<pipeline>/<scenario>/tracking.mp4",
                 review_snapshot_rows={key:len(rows) for key,rows in review.items()})
    write_json(state_path,state)
    def check_review():
        if (sha256(DATA/"consented_videos.csv") != signals["consent_sha256"] or
                (not freeze_review and review_checksums() != snapshot)):
            raise ValueError("Consent or ground truth changed. Start a fresh run.")

    prior_runs = sorted((p for p in folder.parent.glob("*") if p.is_dir() and p != folder),reverse=True)
    reused_jobs = 0

    tune = {v:i for v,i in videos.items() if i["category"]=="dynamic" and (not separate or v in calibration)}
    test = {v:i for v,i in videos.items() if v not in calibration}
    live, common, threshold_rows, selected, summaries, cases, timelines = [],[],[],[],[],[],{}
    for name in ("baseline",*MODELS):
        encoder = None
        model = None if name=="baseline" else name
        base = cfg["gallery"].copy()
        def replay(group, root, policy, live_pass=False, render=False):
            nonlocal encoder, reused_jobs
            for video,item in group.items():
                check_review()
                if item["category"]=="negative":
                    first = None
                else:
                    row = init[video]
                    first = int(row["initialization_frame"]),int(row["detection_index"])
                cache_key = cache_key_for(video_hashes[video],signals["detection_sha256"],signals["adapters_sha256"],
                                          signals["replay_sha256"],device,model,policy,first,model_records)
                output = root/item["scenario"]
                if (live_pass and (output/"complete.json").is_file() and (output/"frames.csv").is_file()):
                    # The input fingerprints above freeze this run; the original live timings remain available.
                    continue
                if live_pass:
                    staged = staged_live_path(video,first,policy,cache_key,signals["tracker_sha256"],signals["pipeline_sha256"])
                    if ((staged/"complete.json").is_file() and (staged/"frames.csv").is_file() and
                            (not model or Cached(cache_key,read=False).file.is_file())):
                        output.mkdir(parents=True,exist_ok=True)
                        for file in ("frames.csv","complete.json"):
                            shutil.copy2(staged/file,output/file)
                        continue
                elif not (output/"complete.json").is_file():
                    expected = signature([video,first,policy,cache_key,
                                          "cached_embedding" if model else "disabled",render])
                    needed = ["frames.csv","complete.json",*(["tracking.mp4"] if render else [])]
                    for prior in prior_runs:
                        staged = prior/output.relative_to(folder)
                        if all((staged/file).is_file() for file in needed):
                            metadata = json.loads((staged/"complete.json").read_text(encoding="utf-8"))
                            if metadata["signature"] == expected:
                                output.mkdir(parents=True,exist_ok=True)
                                for file in needed:
                                    shutil.copy2(staged/file,output/file)
                                reused_jobs += 1
                                break
                    else:
                        staged = None
                    if staged is not None:
                        continue
                if model and live_pass and encoder is None:
                    encoder = Encoder(name,device)
                run_video(video,item,first,policy,output,model,encoder,cache_key,live_pass,render)
        live_root = folder/"common"/name
        replay(videos,live_root,base,live_pass=True)
        observed, _ = analysis_for(live_root,videos,gt,events)
        live.append(dict(pipeline=name,**observed))
        baseline_test, _ = analysis_for(live_root,test,gt,events)
        common.append(dict(pipeline=name,threshold=base["recovery_threshold"] if model else None,**baseline_test))
        if encoder is not None:
            torch = encoder.torch
            encoder = None
            gc.collect()
            if device.startswith("cuda"):
                torch.cuda.empty_cache()
        if model:
            sweep = []
            for threshold in cfg["threshold_candidates"]:
                path = folder/"sweep"/name/f"{threshold:.2f}"
                replay(tune,path,dict(base,recovery_threshold=threshold))
                score, per = analysis_for(path,tune,gt,events)
                robot = combine([per["robot_moving"]])["correct_target_rate"] if "robot_moving" in per else None
                sweep.append(dict(pipeline=name,threshold=threshold,robot_correct=robot,**score))
            threshold_rows.extend(sweep)
            chosen = min(sweep,key=lambda r:(rank_key(r,include_latency=False),-r["threshold"]))
            selected.append(dict(pipeline=name,threshold=chosen["threshold"],calibration_scope=mode,
                                 reviewed=chosen["reviewed"],wrong_target_rate=chosen["wrong_target_rate"]))
            base["recovery_threshold"] = chosen["threshold"]
        compare = folder/"comparison"/name
        replay(videos,compare,base,render=True)
        result, per = analysis_for(compare,test,gt,events,folder/"analysis"/f"events_{name}.csv")
        robot = combine([per["robot_moving"]])["correct_target_rate"] if "robot_moving" in per else None
        summaries.append(dict(pipeline=name,threshold=base["recovery_threshold"] if model else None,
                              robot_correct=robot,inference_parameters=parameters.get(name),
                              checkpoint_size_bytes=model_records.get(name,{}).get("weight_bytes"),**result))
        summaries[-1]["pipeline_p99_ms"] = baseline_test["pipeline_p99_ms"]
        for slug,entry in per.items():
            cases.append(dict(pipeline=name,scenario=slug,**combine([entry])))
            if slug in {"crossing","reappearance","robot_moving"}:
                timelines.setdefault(slug,{})[name] = entry[1]
        print(name,"completed",flush=True)
    check_review()
    output = folder/"analysis"
    save_rows(output/"live_pipeline.csv",live)
    save_rows(output/"common_threshold_comparison.csv",common)
    save_rows(output/"model_comparison.csv",summaries)
    save_rows(output/"scenario_comparison.csv",cases)
    save_rows(output/"threshold_sweep.csv",threshold_rows)
    save_rows(output/"selected_thresholds.csv",selected)
    rankings = sorted(summaries,key=rank_key)
    lightweight = {name for name in sorted(MODELS,key=lambda model:parameters.get(model,float("inf")))[:2]
                   if name in parameters}
    selection = dict(server_candidate=rankings[0]["pipeline"],
                     server_priority=[r["pipeline"] for r in rankings],
                     on_device_candidates=[r["pipeline"] for r in rankings if r["pipeline"] in lightweight],
                     interpretation="보류 지표와 표본 수를 함께 확인한다." if separate else
                     "같은 영상을 활용한 탐색 결과이며 독립 일반화 검증이 필요하다.")
    write_json(output/"model_selection.json",selection)
    plots(output,summaries,cases,threshold_rows,timelines,live)
    state.update(state="complete",completed_pipelines=len(summaries),publication="pending",reused_replay_jobs=reused_jobs)
    make_report(folder,state,selection,summaries)
    write_json(state_path,state)


def main():
    os.environ.setdefault("OMP_NUM_THREADS","1")
    os.environ.setdefault("MKL_NUM_THREADS","1")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prepare",action="store_true")
    parser.add_argument("--prepare-live",action="store_true",help="Prepare reusable unscored live replay for ready videos")
    parser.add_argument("--allow-sparse-events",action="store_true",
                        help="Require all base samples and Reappearance events, using saved event-near frames only")
    parser.add_argument("--freeze-review",action="store_true",help="Use one verified review snapshot throughout the run")
    parser.add_argument("--device",default="cuda:0")
    parser.add_argument("--resume",metavar="RUN_ID")
    parser.add_argument("--analysis-only",metavar="RUN_ID",help="Refresh analysis from an existing completed run")
    parser.add_argument("--publish",action="store_true",help="Publish aggregates to the dedicated Re-ID parent")
    opts = parser.parse_args()
    cfg, videos = settings(), load_videos()
    review, review_hashes = read_review_snapshot()
    _, _, _, _, issues = validate_review(videos,review,cfg,allow_sparse_events=opts.allow_sparse_events)
    if opts.prepare:
        prepare(videos,cfg,review,issues)
        return
    if opts.prepare_live:
        prepare_live(videos,review,cfg,opts.device)
        return
    run_id = opts.analysis_only or opts.resume or new_id()
    if not RUN_ID.fullmatch(run_id):
        parser.error("Invalid run ID")
    folder = OUT/"runs"/run_id
    if opts.analysis_only:
        from report import refresh_analysis
        refresh_analysis(folder)
    else:
        if issues:
            print("수동 검토 대기",*issues,sep="\n")
            raise SystemExit(2)
        run(folder,videos,review,cfg,opts.device,opts.allow_sparse_events,opts.freeze_review,review_hashes)
    failed = None
    if opts.publish:
        from report import publish
        try:
            publish(folder)
        except (OSError,ValueError,RuntimeError) as error:
            failed = str(error)
            state = json.loads((folder/"run_manifest.json").read_text())
            state.update(publication="failed",publication_error=failed)
            write_json(folder/"run_manifest.json",state)
    bundle(folder)
    if failed:
        raise SystemExit(f"로컬 ZIP 생성 완료. Confluence 게시 실패: {failed}")


if __name__=="__main__":
    main()
