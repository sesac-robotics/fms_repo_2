"""Run real detector, appearance encoder and tracker on all approved offline frames."""
from collections import Counter,defaultdict
from datetime import datetime,timezone
import json
from pathlib import Path
import sys
from time import perf_counter

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
from person_following.settings import RESULTS,SOURCE,load_settings
from person_following.pipeline import Following,Models,draw
from person_following.video import Video
from calibrate import camera_group,capture_features,evaluate
from io_data import DATA,OUT as PHASE4,approved_videos,read_csv,sha256,write_json
from analysis import percentiles,rate,save_rows
from review_groups import overlap
import cv2
import psutil


def score(data,label):
    if label is None:
        return None
    if label["status"]=="uncertain":
        return "uncertain"
    if label["status"]=="absent":
        return "wrong_absent" if data["target_visible"] else "correct_absent"
    if not data["target_visible"]:
        return "miss"
    if not label.get("bbox"):
        return "unknown_target_bbox"
    return "correct" if overlap(data["bbox"],json.loads(label["bbox"]))>=.50 else "wrong_present"


def timing_summary(rows):
    fields=("detection_ms","detector_forward_ms","reid_ms","reid_forward_ms","tracking_ms","target_information_ms",
            "capture_ms","processing_latency_ms","end_to_end_ms")
    metrics={field.removesuffix("_ms")+suffix:value for field in fields
             for suffix,value in zip(("_mean_ms","_p95_ms","_p99_ms"),percentiles(rows,field))}
    metrics["effective_fps"]=1000*len(rows)/sum(r["end_to_end_ms"] for r in rows)
    return metrics


def performance(folder,models,cfg,approved,profile):
    prior=PHASE4/"runs"/cfg["phase4_run"]
    reference=json.loads((prior/"run_manifest.json").read_text())
    for name,digest in reference["inputs"]["review"].items():
        if sha256(prior/"inputs"/name)!=digest:
            raise ValueError("Reviewed reference checksum mismatch")
    initial={r["video"]:dict(frame=int(r["initialization_frame"]),bbox=json.loads(r["bbox"]))
             for r in read_csv(prior/"inputs/target_initialization.csv")}
    truth=defaultdict(dict)
    for row in read_csv(prior/"inputs/target_ground_truth.csv"):
        truth[row["video"]][int(row["frame_index"])]=row
    wanted=list(reference["inputs"]["videos"])
    if set(wanted)-approved or len(wanted)!=7 or len(initial)!=6:
        raise ValueError("Consent or expected evaluation inventory differs")
    output=[]
    summaries=[]
    losses=[]
    audit=[]
    proc=psutil.Process()
    gpu=models.encoder.device.type=="cuda"
    torch=models.encoder.torch
    if gpu:
        torch.cuda.reset_peak_memory_stats(models.encoder.device)
    for clip in wanted:
        if sha256(SOURCE/clip)!=reference["inputs"]["videos"][clip]:
            raise ValueError("Evaluation source video checksum mismatch")
        source=SOURCE/clip
        scenario=clip.split("/")[1] if clip.startswith("dynamic/") else "negative"
        group=camera_group(json.loads(source.with_suffix(".json").read_text(encoding="utf-8")))
        matched=group and all(group[k]==profile[k] for k in group)
        run=Following(models,cfg,"offline-"+scenario,profile=profile if matched else None,seed=initial.get(clip))
        video=Video(source)
        out=folder/"clips"/scenario
        out.mkdir(parents=True,exist_ok=True)
        writer=None
        rows=[]
        peak_rss=proc.memory_info().rss
        try:
            with (out/"targets.jsonl").open("w",encoding="utf-8") as file:
                while (frame:=video.read()) is not None:
                    result=run.process(frame)
                    data={key:value for key,value in result.items() if key not in {"detections","tracks","candidate","timing","last_seen"}}
                    label=truth[clip].get(frame.index)
                    grade=score(result,label) if frame.index>initial.get(clip,{"frame":-1})["frame"] else None
                    if label:
                        audit.append(dict(scenario=scenario,frame_index=frame.index,manual_status=label["status"],outcome=grade))
                    rows.append(dict(scenario=scenario,**data,**result["timing"],persons=len(result["detections"]),
                                     tracks=len(result["tracks"]),manual_status=label["status"] if label else "",
                                     manual_result=grade))
                    file.write(json.dumps(result,ensure_ascii=False,allow_nan=False,separators=(",",":"))+"\n")
                    if result["event"]=="lost":
                        last=result["last_seen"]
                        losses.append(dict(scenario=scenario,frame_index=frame.index,last_seen_frame=last["frame_index"] if last else None,
                                           lost_direction=result["lost_direction"],reason=result["loss_reason"],
                                           evidence=result["loss_evidence"],direction_ground_truth="unavailable"))
                    if frame.index%8==0:
                        peak_rss=max(peak_rss,proc.memory_info().rss)
                    if writer is None:
                        writer=cv2.VideoWriter(str(out/"tracked.mp4"),cv2.VideoWriter_fourcc(*"mp4v"),
                                               video.fps,frame.image.shape[:2][::-1])
                        if not writer.isOpened():
                            raise OSError("Annotated video encoder not available")
                    writer.write(draw(frame.image,result))
        finally:
            video.close()
            if writer is not None:
                writer.release()
        if scenario!="negative" and run.seed_outcome!="matched_by_iou":
            raise ValueError(f"Frozen seed could not be matched to current detector: {scenario}")
        save_rows(out/"frames.csv",rows)
        output.extend(rows)
        summaries.append(summary(rows,scenario,ram_peak=peak_rss))
        print(scenario,len(rows),"full integrated frames",flush=True)
    memory=dict(ram_peak_sampled_bytes=max(row.pop("ram_peak") for row in summaries),
                gpu_peak_allocated_bytes=torch.cuda.max_memory_allocated(models.encoder.device) if gpu else None,
                gpu_peak_reserved_bytes=torch.cuda.max_memory_reserved(models.encoder.device) if gpu else None)
    metrics=summary(output,"all",**memory)
    save_rows(folder/"integrated_summary.csv",[metrics,*summaries])
    save_rows(folder/"loss_events.csv",losses)
    save_rows(folder/"manual_review_audit.csv",audit)
    save_rows(folder/"manual_cached_reference.csv",
              [r for r in read_csv(prior/"analysis/model_comparison.csv") if r["pipeline"]==cfg["reid"]])
    return metrics


def summary(rows,scenario,**extra):
    judged=Counter(r["manual_result"] for r in rows if r["manual_result"])
    states=Counter(r["target_state"] for r in rows)
    present=judged["correct"]+judged["miss"]+judged["wrong_present"]+judged["unknown_target_bbox"]
    absent=judged["correct_absent"]+judged["wrong_absent"]
    wrong=judged["wrong_present"]+judged["wrong_absent"]
    evaluable=present+absent-judged["unknown_target_bbox"]
    return dict(scenario=scenario,frames=len(rows),**timing_summary(rows),**extra,
                target_visible=sum(r["target_visible"] for r in rows),valid_distance=sum(r["distance_valid"] for r in rows),
                calibrated_bearing_frames=sum(r["bearing_deg"] is not None for r in rows),
                zero_detection_frames=sum(not r["persons"] for r in rows),present_verified=present,correct=judged["correct"],
                wrong=wrong,evaluable=evaluable,unknown_target_bbox=judged["unknown_target_bbox"],uncertain=judged["uncertain"],
                target_correct_rate=rate(judged["correct"],present),wrong_target_rate=rate(wrong,evaluable),
                target_absent_reviewed=absent,target_absent_activation=judged["wrong_absent"],
                lost_events=sum(r["event"]=="lost" for r in rows),recovered_events=sum(r["event"]=="recovered" for r in rows),
                state_transitions=sum(a["target_state"]!=b["target_state"] and a["scenario"]==b["scenario"] for a,b in zip(rows,rows[1:])),
                **{state.lower()+"_frames":states[state] for state in ("UNINITIALIZED","TRACKING","LOST","RECOVERY_CANDIDATE")})


def main():
    cfg=load_settings()
    run=datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    folder=RESULTS/"runs"/run
    folder.mkdir(parents=True)
    write_json(folder/"manifest.json",dict(state="running",run=run))
    cfg["tracker_config_sha256"]=sha256(ROOT/cfg["tracker_config"])
    cfg["phase5_config_sha256"]=sha256(ROOT/cfg["phase5_config"])
    models=Models(cfg)
    approved=approved_videos(DATA/"consented_videos.csv")
    warm=Video(SOURCE/next(p for p in sorted(approved) if p.startswith("dynamic/")))
    try:
        frame=warm.read()
        for _ in range(12):
            models.infer(frame.image)
    finally:
        warm.close()
    frames,group=capture_features(approved,SOURCE,models.detector,cfg["distance"])
    profile,predictions,clips,distance_summary=evaluate(frames,group,cfg["distance"])
    write_json(folder/"distance_profile.json",profile)
    save_rows(folder/"distance_static_features.csv",frames)
    save_rows(folder/"distance_holdout_predictions.csv",predictions)
    save_rows(folder/"distance_by_clip.csv",clips)
    save_rows(folder/"distance_summary.csv",distance_summary)
    print("Static fit selected",profile["method"],flush=True)
    metrics=performance(folder,models,cfg,approved,profile)
    write_json(folder/"manifest.json",dict(state="complete",run=run,config=cfg,metrics=metrics,
               distance_method=profile["method"],static_clips=18,static_frames=len(frames),
               live_detector=True,live_reid=True,detector_cache_used=False,embedding_cache_used=False,device=cfg["device"],
               artifacts="clips/<scenario>/{frames.csv,targets.jsonl,tracked.mp4}",distance_ground_plane_validated=False,
               optical_intrinsics_available=cfg["camera_calibration"] is not None,loss_direction_manually_verified=False))
    print("COMPLETED",run,flush=True)


if __name__=="__main__":
    main()
