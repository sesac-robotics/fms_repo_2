"""Run the unchanged Hybrid pipeline on the seven frozen evaluation videos."""
from ast import literal_eval
from collections import Counter, defaultdict
import csv
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
from person_following.pipeline import Following, Models
from person_following.settings import load_settings
from person_following.video import Video

sys.path.insert(0, str(ROOT/"experiments/reid/event_driven"))
from run import COUNTS, PROFILE, inputs
from calibrate import camera_group

OUT = ROOT/"results/person_following/control_interface"
PHASE6 = PROFILE.parent/"loss_events.csv"
PHASE7 = ROOT/"results/reid/event_driven/benchmark/hybrid_1/frames.csv"


def read_csv(path):
    with path.open(newline="") as handle:
        return list(csv.DictReader(handle))


def main():
    cfg = load_settings()
    assert cfg["reid_execution"]["mode"] == "hybrid" and cfg.get("spatial")
    assert cfg["camera_calibration"] is None
    clips, manifest = inputs(cfg)
    prior = defaultdict(list)
    for row in read_csv(PHASE7):
        prior[row["scenario"]].append(row)
    markers = defaultdict(list)
    for row in read_csv(PHASE6):
        markers[row["scenario"]].append(dict(phase="Phase 6", frame_index=int(row["frame_index"]), direction=row["lost_direction"]))
    assert sum(map(len, markers.values())) == 14
    profile = json.loads(PROFILE.read_text())
    OUT.mkdir(parents=True, exist_ok=True)
    models = Models(cfg)
    summaries, events = [], []
    with (OUT/"frames.jsonl").open("w") as output:
        for case, clip in clips.items():
            group = camera_group(json.loads(clip["path"].with_suffix(".json").read_text()))
            match = group and all(group[key] == profile[key] for key in group)
            pipeline = Following(models, cfg, case, profile if match else None, clip["seed"])
            video = Video(clip["path"])
            counts = Counter()
            try:
                while (frame := video.read()) is not None:
                    data = pipeline.process(frame)
                    old = prior[case][frame.index]
                    for key, previous in (("target_state","target_state"),("event","tracker_event"),("track_id","target_track_id")):
                        assert (str(data[key]) if data[key] is not None else "") == old[previous], (case,frame.index,key)
                    assert data["bbox"] == (literal_eval(old["target_bbox"]) if old["target_bbox"] else None)
                    assert data["bearing_deg"] is None and not data["bearing_valid"]
                    assert data["control_status"]=="STOP" and not data["control_input_valid"]
                    assert data["data_age_ms"] is None
                    if not data["target_visible"]:
                        assert all(data[key] is None for key in ("bbox","bearing_deg","normalized_center_error",
                                                                 "distance_m","distance_error_m"))
                    if data["distance_valid"]:
                        assert data["distance_method"].startswith("bbox_")
                        assert data["distance_error_m"] == data["distance_m"] - cfg["spatial"]["desired_distance_m"]
                    counts["frames"] += 1
                    counts["visible"] += data["target_visible"]
                    counts["bbox_distance_valid"] += data["distance_valid"]
                    counts["bearing_valid"] += data["bearing_valid"]
                    counts["control_valid"] += data["control_input_valid"]
                    if data["event"] == "lost":
                        counts["loss_events"] += 1
                        counts[data["lost_direction"]] += 1
                        marker = dict(phase="Phase 8 Hybrid",frame_index=frame.index,direction=data["lost_direction"])
                        markers[case].append(marker)
                        events.append(dict(scenario=case,**marker,reason=data["loss_reason"],evidence=data["loss_evidence"],
                                           last_seen=data["last_seen"]))
                    data = {key:value for key,value in data.items() if key not in {"detections","tracks","candidate"}}
                    output.write(json.dumps(dict(scenario=case,**data),allow_nan=False,separators=(",",":"))+"\n")
            finally:
                video.close()
            assert counts["frames"] == COUNTS[case] == len(prior[case])
            summaries.append(dict(scenario=case,**{k:counts[k] for k in ("frames","visible","bbox_distance_valid",
                                   "bearing_valid","control_valid","loss_events","LEFT","RIGHT","UNKNOWN")}))
            print(case, dict(counts), flush=True)
    (OUT/"loss_events.json").write_text(json.dumps(events,indent=2))
    (OUT/"loss_review.json").write_text(json.dumps(dict(markers),indent=2))
    (OUT/"manifest.json").write_text(json.dumps(dict(manifest,phase7_frame_parity=True, lidar_input="unavailable",
                                                spatial=cfg["spatial"], baseline_loss_events=14),indent=2))
    with (OUT/"summary.csv").open("w",newline="") as handle:
        writer = csv.DictWriter(handle,summaries[0])
        writer.writeheader()
        writer.writerows(summaries)


if __name__ == "__main__":
    main()
