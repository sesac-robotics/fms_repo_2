"""Exploratory distance calibration holding out complete capture distances."""
from collections import defaultdict
from hashlib import sha256
from statistics import median
import math

import numpy as np

from person_following.geometry import box_features,predict
from person_following.video import Video

METHODS=("height","width","area")


def camera_group(metadata):
    source=metadata.get("source")
    resolution=metadata.get("resolution",{})
    size=[resolution.get("width"),resolution.get("height")]
    if not source or not all(isinstance(value,int) and value>0 for value in size):
        return None
    return dict(source_fingerprint=sha256(source.encode()).hexdigest(),size=size)


def capture_features(approved,root,detector,gates):
    frames=[]
    groups={}
    for path in sorted(p for p in approved if p.startswith("static/")):
        import json
        source=root/path
        metadata=json.loads(source.with_suffix(".json").read_text(encoding="utf-8"))
        distance=metadata["distance_cm"]/100
        direction=metadata["direction"]
        if distance not in {.5,1,1.5,2,2.5,3} or direction not in {"front","back","side"}:
            raise ValueError("Unexpected Static distance/direction")
        key=(distance,direction)
        if key in groups:
            raise ValueError("Duplicate labeled static capture")
        groups[key]=camera_group(metadata)
        video=Video(source)
        try:
            while (frame:=video.read()) is not None:
                detections,_=detector.frame(frame.image)
                plausible=[d for d in detections if d["confidence"]>=gates["min_confidence"]]
                features=box_features(plausible[0]["bbox"],frame.image.shape,plausible[0]["confidence"],gates) if len(plausible)==1 else None
                frames.append(dict(distance_m=distance,direction=direction,frame_index=frame.index,
                                   valid_box=features is not None,**(features or {})))
        finally:
            video.close()
        print("Static",direction,distance,"processed",flush=True)
    if len(groups)!=18:
        raise ValueError(f"Expected 18 consented static captures, found {len(groups)}")
    grouping=list(groups.values())
    if grouping[0] is None or any(value!=grouping[0] for value in grouping):
        raise ValueError("Static camera source and resolution cannot be verified as shared")
    return frames,grouping[0]


def fit(frames,method):
    grouped=defaultdict(list)
    for row in frames:
        if row["valid_box"]:
            grouped[row["distance_m"],row["direction"]].append(row[method])
    if len({key[0] for key in grouped})<3:
        raise ValueError("Insufficient captured training distances")
    x=[median(values) for values in grouped.values()]
    y=[key[0] for key in grouped]
    slope,intercept=map(float,np.polyfit(np.log(x),np.log(y),1))
    if slope>=0:
        raise ValueError("Fit does not have a physically consistent inverse-size relationship")
    return dict(method=method,slope=slope,intercept=intercept,support=[min(x),max(x)],
                distance_support_m=[min(y),max(y)],training_clips=len(grouped))


def statistic(rows):
    errors=[abs(r["estimate_m"]-r["distance_m"]) for r in rows if r["estimate_m"] is not None]
    return dict(frames=len(rows),valid=len(errors),coverage=len(errors)/len(rows),
                mae_m=float(np.mean(errors)) if errors else None,
                rmse_m=float(np.sqrt(np.mean(np.square(errors)))) if errors else None)


def evaluate(frames,group,gates):
    predictions=[]
    for distance in sorted({r["distance_m"] for r in frames}):
        train=[r for r in frames if r["distance_m"]!=distance]
        test=[r for r in frames if r["distance_m"]==distance]
        models={key:fit(train,key) for key in METHODS}
        for row in test:
            values={key:predict(model,row[key],gates["support_tolerance"]) if row["valid_box"] else None
                    for key,model in models.items()}
            common=all(value is not None for value in values.values())
            predictions.extend(dict(method=key,distance_m=distance,direction=row["direction"],
                                    frame_index=row["frame_index"],estimate_m=value,common_support=common)
                               for key,value in values.items())
    per_video=[]
    for key in METHODS:
        for distance,direction in sorted({(r["distance_m"],r["direction"]) for r in predictions}):
            sample=[r for r in predictions if (r["method"],r["distance_m"],r["direction"])==(key,distance,direction)]
            per_video.append(dict(method=key,distance_m=distance,direction=direction,**statistic(sample)))
    summary=[]
    for key in METHODS:
        for direction in ("all","back","front","side"):
            selected=[r for r in predictions if r["method"]==key and (direction=="all" or r["direction"]==direction)]
            common=[r for r in selected if r["common_support"]]
            by_clip=[r for r in per_video if r["method"]==key and (direction=="all" or r["direction"]==direction)]
            evaluated=[r for r in by_clip if r["valid"]]
            summary.append(dict(method=key,direction=direction,**statistic(selected),
                                common_support_n=len(common),common_support_mae_m=statistic(common)["mae_m"] if common else None,
                                mean_clip_mae_m=float(np.mean([r["mae_m"] for r in evaluated])) if evaluated else None,
                                clips_evaluated=len(evaluated),clips=len(by_clip)))
    options=[r for r in summary if r["direction"]=="all" and r["common_support_mae_m"] is not None and r["valid"]]
    if not options:
        raise ValueError("No common held-out support for selecting a defensible distance method")
    selected=min(options,key=lambda r:(r["common_support_mae_m"],-r["coverage"]))
    profile=dict(fit(frames,selected["method"]),**group,mode="exploratory same-camera box calibration",
                 validation="leave_one_distance_out; all three direction clips held out",
                 selection="lowest pooled MAE on frames supported by all three methods")
    return profile,predictions,per_video,summary
