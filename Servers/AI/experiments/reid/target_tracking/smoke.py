"""Verify the integrated tracker and each existing encoder on synthetic input."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

import numpy as np

from io_data import OUT, SETTINGS, TRACKER_YAML, settings, sha256, tracker_settings, write_csv, write_json
from pipeline import Encoder, ExternalDeepOCSORT, Target
from models.adapters import MODELS


def once(model, device):
    encoder = Encoder(model,device) if model != "baseline" else None
    tracker = ExternalDeepOCSORT(bool(encoder))
    decision = Target((0,1),settings()["gallery"],bool(encoder))
    image = np.random.default_rng(42).integers(0,256,(240,320,3),dtype=np.uint8)
    low = dict(index=0,bbox=(210,20,262,124),confidence=.20)
    person = dict(index=1,bbox=(42,20,110,150),confidence=.96)
    feats = None
    index_verified = False
    loss = False
    for frame, detections in enumerate(([low,person],[person],[],[])):
        feats = encoder(image,detections)[0] if encoder else None
        tracks, ids = tracker.frame(detections,image,feats)
        output = decision.step(frame,detections,tracks,ids,feats)
        if frame == 0:
            assert output["target"]["detection_index"] == 1 and 1 in ids
            if encoder:
                matched = next(t for t in tracker.tracked_stracks if t.track_id==ids[1])
                assert np.allclose(matched.curr_feat,feats[1],atol=1e-6)
            index_verified = True
        if frame == 1:
            assert output["target"]["detection_index"] == 1
        if frame == 2:
            assert output["state"] == "LOST" and output["target"] is None
            loss = True
    return dict(pipeline=model,status="passed",device=device if encoder else "cpu",
                embedding_dim=encoder.dimension if encoder else 0, track_index_verified=index_verified,
                lost_state_verified=loss)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device",default="cuda:0")
    parser.add_argument("--worker",choices=["baseline",*MODELS])
    args = parser.parse_args()
    if args.worker:
        print(json.dumps(once(args.worker,args.device)))
        return
    rows = []
    for name in ("baseline",*MODELS):
        env = dict(os.environ,OMP_NUM_THREADS="1",MKL_NUM_THREADS="1")
        result = subprocess.run([sys.executable,__file__,"--worker",name,"--device",args.device],
                                text=True,capture_output=True,env=env,timeout=180)
        if result.returncode:
            rows.append(dict(pipeline=name,status="failed",device=args.device,embedding_dim="",
                             track_index_verified=False,lost_state_verified=False))
            print(result.stderr,flush=True)
        else:
            rows.append(json.loads(result.stdout.strip().splitlines()[-1]))
        print(name,rows[-1]["status"],flush=True)
    write_csv(OUT/"preparation/integration_smoke.csv",rows,tuple(rows[0]))
    write_json(OUT/"preparation/integration_manifest.json",
               dict(state="passed" if all(r["status"]=="passed" for r in rows) else "failed",
                    input="deterministic synthetic RGB; no participant targets or accuracy measurements",
                    tracker_yaml_sha256=sha256(TRACKER_YAML),tracker=tracker_settings(),
                    experiment_sha256=sha256(SETTINGS),pipelines=rows))
    if any(r["status"]!="passed" for r in rows):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
