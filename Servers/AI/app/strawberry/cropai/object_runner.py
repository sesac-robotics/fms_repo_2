"""Standalone video runner; A remains the preserved full-frame baseline runner."""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import subprocess
import time
import uuid
import zlib
from collections import deque
import cv2
import numpy as np
from .configuration import load_config
from .adapters import FruitDetector,MockDetector,Tracker,configure_runtime
from .contracts import FramePacket,Detection,TrackedObject,json_default
from .object_models import build_object_model
from .object_pipeline import ObjectPipeline
from .video import H264Writer


def run_objects(config,input_path,output,limit=0,replay=None):
    configure_runtime()
    import psutil,torch
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    (output/'config.json').write_text(json.dumps(config,ensure_ascii=False,indent=2))
    if config.get('mode','D')=='A':
        raise ValueError('A baseline uses python -m cropai.runner with configs/baseline_A.yaml')
    load_start=time.monotonic()
    detector=None if replay else MockDetector() if config['detector']['type']=='mock' else FruitDetector(config['detector'])
    tracker=Tracker(config.get('tracker',{}).get('type','botsort'),config.get('tracker',{}).get('config'))
    models=[(build_object_model(c),c) for c in config.get('models',[])]
    load_seconds=time.monotonic()-load_start
    policy={**config.get('object',{}),'mode':config.get('mode','D')}
    pipeline=ObjectPipeline(detector,tracker,models,policy,output)
    cached={}
    if replay:
        records=json.loads((Path(replay)/'detections.json').read_text());tracks=json.loads((Path(replay)/'improved_tracks.json').read_text())
        cached={r['frame_id']:(r,t) for r,t in zip(records,tracks)}
        assert len(cached)==len(records)==len(tracks)
    cap=cv2.VideoCapture(int(input_path) if str(input_path).isdigit() else str(input_path))
    if not cap.isOpened():raise ValueError('cannot open input')
    fps=cap.get(cv2.CAP_PROP_FPS) or 30;sid=uuid.uuid4().hex;fid=0;writer=None
    elapsed=deque(maxlen=2048);rss=deque(maxlen=2048);cpu=deque(maxlen=2048);gpu=deque(maxlen=256);peak_rss=0;first_rss=None
    proc=psutil.Process();proc.cpu_percent();start=time.monotonic()
    if torch.cuda.is_available():torch.cuda.reset_peak_memory_stats()
    try:
        with (output/'frames.jsonl').open('w') as f:
            while not limit or fid<limit:
                before=time.monotonic();ok,image=cap.read()
                if not ok:break
                fid+=1;packet=FramePacket(str(input_path),sid,fid,time.monotonic(),image)
                ds=ts=None
                if replay:
                    raw,tr=cached[fid];assert tr['frame_id']==fid
                    from .replay import replay_frame
                    ds,ts,dropped=replay_frame(raw,tr);pipeline.counters['replay_link_drops']+=dropped
                row=pipeline.process(packet,detections=ds,tracks=ts,media_timestamp=(fid-1)/fps)
                elapsed.append((time.monotonic()-before)*1000)
                compact={k:v for k,v in row.items() if k!='objects'}
                compact['objects']=[dict(object_id=o['object_id'],track_id=o['track_id'],tracking=o['tracking'],
                    models={mid:dict(status=s['status'],aggregate=s['aggregate']) for mid,s in o['models'].items()}) for o in row['objects']]
                f.write(json.dumps(compact,default=json_default)+'\n')
                from ultralytics.utils.plotting import Annotator,colors
                annotator=Annotator(image.copy(),line_width=2)
                active={r['track_id']:r for r in row['objects'] if r['tracking']=='active'}
                for track in row['tracks']:
                    record=active.get(track['track_id'])
                    if record:
                        label=' '.join(mid+':'+s['display_status'] for mid,s in record['models'].items())
                        annotator.box_label(track['bbox'],'#'+track['track_id']+' '+label,color=colors(zlib.crc32(track['track_id'].encode())%20,True))
                if config.get('output_video',True):
                    if writer is None:writer=H264Writer(output/'annotated.mp4',fps,(image.shape[1],image.shape[0]))
                    writer.write(annotator.result())
                if fid in (1,31,61):cv2.imwrite(str(output/f'preview_{fid:06d}.jpg'),annotator.result())
                value=proc.memory_info().rss;rss.append(value);peak_rss=max(peak_rss,value)
                if first_rss is None:first_rss=value
                cpu.append(proc.cpu_percent())
                if torch.cuda.is_available() and fid%30==1:
                    sample=subprocess.run(['nvidia-smi','--query-gpu=utilization.gpu,memory.used','--format=csv,noheader,nounits'],capture_output=True,text=True,timeout=5)
                    gpu.append(dict(frame_id=fid,sample=sample.stdout.strip()))
        pipeline.close()
    finally:
        cap.release()
        if not pipeline.closed:pipeline.close()
        if writer:writer.close()
    duration=time.monotonic()-start
    metrics=pipeline.metrics();metrics.update(frames=fid,input_fps=fps,wall_seconds=duration,offline_fps=fid/max(duration,1e-9),
        model_load_seconds=load_seconds,
        replayed_detection_tracking=bool(replay),capture_clock='software read clock; observed_at is media seconds',
        per_frame_ms=dict(mean=float(np.mean(elapsed)),p95=float(np.quantile(elapsed,.95))) if elapsed else None,
        peak_rss_bytes=peak_rss,rss_first_bytes=first_rss,rss_samples=list(rss),cpu_process_percent_mean=float(np.mean(cpu)) if cpu else None,
        telemetry_note='Per-frame quantiles/CPU/RSS history: last 2048 frames; GPU history: last 256 samples; total wall FPS and peak RSS are session-wide',
        gpu_samples=list(gpu),gpu_peak_allocated=torch.cuda.max_memory_allocated() if torch.cuda.is_available() else None,
        finalization_note='Track-based execution completeness; not disease or full-surface accuracy')
    (output/'metrics.json').write_text(json.dumps(metrics,indent=2,default=json_default))
    return metrics


def main():
    p=argparse.ArgumentParser();p.add_argument('--config',required=True);p.add_argument('--input',required=True);p.add_argument('--output',required=True)
    p.add_argument('--limit',type=int,default=0);p.add_argument('--replay');a=p.parse_args();config=load_config(a.config)
    if config.get('mode')=='A':
        from .runner import run
        run(config,a.input,a.output,a.limit)
    else:
        r=run_objects(config,a.input,a.output,a.limit,a.replay)
        print(json.dumps({k:r[k] for k in ('mode','frames','offline_fps','final_objects','counters')},indent=2))


if __name__=='__main__':main()
