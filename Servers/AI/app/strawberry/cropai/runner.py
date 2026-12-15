"""Sequential baseline plus bounded asynchronous inspection, no distributed runtime."""
import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict
import json
from pathlib import Path
import time
import uuid
import zlib
import subprocess
import cv2
import numpy as np
from .adapters import FruitDetector, MockDetector, Tracker, deduplicate, configure_runtime
from .contracts import FramePacket, InspectionRequest, result_for, json_default
from .disease import DiseaseAnalyzer, MockInspector
from .remote import RemoteInspector
from .state import ObjectStore
from .configuration import load_config
from .video import H264Writer

class Pipeline:
    def __init__(self, detector, tracker, inspector=None, config=None):
        self.detector,self.tracker=detector,tracker
        self.inspections=inspector if isinstance(inspector,list) else [(inspector,{})] if inspector else []
        self.inspector=self.inspections[0][0] if self.inspections else None
        self.config=config or {};self.scope=None
        if self.config.get('execution','sequential') not in ('sequential','async'):
            raise ValueError('execution must be sequential or async')
        if self.config.get('max_pending',2)<1:raise ValueError('max_pending must be positive')
        self.store=ObjectStore(**self.config.get('state',{}))
        self.async_mode=self.config.get('execution','sequential')=='async'
        self.pool=ThreadPoolExecutor(max_workers=1) if self.async_mode else None
        self.pending={};self.counters=Counter();self.timings=[]
        self.starts={};self.e2e=[];self.applied=[];self.frame_keys=set()
        self.session_frames=0
        for key in ('max_result_age_frames','max_result_age_seconds'):
            if key in self.config and self.config[key]<0:raise ValueError(key+' must be nonnegative')

    def reset(self,scope):
        self.tracker.reset();self.store.reset();self.scope=scope;self.frame_keys.clear();self.session_frames=0
        # Running work cannot be force-cancelled. Its old-session result is rejected.
        for future in self.pending:future.cancel()

    def _inspect(self,req,inspector):
        try:
            result=inspector.inspect(req)
            if result.request_id!=req.request_id or result.frame_key!=req.frame_key or result.track_id!=req.track_id or result.kind!=req.kind:
                raise ValueError('inspection response identity/kind mismatch')
            return result
        except Exception as exc:return result_for(req,getattr(inspector,'model_id','inspection'),status='failed',error=str(exc))

    def _apply(self,result):
        start=self.starts.pop(result.request_id,None)
        age=time.monotonic()-start if start is not None else None
        same_scope=(result.source_id,result.session_id)==self.scope
        frame_limit=self.config.get('max_result_age_frames',self.config.get('max_queue_age_frames',30))
        second_limit=self.config.get('max_result_age_seconds',3.)
        stale=same_scope and (self.store.latest-result.frame_id>frame_limit or (age is not None and age>second_limit))
        if stale:
            self.counters['stale_results']+=1
            self.applied.append(dict(result=asdict(result),accepted=False,drop_reason='stale_result'))
            self.counters['inspection_completed']+=1
            self.counters['inspection_failed']+=result.status!='ok'
            if age is not None:self.e2e.append(age*1000)
            return
        accepted=self.store.apply(result)
        self.applied.append(dict(result=asdict(result),accepted=accepted))
        self.counters['inspection_completed']+=1
        self.counters['inspection_failed']+=result.status!='ok'
        if age is not None:self.e2e.append(age*1000)

    def drain(self,wait=False):
        for future,request in list(self.pending.items()):
            if wait or future.done():
                if future.cancelled():self.starts.pop(request.request_id,None)
                else:self._apply(future.result())
                del self.pending[future]

    def process(self,packet):
        if self.scope!=(packet.source_id,packet.session_id):self.reset((packet.source_id,packet.session_id))
        # Must reject duplicates/out-of-order inputs BEFORE calling the tracker.
        if packet.key in self.frame_keys or packet.frame_id<=self.store.latest:
            self.counters['duplicate_or_old_frames']+=1;return None
        # Monotonic frame guard already rejects every older frame, so retain one key.
        self.frame_keys={packet.key}
        start=time.perf_counter();t=start
        errors={}
        try:
            detections=self.detector.infer(packet)
            if len({d.detection_id for d in detections})!=len(detections):raise ValueError('duplicate detection IDs')
        except Exception as exc:
            errors['detector']=str(exc);self.counters['detector_failed']+=1;detections=[]
        detection_ms=(time.perf_counter()-t)*1000;t=time.perf_counter()
        raw_detection_count=len(detections)
        detections=deduplicate(detections,**self.config.get('nms',{}))
        self.counters['detections_before_nms']+=raw_detection_count
        self.counters['detections_after_nms']+=len(detections)
        self.counters['detections_suppressed']+=raw_detection_count-len(detections)
        nms_ms=(time.perf_counter()-t)*1000;t=time.perf_counter()
        try:
            tracks=self.tracker.update(packet,detections)
            if len({t.track_id for t in tracks})!=len(tracks):raise ValueError('duplicate track IDs')
        except Exception as exc:
            errors['tracker']=str(exc);self.counters['tracker_failed']+=1;tracks=[]
        tracking_ms=(time.perf_counter()-t)*1000
        self.store.begin(packet,detections,tracks)
        for future,req in list(self.pending.items()):
            if packet.frame_id-req.frame_id>self.config.get('max_queue_age_frames',30) and future.cancel():
                self.starts.pop(req.request_id,None);del self.pending[future]
                self.counters['stale_queued_requests']+=1
        self.drain()
        for inspector,overrides in self.inspections:
            self._schedule(packet,tracks,inspector,{**self.config,**overrides})
        elapsed=(time.perf_counter()-start)*1000
        self.timings.append(dict(frame_id=packet.frame_id,detection_ms=detection_ms,nms_ms=nms_ms,
            tracking_ms=tracking_ms,process_ms=elapsed,capture_to_output_ms=max(0,(time.monotonic()-packet.capture_timestamp)*1000)))
        self.counters['frames']+=1;self.session_frames+=1
        return dict(source_id=packet.source_id,session_id=packet.session_id,frame_id=packet.frame_id,
            robot_id=packet.robot_id,camera_id=packet.camera_id,
            capture_timestamp=packet.capture_timestamp,image_size=packet.image_size,
            postprocess=dict(before=raw_detection_count,after=len(detections),policy=self.config.get('nms',{})),
            detections=[asdict(d) for d in detections],tracks=[asdict(t) for t in tracks],state=self.store.snapshot(),errors=errors,
            timings=self.timings[-1])

    def _schedule(self,packet,tracks,inspector,policy):
        every=policy.get('inspection_every',1)
        if every<1:raise ValueError('inspection_every must be positive')
        if self.session_frames%every==0:
            requests=[]
            if policy.get('inspection_scope','frame')=='roi':
                for track in tracks:
                    if not track.observed:continue
                    x1,y1,x2,y2=map(int,track.bbox);w,h=packet.image_size
                    x1,y1=max(x1,0),max(y1,0);x2,y2=min(x2,w),min(y2,h)
                    if x2<=x1 or y2<=y1:continue
                    roi=packet.image[y1:y2,x1:x2].copy()
                    # Optional quality selection, expressed in ORIGINAL image pixels.
                    quality=policy.get('quality',{})
                    if min(roi.shape[:2])<quality.get('min_size',0) or cv2.Laplacian(roi,cv2.CV_64F).var()<quality.get('min_sharpness',0):
                        self.counters['quality_skipped']+=1;continue
                    requests.append(InspectionRequest(str(uuid.uuid4()),*packet.key,roi,track_id=track.track_id,
                                                      kind=policy.get('inspection_kind','roi_attribute'),transform=(1.,1.,float(x1),float(y1))))
            else:requests=[InspectionRequest(str(uuid.uuid4()),*packet.key,packet.image.copy(),kind=policy.get('inspection_kind','disease'))]
            for req in requests:
                if self.pool and len(self.pending)>=self.config.get('max_pending',2):
                    self.counters['inspection_queue_drops']+=1;continue
                self.starts[req.request_id]=time.monotonic()
                self.counters['inspection_submitted']+=1
                if self.pool:self.pending[self.pool.submit(self._inspect,req,inspector)]=req
                else:self._apply(self._inspect(req,inspector))

    def close(self):
        self.drain(wait=True)
        if self.pool:self.pool.shutdown()
        self.store.finish()

    def metrics(self):
        def stats(values):
            return dict(mean=float(np.mean(values)),p50=float(np.median(values)),p95=float(np.quantile(values,.95))) if values else None
        metrics={key:stats([t[key] for t in self.timings]) for key in
                 ('detection_ms','nms_ms','tracking_ms','process_ms','capture_to_output_ms')}
        metrics.update(counters=dict(self.counters),inspection_roundtrip_ms=stats(self.e2e),
                       final_state=self.store.snapshot())
        return metrics

def build(config):
    dc=config.get('detector',{'type':'mock'})
    if dc.get('type') not in ('mock','yolo'):raise ValueError('unknown detector type')
    detector=MockDetector() if dc.get('type')=='mock' else FruitDetector(dc)
    tc=config.get('tracker',{'type':'mock'})
    tracker=Tracker(tc['type'],tc.get('config'))
    inspections=[]
    for ic in config.get('inspections',[config.get('inspection',{'type':'none'})]):
        inspector=build_inspector(ic)
        if inspector:inspections.append((inspector,ic.get('policy',{})))
    return Pipeline(detector,tracker,inspections,config.get('policy',{}))

def build_inspector(ic):
    if ic['type']=='none':inspector=None
    elif ic['type']=='mock':inspector=MockInspector(ic.get('fail',False))
    elif ic['type']=='disease':inspector=DiseaseAnalyzer(ic)
    elif ic['type']=='remote':inspector=RemoteInspector(ic['endpoint'],ic.get('timeout',3),ic.get('codec','.png'))
    else:raise ValueError('unknown inspector')
    if inspector and ic.get('model_id') and ic['type']!='remote':inspector.model_id=ic['model_id']
    return inspector

def run(config,input_path,output,limit=0):
    import psutil
    configure_runtime()
    import torch,ultralytics,hashlib,sys
    seed=config.get('seed',42);np.random.seed(seed);torch.manual_seed(seed)
    output=Path(output)
    output.mkdir(parents=True,exist_ok=False)
    (output/'config.json').write_text(json.dumps(config,ensure_ascii=False,indent=2))
    load_start=time.monotonic();pipeline=build(config);model_load_seconds=time.monotonic()-load_start
    manifest=dict(seed=seed,python=sys.version,torch=torch.__version__,ultralytics=ultralytics.__version__,
                  cuda_available=torch.cuda.is_available(),cuda_runtime=torch.version.cuda,
                  disease_source_hash=getattr(pipeline.inspector,'source_hash',None),weights={})
    for component in ('detector','inspection'):
        for name,value in config.get(component,{}).items():
            if name in ('weights','resnet','v2b','type_model') and value and Path(value).is_file():
                manifest['weights'][str(value)]=hashlib.sha256(Path(value).read_bytes()).hexdigest()
    (output/'manifest.json').write_text(json.dumps(manifest,indent=2))
    capture=cv2.VideoCapture(int(input_path) if str(input_path).isdigit() else str(input_path))
    if not capture.isOpened():raise ValueError('cannot open '+str(input_path))
    fps=capture.get(cv2.CAP_PROP_FPS) or 30
    writer=None;session=str(uuid.uuid4());wall=time.monotonic();fid=0;frame_times=[]
    proc=psutil.Process();proc.cpu_percent();peak_rss=0;cpu=[];gpu=[]
    try:
        import torch
        if torch.cuda.is_available():torch.cuda.reset_peak_memory_stats()
        with (output/'frames.jsonl').open('w') as records:
            while not limit or fid<limit:
                t=time.perf_counter();ok,image=capture.read()
                if not ok:break
                frame_times.append((time.perf_counter()-t)*1000)
                fid+=1
                stride=config.get('policy',{}).get('frame_stride',1)
                if stride<1:raise ValueError('frame_stride must be positive')
                if (fid-1)%stride:
                    pipeline.counters['input_frame_skips']+=1;continue
                packet=FramePacket(str(input_path),session,fid,time.monotonic(),image)
                record=pipeline.process(packet)
                record['media_timestamp_s']=(fid-1)/fps
                records.write(json.dumps(record,ensure_ascii=False,default=json_default)+'\n')
                from ultralytics.utils.plotting import Annotator, colors
                annotator=Annotator(image.copy(),line_width=2)
                states={s['track_id']:s for s in record['state']['objects']}
                for track in record['tracks']:
                    x1,y1,x2,y2=map(int,track['bbox']);state=states[track['track_id']]
                    ripe=state['ripeness_observations'][-1]['label'] if state['ripeness_observations'] else 'unknown'
                    color=colors(zlib.crc32(track['track_id'].encode())%20,True)
                    annotator.box_label((x1,y1,x2,y2),f"#{track['track_id']} {ripe} {state['inspection_status']}",color=color)
                overlay=annotator.result()
                if writer is None:
                    writer=H264Writer(output/'annotated.mp4',fps/stride,(image.shape[1],image.shape[0]))
                writer.write(overlay)
                if fid==1:cv2.imwrite(str(output/'preview.jpg'),overlay)
                peak_rss=max(peak_rss,proc.memory_info().rss);cpu.append(proc.cpu_percent())
                if torch.cuda.is_available():
                    sample=dict(frame=fid,allocated=torch.cuda.memory_allocated(),reserved=torch.cuda.memory_reserved())
                    if fid%30==1:
                        smi=subprocess.run(['nvidia-smi','--query-gpu=utilization.gpu,memory.used','--format=csv,noheader,nounits'],capture_output=True,text=True,timeout=5)
                        sample['device_utilization_percent_and_memory_mib']=smi.stdout.strip()
                    gpu.append(sample)
        pipeline.close()
        elapsed=time.monotonic()-wall;metrics=pipeline.metrics()
        metrics.update(input_fps_declared=fps,decoded_frames=fid,wall_seconds=elapsed,model_load_seconds=model_load_seconds,
            pipeline_fps=pipeline.counters['frames']/elapsed if elapsed else 0,offline=not str(input_path).isdigit(),
            detection_fps_compute=1000/metrics['detection_ms']['mean'] if metrics['detection_ms'] and metrics['detection_ms']['mean'] else None,
            tracking_updates=pipeline.counters['frames'],inspection_fps=pipeline.counters['inspection_completed']/elapsed,
            cpu_process_percent_mean=float(np.mean(cpu)) if cpu else None,peak_rss_bytes=peak_rss,
            gpu_peak_allocated=torch.cuda.max_memory_allocated() if torch.cuda.is_available() else None,
            gpu_samples=gpu,decode_ms=frame_times,
            network_bytes_sent=sum(getattr(i,'bytes_sent',0) for i,_ in pipeline.inspections),
            network_bytes_received=sum(getattr(i,'bytes_received',0) for i,_ in pipeline.inspections))
        (output/'metrics.json').write_text(json.dumps(metrics,ensure_ascii=False,indent=2,default=json_default))
        (output/'inspections.json').write_text(json.dumps(pipeline.applied,ensure_ascii=False,indent=2,default=json_default))
        manifest['detector_runtime']=getattr(pipeline.detector,'last_inference',None)
        manifest['additional_nms']=config.get('policy',{}).get('nms',{})
        manifest['video_output']='ffmpeg libx264 / yuv420p / faststart'
        (output/'manifest.json').write_text(json.dumps(manifest,indent=2,default=json_default))
    finally:
        capture.release()
        if writer:writer.close()
        if pipeline.pool:pipeline.pool.shutdown(wait=True)
    return metrics

def main():
    import yaml
    ap=argparse.ArgumentParser();ap.add_argument('--config',required=True);ap.add_argument('--input',required=True)
    ap.add_argument('--output',required=True);ap.add_argument('--limit',type=int,default=0)
    args=ap.parse_args();config=load_config(args.config)
    metrics=run(config,args.input,args.output,args.limit)
    print(json.dumps({k:metrics[k] for k in ('decoded_frames','wall_seconds','pipeline_fps','counters')},indent=2))

if __name__=='__main__':main()
