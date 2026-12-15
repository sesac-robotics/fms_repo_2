"""Frame-sequential replay, cache validation and local annotated videos."""
import hashlib
import json
from pathlib import Path
from time import perf_counter

import cv2
import numpy as np
import psutil

from io_data import OUT, VIDEO, valid_detections, write_csv, write_json, atomic_write
from pipeline import ExternalDeepOCSORT, Target


def annotate(image, tracks, decision, index, latency):
    canvas = image.copy()

    def box(item, color, label):
        if item:
            x,y,r,b = map(int,item["bbox"])
            cv2.rectangle(canvas,(x,y),(r,b),color,2)
            cv2.putText(canvas,label,(x,max(16,y-4)),cv2.FONT_HERSHEY_SIMPLEX,.48,color,1,cv2.LINE_AA)

    for track in tracks:
        box(track,(125,230,120),f"T{track['track_id']}")
    box(decision["candidate"],(40,125,255),"CANDIDATE")
    box(decision["target"],(50,234,255),"TARGET")
    score = decision["similarity"]
    stamp = f"F{index} {decision['state']} {decision['event']} {latency:.2f} ms"
    stamp += f" cos {score:.3f}" if score is not None else ""
    cv2.rectangle(canvas,(0,0),(canvas.shape[1],32),(20,30,27),-1)
    cv2.putText(canvas,stamp,(5,22),cv2.FONT_HERSHEY_SIMPLEX,.53,(245,245,245),1,cv2.LINE_AA)
    return canvas


def signature(value):
    return hashlib.sha256(json.dumps(value,sort_keys=True).encode()).hexdigest()


class Cached:
    def __init__(self, key, read=True):
        self.file = OUT/"embedding_cache"/(signature(key)+".npz")
        self.samples = []
        self.input = None
        if read and self.file.is_file():
            with np.load(self.file, allow_pickle=False) as archive:
                self.input = (archive["offsets"],archive["indices"],archive["features"])

    def frame(self, i, detections):
        offsets, indices, features = self.input
        left,right = offsets[i:i+2]
        if list(indices[left:right]) != [d["index"] for d in detections]:
            raise ValueError("Cached embedding detection indices differ from the current frame")
        rows = features[left:right]
        if len(rows) and (not np.isfinite(rows).all() or not np.allclose(np.linalg.norm(rows,axis=1),1,atol=1e-4)):
            raise ValueError("Invalid cached embedding")
        return rows

    def store(self):
        offsets = np.cumsum([0]+[len(idx) for idx,_ in self.samples],dtype=np.int64)
        indices = np.concatenate([np.asarray(idx,dtype=np.int32) for idx,_ in self.samples])
        features = np.concatenate([f for _,f in self.samples])
        atomic_write(self.file, lambda handle: np.savez_compressed(handle,offsets=offsets,indices=indices,features=features),
                     binary=True)


def run_video(video, item, initial, policy, output, model=None, encoder=None, cache_key=None,
              force_live=False, render=False):
    cache = Cached(cache_key,read=not force_live) if model else None
    cached = bool(cache and cache.input is not None and not force_live)
    if model and not cached and encoder is None:
        raise ValueError("The fresh encoder is required on a cache miss")
    stage = "cached_embedding" if cached else "live_embedding" if model else "disabled"
    stamp = signature([video,initial,policy,cache_key,stage,render])
    state = output/"complete.json"
    if state.is_file() and (output/"frames.csv").is_file() and (not render or (output/"tracking.mp4").is_file()):
        previous = json.loads(state.read_text())
        if previous["signature"] == stamp:
            return previous
    output.mkdir(parents=True,exist_ok=True)
    tracker, target = ExternalDeepOCSORT(bool(model)), Target(initial,policy,bool(model))
    capture = cv2.VideoCapture(str(VIDEO/video))
    writer, pending = None, output/"tracking.part.mp4"
    process = psutil.Process()
    peak_ram = process.memory_info().rss
    gpu = encoder is not None and encoder.device.type == "cuda" and not cached
    if gpu:
        encoder.torch.cuda.reset_peak_memory_stats(encoder.device)
    rows = []
    try:
        fps = float(capture.get(cv2.CAP_PROP_FPS))
        if not capture.isOpened() or not np.isfinite(fps) or fps <= 0:
            raise ValueError(f"Unavailable source video or FPS: {video}")
        for index, raw in sorted(item["frames"].items()):
            ok, image = capture.read()
            if not ok:
                raise OSError(f"Source stopped before CSV frame {index}")
            start = perf_counter()
            detections = valid_detections(raw, image.shape)
            result, inference_ms, preprocessing_ms = None, None, None
            observe = cache is not None and (index % policy["inference_interval"] == 0 or
                                             (initial and index == initial[0]))
            if observe:
                if cached:
                    result = cache.frame(index, detections)
                else:
                    result, inference_ms, preprocessing_ms = encoder(image, detections)
                    cache.samples.append(([d["index"] for d in detections], result))
            elif cache and not cached:
                cache.samples.append(([],np.empty((0,encoder.dimension),dtype=np.float32)))
            tracker_start = perf_counter()
            tracks, private_ids = tracker.frame(detections,image,result)
            tracking_ms = (perf_counter()-tracker_start)*1000
            decision = target.step(index,detections,tracks,private_ids,result)
            elapsed = (perf_counter()-start)*1000
            selected, candidate = decision["target"] or {}, decision["candidate"] or {}
            rows.append(dict(video=video,frame_index=index,detections=len(detections),track_count=len(tracks),
                             target_track_id=selected.get("track_id"),target_detection_index=selected.get("detection_index"),
                             target_bbox=json.dumps(selected["bbox"]) if selected else "",
                             candidate_track_id=candidate.get("track_id"),
                             candidate_detection_index=candidate.get("detection_index"),
                             candidate_bbox=json.dumps(candidate["bbox"]) if candidate else "",
                             state=decision["state"],event=decision["event"],transition=int(decision["transition"]),
                             similarity=decision["similarity"],margin=decision["margin"],adaptive_size=decision["adaptive_size"],
                             preprocessing_ms=preprocessing_ms,inference_ms=inference_ms,
                             embeddings_extracted=len(detections) if observe and not cached else 0,
                             embeddings_used=len(detections) if result is not None else 0,
                             tracking_ms=tracking_ms,pipeline_ms=elapsed,tracks=json.dumps(tracks,separators=(",",":"))))
            peak_ram = max(peak_ram,process.memory_info().rss)
            if render:
                if writer is None:
                    writer = cv2.VideoWriter(str(pending),cv2.VideoWriter_fourcc(*"mp4v"),fps,(image.shape[1],image.shape[0]))
                    if not writer.isOpened():
                        raise OSError("Cannot encode result video")
                writer.write(annotate(image,tracks,decision,index,elapsed))
    finally:
        capture.release()
        if writer is not None:
            writer.release()
    if cache and not cached:
        cache.store()
    if render:
        pending.replace(output/"tracking.mp4")
    write_csv(output/"frames.csv", rows, tuple(rows[0]))
    meta = dict(video=video,scenario=item["scenario"],category=item["category"],fps=fps,initialization=initial,
                signature=stamp,stage=stage,frame_count=len(rows),ram_peak_sampled_bytes=peak_ram,
                vram_peak_allocated_bytes=encoder.torch.cuda.max_memory_allocated(encoder.device) if gpu else None,
                vram_peak_reserved_bytes=encoder.torch.cuda.max_memory_reserved(encoder.device) if gpu else None,
                detector_inference_included=False, source_decode_included=False, visualization_included=False,
                embedding_cache=str(cache.file) if cache else None)
    write_json(state,meta)
    return meta
