"""Bounded offline Pi benchmark; no target identity or control output."""
import argparse
import hashlib
import json
from pathlib import Path
import resource
import time
import cv2
import numpy as np
from ncnn_adapter import DirectNCNN, preprocess, decode_yolo26_raw

p = argparse.ArgumentParser()
p.add_argument('--mode', choices=['smoke', 'detect', 'track'], required=True)
p.add_argument('--frames', type=int, required=True)
p.add_argument('--seconds', type=float, default=115)
a = p.parse_args()
root = Path('/home/pinky/pf-v2-ncnn-1207')
video = root/'input/selected.mp4'
assert hashlib.sha256(video.read_bytes()).hexdigest() == '1dd14201e4224c7e6ec94ab0d9b591d790d7d579c6cee96547e7aa2183f64c08'
model = DirectNCNN(root/'model/model.ncnn.param', root/'model/model.ncnn.bin',
                   'in0', 'out0', verified_raw=True, threads=2)
cap = cv2.VideoCapture(str(video))
assert cap.isOpened()
def temp():
    return float(Path('/sys/class/thermal/thermal_zone0/temp').read_text())/1000
temperature = [temp()]
start = time.monotonic()
cpu = time.process_time()
latency, detector_ms, tracker_ms, ages, evidence = [], [], [], [], []
tracker = None
last_detection = None
for i in range(a.frames):
    if time.monotonic()-start >= a.seconds:
        break
    begin = time.monotonic()
    ok, frame = cap.read()
    if not ok:
        break
    tick = time.monotonic()
    if a.mode != 'track' or i % 3 == 0:
        detections = model.detect(frame)
        detector_ms.append((time.monotonic()-tick)*1000)
        last_detection = time.monotonic()
        evidence.append(dict(frame=i, kind='detector', people=len(detections)))
        tracker = None
        # Timing candidate only: highest confidence reselected on each detection.
        # This is not operator target selection or target continuity.
        if a.mode == 'track' and detections:
            box = max(detections, key=lambda d:d['confidence'])['bbox_xyxy']
            h, w = frame.shape[:2]
            x, y, r, b = [v*s for v, s in zip(box, (w,h,w,h))]
            tracker = cv2.TrackerMIL_create()
            tracker.init(frame, tuple(map(int, (x,y,r-x,b-y))))
    elif tracker is not None:
        ok, _ = tracker.update(frame)
        tracker_ms.append((time.monotonic()-tick)*1000)
        evidence.append(dict(frame=i, kind='tracker', success=bool(ok)))
        if not ok:
            tracker = None
    else:
        evidence.append(dict(frame=i, kind='no-tracker'))
    now = time.monotonic()
    ages.append((now-last_detection)*1000 if last_detection is not None else None)
    latency.append((now-begin)*1000)
    temperature.append(temp())
    if a.mode == 'smoke' and i == 0:
        tensor, geometry = preprocess(frame)
        with model.net.create_extractor() as ex:
            ex.input('in0', model.ncnn.Mat(tensor))
            code, out = ex.extract('out0')
            assert code == 0
            actual = np.array(out, copy=True)
        expected = np.load(root/'reference_ncnn.npy')
        parity = dict(shape=list(actual.shape), max_abs=float(np.abs(actual-expected).max()),
                      allclose=bool(np.allclose(actual,expected,rtol=1e-3,atol=0.02)))
        reference_people = decode_yolo26_raw(expected, geometry)
        actual_people = decode_yolo26_raw(actual, geometry)
        parity.update(reference_people=reference_people, actual_people=actual_people)
        parity['decoded_pass'] = (len(actual_people)==len(reference_people) and all(
            np.max(np.abs(np.array(x['bbox_xyxy'])-y['bbox_xyxy'])) <= .01 and
            abs(x['confidence']-y['confidence']) <= .02
            for x,y in zip(actual_people,reference_people)))
        print('PARITY',json.dumps(parity),flush=True)
        assert parity['decoded_pass'], parity
elapsed = time.monotonic()-start
cap.release()
def stats(values):
    return {str(q):float(np.percentile(values,q)) if values else None for q in (50,95,99)}
report = dict(mode=a.mode, frames=len(latency), elapsed_s=elapsed,
              requested_frames=a.frames, stopped_by_time=len(latency)<a.frames and elapsed>=a.seconds,
              fps=len(latency)/elapsed, file_read_plus_processing_ms=stats(latency),
              detector_preprocess_inference_decode_ms=stats(detector_ms), tracker_update_ms=stats(tracker_ms),
              evidence_age_ms=stats([v for v in ages if v is not None]),
              evidence_age_over_200ms=sum(v>200 for v in ages if v is not None),
              cpu_percent_one_core=100*(time.process_time()-cpu)/elapsed,
              peak_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
              temperature_start_c=temperature[0], temperature_end_c=temperature[-1], temperature_max_c=max(temperature),
              threads=2, control_status='invalid', target_id=None, accuracy=None,
              scope='offline processing; file read is not sensor capture or E2E', evidence=evidence)
if a.mode == 'smoke':
    report['cross_arch_first_frame_parity'] = parity
with (root/'results'/f'{a.mode}.json').open('x') as f:
    json.dump(report,f,indent=2)
print(json.dumps({k:v for k,v in report.items() if k!='evidence'}),flush=True)
