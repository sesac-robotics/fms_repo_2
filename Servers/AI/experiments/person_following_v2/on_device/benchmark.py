"""Offline, CPU-only file benchmark. Explicit local NCNN export required."""
import argparse
import json
import math
from pathlib import Path
import resource
import time
from observation import Publisher, reserve_epoch


def percentile(values, fraction):
    return sorted(values)[min(len(values)-1, math.ceil(len(values)*fraction)-1)] if values else None


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--model', type=Path, required=True)
    p.add_argument('--video', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--detect-every', type=int, default=3)
    p.add_argument('--frames', type=int, default=100)
    p.add_argument('--observations', type=Path, required=True)
    p.add_argument('--stale-ms', type=float, required=True)
    p.add_argument('--epoch-dir', type=Path, required=True)
    a = p.parse_args()
    if not a.model.is_dir() or not list(a.model.glob('*.param')) or not list(a.model.glob('*.bin')):
        p.error('Provide an existing NCNN export directory; export/download is forbidden')
    if not a.video.is_file() or a.detect_every < 1 or a.frames < 1:
        p.error('Existing offline file and positive limits required')
    import cv2
    from ultralytics import YOLO
    model = YOLO(str(a.model), task='detect')
    publisher = Publisher('on-device-offline', int(a.stale_ms*1e6), reserve_epoch(a.epoch_dir))
    observations = a.observations.open('x')
    cap = cv2.VideoCapture(str(a.video))
    if not cap.isOpened():
        raise RuntimeError('Cannot open offline input')
    detector, tracker_times, age = [], [], []
    tracker = None
    last_detection = None
    confidence = 0.
    stale_frames = 0
    lost = 0
    start = time.monotonic_ns()
    cpu = time.process_time()
    try:
        for index in range(a.frames):
            ok, frame = cap.read()
            if not ok:
                break
            tick = time.monotonic_ns()
            bbox = None
            evidence = 'none'
            if index % a.detect_every == 0:
                evidence = 'detector'
                result = model.predict(frame, imgsz=320, device='cpu', classes=[0], verbose=False)[0]
                detector.append((time.monotonic_ns()-tick)/1e6)
                tracker = None
                if len(result.boxes):
                    box = result.boxes.xyxy[result.boxes.conf.argmax()].tolist()
                    x, y, right, bottom = box
                    bbox = (x, y, right, bottom)
                    confidence = float(result.boxes.conf.max())
                    tracker = cv2.TrackerMIL_create()
                    tracker.init(frame, tuple(map(int, (x, y, right-x, bottom-y))))
                    last_detection = tick
            elif tracker is not None:
                evidence = 'tracker'
                ok, tracked = tracker.update(frame)
                tracker_times.append((time.monotonic_ns()-tick)/1e6)
                if not ok:
                    tracker = None
                else:
                    x, y, w, h = tracked
                    bbox = (x, y, x+w, y+h)
            now = time.monotonic_ns()
            stale = last_detection is not None and now-last_detection > publisher.stale_ns
            stale_frames += stale
            if stale:
                tracker = None
            height, width = frame.shape[:2]
            normalized = [max(0., min(1., v/scale)) for v, scale in
                          zip(bbox, (width, height, width, height))] if bbox else None
            if normalized and (normalized[0] >= normalized[2] or normalized[1] >= normalized[3]):
                normalized = None
            payload = publisher.publish(index, tick, normalized, confidence if evidence == 'detector' else 0.,
                                        now_ns=now, status='invalid')
            # Evidence remains outside the fixed v1 observation schema.
            observations.write(json.dumps(dict(evidence=evidence, observation=json.loads(payload)))+'\n')
            lost += tracker is None
            if tracker is not None and last_detection is not None:
                age.append((time.monotonic_ns()-last_detection)/1e6)
    finally:
        cap.release()
        observations.close()
    elapsed = (time.monotonic_ns()-start)/1e9
    def stats(items):
        return {str(q): percentile(items, q) for q in (.5, .95, .99)}
    thermal = Path('/sys/class/thermal/thermal_zone0/temp')
    report = dict(detector_ms=stats(detector), tracker_ms=stats(tracker_times),
                  detection_age_ms=stats(age), lost_frames=lost,
                  stale_frames=stale_frames,
                  cpu_percent_one_core=100*(time.process_time()-cpu)/elapsed,
                  peak_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
                  temperature_end_c=float(thermal.read_text())/1000 if thermal.exists() else None,
                  synchronization_uncertainty='N/A: offline file; local monotonic processing only',
                  accuracy=None, distance=None, elapsed_s=elapsed)
    with a.output.open('x') as handle:
        json.dump(report, handle, indent=2)


if __name__ == '__main__':
    main()
