"""Local OpenCV inputs for inspection. The core can also accept frames directly."""
import math
from pathlib import Path
from threading import Condition, Thread
import time

import cv2


def video_frames(path, fps, stop):
    path = Path(path)
    if not path.is_file():
        raise ValueError(f"Video must be a local file: {path}")
    capture = cv2.VideoCapture(str(path))
    try:
        if not capture.isOpened():
            raise RuntimeError(f"Cannot open video: {path}")
        source_fps = capture.get(cv2.CAP_PROP_FPS)
        if not math.isfinite(source_fps) or source_fps <= 0:
            raise RuntimeError("Video does not report a valid nominal frame rate")
        expected = capture.get(cv2.CAP_PROP_FRAME_COUNT)
        index = 0
        next_sample = 0
        while not stop.is_set():
            ok, frame = capture.read()
            if not ok:
                if index == 0 or (math.isfinite(expected) and index + 1 < expected):
                    raise RuntimeError(f"Video decoding stopped early at frame {index}")
                break
            timestamp = index / source_fps
            if not fps or timestamp * fps + 1e-9 >= next_sample:
                next_sample = math.floor(timestamp * fps + 1e-9) + 1
                yield frame, index, timestamp
            index += 1
    finally:
        capture.release()


def webcam_frames(device, fps, stop):
    """Capture continuously; a one-frame slot overwrites input during inference."""
    if device.isdecimal():
        source = int(device)
    elif Path(device).is_char_device():
        source = device
    else:
        raise ValueError("Camera must be a local device index or character device path")
    ready = Condition()
    latest = None
    failure = None
    closing = False
    started = time.monotonic()
    last_received = started

    def capture_latest():
        nonlocal latest, failure, last_received
        capture = None
        try:
            capture = cv2.VideoCapture(source)
            if not capture.isOpened():
                raise RuntimeError(f"Cannot open webcam: {device}")
            capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            index = 0
            while not stop.is_set():
                with ready:
                    if closing:
                        break
                ok, frame = capture.read()
                if not ok:
                    raise RuntimeError(f"Cannot read webcam: {device}")
                now = time.monotonic()
                with ready:
                    latest = (frame, index, now - started)
                    last_received = now
                    ready.notify()
                index += 1
        except Exception as exc:
            with ready:
                failure = exc
                ready.notify()
        finally:
            if capture is not None:
                capture.release()

    worker = Thread(target=capture_latest, name="inspection-webcam", daemon=True)
    worker.start()
    next_sample = started
    last_index = -1
    try:
        while not stop.is_set():
            with ready:
                now = time.monotonic()
                if failure is not None:
                    raise failure
                if now - last_received > 10:
                    raise TimeoutError(f"No frames received from webcam: {device}")
                if latest is None or latest[1] == last_index or now < next_sample:
                    ready.wait(timeout=0.10)
                    continue
                item = latest
            last_index = item[1]
            next_sample = now + (1 / fps if fps else 0.0)
            yield item
    finally:
        with ready:
            closing = True
        worker.join(timeout=3)
