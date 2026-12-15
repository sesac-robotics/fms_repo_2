"""Drop-in Phase 9 Flask service. Run separately from the existing app."""
import atexit
import logging
import os
from threading import Condition, Event, Thread
import time

import cv2
from flask import Flask, Response
from libcamera import Transform
from picamera2 import Picamera2

app = Flask(__name__)
ready = Condition()
shutdown = Event()
latest = None


def clock_offset():
    before = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
    realtime = time.time_ns()
    after = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
    return realtime - (before+after)//2, after-before


def capture():
    global latest
    sequence, last_ns = 0, 0
    try:
        with Picamera2() as camera:
            config = camera.create_video_configuration(main={"size": (640, 480), "format": "RGB888"},
                                                         transform=Transform(hflip=1, vflip=1), queue=False)
            camera.configure(config)
            camera.start()
            while not shutdown.is_set():
                offset_before, uncertainty_before = clock_offset()
                with camera.captured_request() as request:
                    offset, uncertainty = clock_offset()
                    sensor = request.get_metadata().get("SensorTimestamp")
                    image = request.make_array("main")
                if (not isinstance(sensor, int) or sensor <= last_ns or
                    max(uncertainty, uncertainty_before) > 2_000_000 or abs(offset-offset_before) > 5_000_000):
                    continue
                last_ns = sensor
                stamp = sensor + offset
                ok, jpeg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 85])
                if not ok:
                    continue
                sequence += 1
                with ready:
                    latest = sequence, stamp, jpeg.tobytes()
                    ready.notify_all()
    except Exception:
        logging.exception("Camera capture ended")
        shutdown.set()
        with ready:
            ready.notify_all()


def frames():
    last = 0
    while not shutdown.is_set():
        with ready:
            found = ready.wait_for(lambda: shutdown.is_set() or latest and latest[0] > last, timeout=2)
            if shutdown.is_set():
                return
            if not found:
                continue
            sequence, stamp, jpeg = latest
            last = sequence
        if not 0 <= time.time_ns()-stamp <= 300_000_000:
            continue
        headers = (f"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: {len(jpeg)}\r\n"
                   f"X-Frame-ID: {sequence}\r\nX-Capture-Timestamp-Ns: {stamp}\r\n"
                   "X-Clock-Domain: unix_realtime_ns\r\n\r\n")
        yield headers.encode("ascii") + jpeg + b"\r\n"


@app.get("/")
def index():
    return '<!doctype html><title>Camera</title><img alt="Live camera" src="/video_feed">'


@app.get("/video_feed")
def video_feed():
    return Response(frames(), content_type="multipart/x-mixed-replace; boundary=frame",
                    headers={"Cache-Control": "no-store"})


if __name__ == "__main__":
    worker = Thread(target=capture, daemon=True)
    worker.start()
    atexit.register(shutdown.set)
    app.run(host=os.environ.get("CAMERA_HOST", "0.0.0.0"),
            port=int(os.environ.get("CAMERA_PORT", "5000")), threaded=True, use_reloader=False)
