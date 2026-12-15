"""Prepared only: consume one explicitly supplied existing HTTP MJPEG stream.

Never opens /dev/video, starts a service or reconnects. No sensor timestamp claim.
Caller must verify camera lease and hardware-stop evidence before starting.
"""
import threading
import time
from urllib.parse import urlparse
from urllib.request import urlopen


class LatestMJPEG:
    def __init__(self,url,parts_reader):
        if urlparse(url).scheme not in ('http','https'):
            raise ValueError('existing HTTP stream URL required')
        self.url = url
        self.parts_reader = parts_reader
        self.lock = threading.Lock()
        self.latest = None
        self.disconnected = True
        self.sequence = 0
        self.stop_event = threading.Event()

    def start(self):
        self.thread = threading.Thread(target=self._read,daemon=True)
        self.thread.start()

    def _read(self):
        import cv2
        import numpy as np
        try:
            with urlopen(self.url,timeout=2) as response:
                for headers, jpeg in self.parts_reader(response):
                    if self.stop_event.is_set():
                        break
                    frame = cv2.imdecode(np.frombuffer(jpeg,np.uint8),cv2.IMREAD_COLOR)
                    if frame is None:
                        continue
                    with self.lock:
                        self.sequence += 1
                        self.latest = dict(frame=frame,frame_sequence=self.sequence,
                            receive_time_ns=time.monotonic_ns(),capture_time_ns=None,
                            capture_clock_id=None,synchronization_uncertainty_ns=None)
                        self.latest['unverified_source_headers'] = {
                            key: headers.get(key) for key in ('x-frame-id','x-capture-timestamp-ns',
                                'x-clock-domain','x-capture-signature')}
                        self.disconnected = False
        finally:
            with self.lock:
                self.latest = None
                self.disconnected = True

    def take(self,max_arrival_age_ns):
        with self.lock:
            item, self.latest = self.latest, None
            if item is None or self.disconnected or time.monotonic_ns()-item['receive_time_ns'] > max_arrival_age_ns:
                return None
            return item

    def close(self):
        self.stop_event.set()
        with self.lock:
            self.latest = None
            self.disconnected = True
