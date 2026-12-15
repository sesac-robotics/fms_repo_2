"""Read frame metadata from Flask multipart JPEG without changing legacy video inputs."""
from datetime import datetime, timezone
from email.message import Message
from http.client import HTTPException
from time import monotonic, time_ns
from urllib.request import urlopen

import cv2
import numpy as np

from ..video import Frame, LatestVideo

MAX_JPEG_BYTES = 4 * 1024 * 1024
CLOCK = "unix_realtime_ns"


def parts(response):
    content_type = Message()
    content_type["Content-Type"] = response.headers.get("Content-Type", "")
    boundary = content_type.get_param("boundary")
    if not boundary or content_type.get_content_type() != "multipart/x-mixed-replace":
        raise ValueError("Expected a multipart MJPEG stream")
    delimiter = b"--" + boundary.encode("ascii")
    while line := response.readline(4097):
        if len(line) > 4096:
            raise ValueError("Oversized multipart line")
        if line.rstrip() == delimiter + b"--":
            return
        if line.rstrip() != delimiter:
            if line.strip():
                raise ValueError("Invalid multipart delimiter")
            continue
        headers = {}
        for _ in range(32):
            line = response.readline(4097)
            if line in (b"\r\n", b"\n"):
                break
            if not line or len(line) > 4096 or b":" not in line:
                raise ValueError("Invalid MJPEG frame header")
            key, value = line.split(b":", 1)
            headers[key.decode("ascii").lower()] = value.strip().decode("ascii")
        else:
            raise ValueError("Too many MJPEG frame headers")
        if "content-length" in headers:
            size = int(headers["content-length"])
            if not 0 < size <= MAX_JPEG_BYTES:
                raise ValueError("Invalid JPEG size")
            jpeg = response.read(size)
            if len(jpeg) != size:
                raise OSError("Truncated JPEG")
        else:
            # Older Flask streams terminate each JPEG with CRLF and a boundary.
            # A raw JPEG always terminates with the JPEG EOI marker.
            payload = bytearray()
            while len(payload) <= MAX_JPEG_BYTES:
                chunk = response.readline(8192)
                if not chunk:
                    raise OSError("Truncated legacy JPEG")
                payload.extend(chunk)
                if payload.endswith((b"\xff\xd9\r\n", b"\xff\xd9\n")):
                    break
            else:
                raise ValueError("Oversized legacy JPEG")
            jpeg = bytes(payload).rstrip(b"\r\n")
        yield headers, jpeg


class TimestampedVideo(LatestVideo):
    def __init__(self, url):
        self.input_fps = None
        self.disconnected = False
        self.connection_epoch = 0
        self.duplicates = self.sequence_gaps = self.overwritten = 0
        super().__init__(url, "mjpeg_lidar")

    def capture(self):
        last_stamp, index = 0, 0
        while not self.stop.is_set():
            last_id, last_arrival = -1, None
            epoch = self.connection_epoch+1
            try:
                with urlopen(self.source, timeout=2) as response:
                    for headers, jpeg in parts(response):
                        if self.stop.is_set():
                            break
                        arrival, received = monotonic(), time_ns()
                        image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
                        if image is None:
                            continue
                        domain = headers.get("x-clock-domain")
                        capture_ns = None
                        sequence = None
                        try:
                            sequence = int(headers["x-frame-id"])
                            stamp = int(headers["x-capture-timestamp-ns"])
                        except (KeyError, ValueError):
                            pass
                        else:
                            if sequence <= last_id or stamp <= last_stamp:
                                self.duplicates += 1
                                continue
                            if last_id >= 0:
                                self.sequence_gaps += max(0, sequence-last_id-1)
                            last_id = sequence
                            if domain == CLOCK and 946684800_000000000 <= stamp < 4102444800_000000000:
                                last_stamp = capture_ns = stamp
                        metadata = dict(frame_id=sequence, capture_ns=capture_ns, clock_domain=domain,
                                        receive_ns=received, camera_stream_epoch=epoch,
                                        capture_signature=headers.get("x-capture-signature"))
                        stamp_s = arrival-self.started
                        utc = datetime.fromtimestamp(capture_ns/1e9, timezone.utc).isoformat() if capture_ns else None
                        item = Frame(index, stamp_s, image, (monotonic()-arrival)*1000, arrival, utc,
                                     metadata=metadata, jpeg=jpeg)
                        index += 1
                        with self.condition:
                            if self.slot is not None and self.slot.index > self.cursor:
                                self.overwritten += 1
                            if last_arrival is not None and arrival > last_arrival:
                                rate = 1/(arrival-last_arrival)
                                self.input_fps = rate if self.input_fps is None else .2*rate+.8*self.input_fps
                            last_arrival = arrival
                            self.slot = item
                            self.connection_epoch = epoch
                            self.disconnected = False
                            self.condition.notify_all()
            except (OSError, ValueError, HTTPException):
                pass
            with self.condition:
                self.slot = None
                self.disconnected = True
                self.input_fps = None
                self.condition.notify_all()
            self.stop.wait(.25)
        with self.condition:
            self.ended = True
            self.condition.notify_all()
