"""Sequential file input and a single-slot latest-frame live buffer."""
from dataclasses import dataclass
from datetime import datetime,timezone
from threading import Condition, Event, Thread
from time import monotonic,perf_counter

import cv2


@dataclass(frozen=True)
class Frame:
    index: int
    timestamp: float
    image: object
    capture_ms: float
    arrival: float
    utc: str | None = None
    sensor: object | None = None
    metadata: dict | None = None
    jpeg: bytes | None = None


class Video:
    def __init__(self,source):
        self.cap=cv2.VideoCapture(str(source))
        self.fps=float(self.cap.get(cv2.CAP_PROP_FPS))
        self.frames=int(self.cap.get(cv2.CAP_PROP_FRAME_COUNT))
        self.index=0
        if not self.cap.isOpened() or self.fps<=0:
            self.close()
            raise OSError("Cannot open offline video or FPS")

    def read(self):
        before=perf_counter()
        ok,image=self.cap.read()
        if not ok:
            if self.frames and self.index!=self.frames:
                raise OSError("Offline video ended before its declared frame count")
            return None
        frame=Frame(self.index,self.index/self.fps,image,(perf_counter()-before)*1000,monotonic())
        self.index+=1
        return frame

    def close(self):
        self.cap.release()


class LatestVideo:
    def __init__(self,source,mode):
        self.source,self.mode=source,mode
        self.condition=Condition()
        self.stop=Event()
        self.slot=None
        self.cursor=-1
        self.ended=False
        self.started=monotonic()
        self.thread=Thread(target=self.capture,daemon=True)
        self.thread.start()

    def capture(self):
        cap=None
        try:
            if self.mode=="usb":
                cap=cv2.VideoCapture(int(self.source))
            else:
                options=[cv2.CAP_PROP_OPEN_TIMEOUT_MSEC,3000,cv2.CAP_PROP_READ_TIMEOUT_MSEC,1500]
                cap=cv2.VideoCapture(str(self.source),cv2.CAP_FFMPEG,options)
            cap.set(cv2.CAP_PROP_BUFFERSIZE,1)
            index=0
            while cap.isOpened() and not self.stop.is_set():
                before=perf_counter()
                ok,image=cap.read()
                if not ok:
                    break
                now=monotonic()
                item=Frame(index,now-self.started,image,(perf_counter()-before)*1000,now,
                           datetime.now(timezone.utc).isoformat())
                index+=1
                with self.condition:
                    self.slot=item
                    self.condition.notify_all()
        finally:
            if cap is not None:
                cap.release()
            with self.condition:
                self.ended=True
                self.condition.notify_all()

    def read(self):
        with self.condition:
            self.condition.wait_for(lambda:self.ended or self.stop.is_set() or
                                    self.slot is not None and self.slot.index>self.cursor,timeout=2)
            if self.slot is None or self.slot.index<=self.cursor:
                if self.ended:
                    raise OSError("Live input closed")
                return None
            self.cursor=self.slot.index
            return self.slot

    def close(self):
        self.stop.set()
        with self.condition:
            self.condition.notify_all()
        self.thread.join(timeout=5)
