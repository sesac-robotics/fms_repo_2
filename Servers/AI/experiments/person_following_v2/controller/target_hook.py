"""Direct local immutable packet hook; ROS owner alone drains this mailbox."""
import json
import queue
import threading
import time


class TargetHook:
    def __init__(self):
        self.slot=queue.Queue(maxsize=1)
        self.retired=threading.Event()
        self.replaced=0

    def offer(self, target):
        if self.retired.is_set(): return False
        wire=target.wire if hasattr(target,'wire') else target
        if not isinstance(wire,str) or len(wire)>8192: raise ValueError('bounded immutable v1 wire required')
        # Serialize snapshot at receipt. Final controller performs strict validation.
        json.loads(wire)
        try:self.slot.get_nowait();self.replaced+=1
        except queue.Empty:pass
        self.slot.put_nowait((wire,time.monotonic_ns()))
        return not self.retired.is_set()

    def close(self):
        self.retired.set()

    def drain(self, core):
        if self.retired.is_set(): core.stop();return
        try:wire,received=self.slot.get_nowait()
        except queue.Empty:return
        if self.retired.is_set():core.stop();return
        core.receive(json.loads(wire),received)
