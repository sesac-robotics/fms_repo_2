"""Thread-safe latest-frame UDP receiver for one selected robot and stream."""
import socket
import threading
import time
from .protocol import PAYLOAD, Reassembler

class Receiver:
    def __init__(self, host='0.0.0.0', port=5101, robot_id=None, stream_id=None, trace_frames=False):
        self.host,self.port,self.robot_id,self.stream_id=host,port,robot_id,stream_id
        self.trace_frames=trace_frames
        self.assembler=Reassembler();self.lock=threading.Lock();self.latest=None;self.completed_frames=[];self.stopped=threading.Event();self.sock=None;self.thread=None
    def start(self):
        self.sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);self.sock.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,4<<20);self.sock.bind((self.host,self.port));self.sock.settimeout(.25)
        self.thread=threading.Thread(target=self._run,daemon=True);self.thread.start();return self
    def _run(self):
        while not self.stopped.is_set():
            try:packet,_=self.sock.recvfrom(PAYLOAD+1)
            except socket.timeout:self.assembler.expire();continue
            except OSError:break
            self.assembler.stats['bytes'] += len(packet)
            result=self.assembler.feed(packet)
            if result:
                meta,jpeg=result
                if self.robot_id is not None and str(meta.get('robot_id'))!=str(self.robot_id):continue
                if self.stream_id is not None and meta.get('stream_id')!=self.stream_id:continue
                with self.lock:
                    if self.trace_frames:self.completed_frames.append((meta['stream_id'],meta['frame_id']))
                    self.latest=(meta,jpeg,time.monotonic())
    def get(self):
        with self.lock:return self.latest
    def close(self):
        self.stopped.set()
        if self.thread:self.thread.join(timeout=1)
        if self.sock:self.sock.close()
