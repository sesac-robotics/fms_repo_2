"""CPU Python FrameSlot -> socketpair -> actual appsrc provenance path."""
import asyncio
import os
import socket
import struct
import subprocess
from camera_receive import Frame, FrameSlot

async def main():
    from pathlib import Path
    subprocess.run(['gst-launch-1.0', '-q', 'videotestsrc', 'num-buffers=1', '!', 'video/x-raw,width=16,height=16', '!', 'jpegenc', '!', 'filesink', 'location=synthetic.jpg'], check=True)
    slot = FrameSlot(asyncio.get_running_loop())
    slot.offer(Frame(42, Path('synthetic.jpg').read_bytes(), 789, 456, 'unix_realtime_ns', 123))
    frame = await slot.take()
    a,b = socket.socketpair()
    child = subprocess.Popen(['./test_python_appsrc'], pass_fds=(b.fileno(),), env=dict(os.environ,PFV2_FRAME_FD=str(b.fileno())), stdout=subprocess.PIPE)
    b.close()
    a.sendall(struct.pack('<7Q',0x325646504a504547,7,frame.sequence,frame.reported_frame_id,frame.reported_capture_ns,frame.receive_monotonic_ns,len(frame.jpeg))+frame.jpeg)
    a.shutdown(socket.SHUT_WR)
    output,_=child.communicate(timeout=3)
    a.close()
    assert child.returncode==0 and output.startswith(b'mapped 42 '), output
    print(output.decode().strip())

asyncio.run(main())
