"""One persistent MJPEG GET and persistent v1 return; diagnostic receipt mode.

No camera/inference/control imports. Invalid receipts never grant target lock.
An inference integration must consume FrameSlot and preserve its provenance.
"""
import argparse
import asyncio
from dataclasses import dataclass
from email.message import Message
import json
from pathlib import Path
import threading
import time
from urllib.parse import urlsplit
from urllib.request import build_opener, HTTPRedirectHandler
from push import Latest
from session import Session

MAX_JPEG = 4*1024*1024


class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, request, fp, code, message, headers, newurl):
        raise ValueError('Camera redirects forbidden')


@dataclass(frozen=True)
class Frame:
    sequence: int
    jpeg: bytes
    receive_monotonic_ns: int
    reported_capture_ns: int | None
    reported_clock: str | None
    reported_frame_id: int | None


def parts(response):
    """Bounded multipart reader; urllib handles HTTP transfer chunking."""
    content = Message()
    content['Content-Type'] = response.headers.get('Content-Type', '')
    boundary = content.get_param('boundary')
    if content.get_content_type() != 'multipart/x-mixed-replace' or not boundary or len(boundary)>200:
        raise ValueError('Invalid multipart content type')
    delimiter = b'--'+boundary.encode('ascii')
    while True:
        line = response.readline(4097)
        if not line or line.rstrip() == delimiter+b'--':
            return
        if len(line)>4096 or line.strip() and line.rstrip()!=delimiter:
            raise ValueError('Invalid multipart delimiter')
        if not line.strip():
            continue
        headers = {}
        for _ in range(32):
            line = response.readline(4097)
            if line == b'\r\n':
                break
            if not line or len(line)>4096 or b':' not in line:
                raise ValueError('Invalid part headers')
            key, value = line.split(b':',1)
            key = key.decode('ascii').lower()
            if key in headers:
                raise ValueError('Duplicate part header')
            headers[key] = value.strip().decode('ascii')
        else:
            raise ValueError('Too many part headers')
        size = int(headers.get('content-length', '0'))
        if size:
            if not 0<size<=MAX_JPEG:
                raise ValueError('JPEG size invalid')
            jpeg = response.read(size)
            if len(jpeg)!=size:
                raise ValueError('Truncated JPEG')
        else:
            # Legacy Pinky stream has no per-part Content-Length or timestamps.
            data = bytearray()
            while len(data)<=MAX_JPEG:
                chunk = response.readline(8192)
                if not chunk:
                    raise ValueError('Truncated legacy JPEG')
                data.extend(chunk)
                if data.endswith(b'\xff\xd9\r\n'):
                    break
            else:
                raise ValueError('Oversized legacy JPEG')
            jpeg = bytes(data[:-2])
        if not jpeg.startswith(b'\xff\xd8') or not jpeg.endswith(b'\xff\xd9'):
            raise ValueError('Invalid JPEG markers')
        yield headers, jpeg


class FrameSlot:
    """One immutable frame and at most one queued event-loop notification."""
    def __init__(self, loop):
        self.loop, self.event = loop, asyncio.Event()
        self.lock = threading.Lock()
        self.slot = None
        self.pending = False
        self.replaced = 0

    def offer(self, frame):
        with self.lock:
            if self.slot is not None:
                self.replaced += 1
            self.slot = frame
            if not self.pending:
                self.pending = True
                self.loop.call_soon_threadsafe(self.event.set)

    async def take(self):
        await self.event.wait()
        with self.lock:
            frame, self.slot = self.slot, None
            self.pending = False
            self.event.clear()
            return frame


def metadata(headers):
    try:
        stamp = int(headers['x-capture-timestamp-ns'])
        sequence = int(headers['x-frame-id'])
        domain = headers['x-clock-domain']
        if stamp<=0 or sequence<0 or domain!='unix_realtime_ns':
            raise ValueError('Unsupported capture metadata')
        return stamp, domain, sequence
    except KeyError:
        return None, None, None


async def trial(args):
    address = urlsplit(args.camera_url)
    if (address.scheme not in ('http','https') or address.netloc!=args.allowed_camera_origin
            or address.path!='/video_feed' or address.query or address.username):
        raise ValueError('Exact approved camera origin and /video_feed required')
    output = Path(args.output)
    output.mkdir(exist_ok=False)
    session = Session(args.session_state)
    loop = asyncio.get_running_loop()
    frames = FrameSlot(loop)
    stop = threading.Event()
    ended = asyncio.Event()
    failure = []
    response_holder = []
    def capture():
        try:
            # Exactly one request, no automatic reconnect or periodic HTTP polling.
            with build_opener(NoRedirect()).open(args.camera_url, timeout=1) as response:
                if urlsplit(response.geturl()).netloc != args.allowed_camera_origin:
                    raise ValueError('Redirected camera origin')
                response_holder.append(response)
                previous = -1
                for index, (headers, jpeg) in enumerate(parts(response)):
                    if stop.is_set():
                        break
                    stamp, domain, camera_id = metadata(headers)
                    if camera_id is not None:
                        if camera_id<=previous:
                            raise ValueError('Regressed camera sequence')
                        previous = camera_id
                    frames.offer(Frame(index, jpeg, time.monotonic_ns(), stamp, domain, camera_id))
        except Exception as error:
            failure.append(type(error).__name__+': '+str(error))
        finally:
            loop.call_soon_threadsafe(ended.set)
    # Return connection is established before opening the camera request.
    _, writer = await asyncio.wait_for(asyncio.open_connection(args.return_host, args.return_port), 2)
    mailbox = Latest()
    sender = asyncio.create_task(mailbox.push(writer))
    worker = threading.Thread(target=capture, daemon=True)
    worker.start()
    count = 0
    try:
        with (output/'camera_provenance.jsonl').open('x') as trace:
            deadline = loop.time()+args.seconds
            while count<args.frames and loop.time()<deadline and not ended.is_set():
                if sender.done():
                    sender.result()
                    raise ConnectionError('Return consumer disconnected')
                try:
                    frame = await asyncio.wait_for(frames.take(), min(.5, deadline-loop.time()))
                except asyncio.TimeoutError:
                    raise TimeoutError('Camera receive expired')
                clock_id = ('camera-reported:'+address.netloc+':'+frame.reported_clock
                            if frame.reported_clock else 'unknown-original-sensor-capture')
                item = dict(schema_version=1, source='deepstream-camera-receipt', source_epoch=session.epoch,
                            sequence=count, frame_sequence=frame.sequence, capture_clock_id=clock_id,
                            capture_time_ns=frame.reported_capture_ns or 0, publish_time_ns=time.monotonic_ns(),
                            target_id=None, lock_generation=0, status='invalid', bbox_xyxy=None,
                            confidence=0., range_m=None, bearing_rad=None)
                mailbox.offer(item)
                trace.write(json.dumps(dict(jpeg_bytes=len(frame.jpeg),
                    camera_frame_id=frame.reported_frame_id, reported_capture_ns=frame.reported_capture_ns,
                    reported_clock=frame.reported_clock, receive_monotonic_ns=frame.receive_monotonic_ns,
                    exposure_provenance_verified=False, synchronization_uncertainty_ns=None,
                    observation=item))+'\n')
                count += 1
    finally:
        stop.set()
        for response in response_holder:
            response.close()
        await asyncio.to_thread(worker.join, 2)
        sender.cancel()
        try:
            await sender
        except (asyncio.CancelledError, ConnectionError, TimeoutError):
            pass
        writer.transport.abort()
        session.close()
        (output/'summary.json').write_text(json.dumps(dict(frames=count, frame_replacements=frames.replaced,
            observation_replacements=mailbox.replaced, capture_error=failure, worker_alive=worker.is_alive(),
            original_capture_e2e_ns=None, mode='invalid-receipts-only')))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('camera-url','allowed-camera-origin','return-host','session-state','output'):
        parser.add_argument('--'+name, required=True)
    parser.add_argument('--return-port',type=int,required=True)
    parser.add_argument('--seconds',type=float,default=10)
    parser.add_argument('--frames',type=int,default=100)
    args = parser.parse_args()
    if not 0<args.seconds<=30 or not 0<args.frames<=300 or not 1<=args.return_port<=65535:
        parser.error('Trial bounds invalid')
    asyncio.run(trial(args))


if __name__=='__main__':
    main()
