"""Actual SDK -> selected offline lock fixture -> persistent v1 stream -> receiver.

Offline selection is a reproducible tracker-ID fixture, not semantic identity truth.
Capture=0 with unknown domain is an explicit unavailable sentinel; never map it.
"""
import asyncio
import json
import os
import socket
import time
from push import Latest, Receiver
from native_callback import NativeCallback
from session import OperatorLock


async def bridge(sock, process, output, epoch):
    mailbox = Latest()
    a, b = socket.socketpair()
    reader, receive_writer = await asyncio.open_connection(sock=a, limit=4096)
    _, writer = await asyncio.open_connection(sock=b, limit=4096)
    writer.transport.set_write_buffer_limits(high=4096, low=1024)
    v1_trace = (output / 'v1_receive.jsonl').open('x')
    raw_trace = (output / 'receive.jsonl').open('x')
    class Recorded(Receiver):
        def accept(self, item):
            accepted = super().accept(item)
            if accepted:
                now = self.latest['receive_time_ns']
                v1_trace.write(json.dumps(dict(message=item, received_ns=now, now_ns=now))+'\n')
            return accepted
    receiver = Recorded('deepstream-offline', 'linux-monotonic-receiver', expected_epoch=epoch)
    consumer = None
    sender = asyncio.create_task(mailbox.push(writer))
    adapter = NativeCallback(mailbox, 'deepstream-offline', epoch, 'unknown-original-sensor-capture')
    lock = OperatorLock(50, int(os.environ.get('PFV2_SELECTED_TRACK', '0')), 1)
    activated = False
    sock.setblocking(False)
    start = time.monotonic()
    frames = 0
    try:
        while time.monotonic()-start < 29:
            try:
                packet = await asyncio.wait_for(asyncio.get_running_loop().sock_recv(sock, 4097), .1)
            except asyncio.TimeoutError:
                if process.poll() is not None:
                    break
                continue
            received = time.monotonic_ns()
            frame = json.loads(packet)
            if frame['source_epoch'] != epoch:
                raise ValueError('Retired SDK session')
            raw_trace.write(json.dumps(dict(receive_monotonic_ns=received, sdk=frame))+'\n')
            records = [dict(r, detector_associated=True) for r in frame['records']]
            if consumer is None:
                consumer = asyncio.create_task(receiver.consume(reader))
            args = dict(frame_sequence=frame['frame_sequence'], capture_time_ns=0,
                        publish_time_ns=time.monotonic_ns(), width=frame['width'],
                        height=frame['height'])
            if not activated:
                activated = any(r['track_id'] == lock.track_id for r in records)
            if activated and not lock.retired:
                adapter.locked_frame(lock, **args, records=records)
            else:
                adapter.frame(**args, records=[], selected_target_id=lock.target_id,
                              lock_generation=lock.generation)
            frames += 1
            await asyncio.sleep(0)
        # Allow queued observation to be sent before deliberate disconnect.
        await asyncio.sleep(.02)
    finally:
        sender.cancel()
        try:
            await sender
        except asyncio.CancelledError:
            pass
        try:
            await asyncio.wait_for(writer.wait_closed(), .2)
        except asyncio.TimeoutError:
            writer.transport.abort()
        if consumer is not None:
            await consumer
        disconnected_invalid = receiver.latest is None
        receive_writer.close()
        receive_writer.transport.abort()
        raw_trace.close()
        v1_trace.close()
    (output / 'bridge_summary.json').write_text(json.dumps(dict(
        sdk_frames_received=frames, mailbox_replaced=mailbox.replaced,
        disconnect_invalidated=disconnected_invalid, selected_track_id=lock.track_id,
        stable_fixture_target_id=lock.target_id, lock_generation=lock.generation,
        original_capture_e2e_ns=None, capture_mapping_available=False,
        selected_lock_activated=activated, selected_lock_retired=lock.retired)))
