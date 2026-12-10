"""Bounded single-GET live runner supervisor; no motion interface."""
import argparse
import asyncio
import json
import os
from pathlib import Path
import socket
import struct
import subprocess
import threading
import time
from urllib.parse import urlsplit
from urllib.request import build_opener
from camera_receive import Frame, FrameSlot, NoRedirect, metadata, parts
from native_callback import NativeCallback
from push import Latest
from session import Session, OperatorLock
from live_phase import Phase


async def run(a):
    if not 0 < a.seconds <= 30:
        raise ValueError('Deadline must be <=30 seconds')
    address = urlsplit(a.camera_url)
    if address.scheme != 'http' or address.netloc != a.camera_origin or address.path != '/video_feed' or address.query:
        raise ValueError('Exact approved endpoint required')
    output = Path(a.output)
    output.mkdir(exist_ok=False)
    session = Session(output / 'epoch')
    loop = asyncio.get_running_loop()
    slot, ended, stop = FrameSlot(loop), asyncio.Event(), threading.Event()
    failures, responses = [], []
    def capture():
        try:
            with build_opener(NoRedirect()).open(a.camera_url, timeout=1) as response:
                responses.append(response)
                previous = -1
                for sequence, (headers, jpeg) in enumerate(parts(response)):
                    if stop.is_set():
                        break
                    stamp, domain, camera_id = metadata(headers)
                    if camera_id is not None and camera_id <= previous:
                        raise ValueError('Camera sequence regressed')
                    if camera_id is not None:
                        previous = camera_id
                    slot.offer(Frame(sequence, jpeg, time.monotonic_ns(), stamp, domain, camera_id))
        except Exception as error:
            failures.append(str(error))
        finally:
            loop.call_soon_threadsafe(ended.set)
    frame_parent, frame_child = socket.socketpair()
    receive, send = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
    frame_parent.setblocking(False)
    receive.setblocking(False)
    process = None
    tasks = []
    worker = None
    writer = None
    trace = (output / 'sdk.jsonl').open('x')
    phase = Phase(time.monotonic(), 20, a.seconds)
    counts = dict(fed=0, sdk=0)
    stderr = (output / 'runner.stderr').open('x')
    transitions = []
    def transition(state):
        transitions.append(dict(state=state, monotonic_ns=time.monotonic_ns()))
    transition('startup')
    try:
        mailbox = Latest()
        adapter = NativeCallback(mailbox, 'deepstream-live', session.epoch, 'unknown-original-sensor-capture')
        lock = OperatorLock(a.target_id, a.track_id, a.lock_generation)
        env = dict(os.environ, PFV2_FRAME_FD=str(frame_child.fileno()), PFV2_PUSH_FD=str(send.fileno()), PFV2_EPOCH=str(session.epoch))
        launch = ('appsrc name=input is-live=true format=time caps=image/jpeg max-buffers=1 leaky-type=downstream block=false ! jpegdec name=decode ! videoconvert ! nvvideoconvert ! video/x-raw(memory:NVMM),format=NV12 ! mux.sink_0 '
                  'nvstreammux name=mux batch-size=1 width=640 height=480 live-source=1 ! '
                  f'nvinfer name=pgie config-file-path={a.infer_config} ! '
                  'nvtracker name=tracker tracker-width=640 tracker-height=384 ll-lib-file=/opt/nvidia/deepstream/deepstream/lib/libnvds_nvmultiobjecttracker.so '
                  f'll-config-file={a.tracker_config} ! fakesink sync=false')
        process = subprocess.Popen([a.runner, launch, str(output/'native.jsonl'), str(a.seconds+21)], env=env, pass_fds=(frame_child.fileno(), send.fileno()), stderr=stderr)
        frame_child.close()
        send.close()
        async def feed():
            while not ended.is_set():
                try:
                    frame = await asyncio.wait_for(slot.take(), .1)
                except asyncio.TimeoutError:
                    continue
                packet = struct.pack('<7Q', 0x325646504a504547, session.epoch, frame.sequence, frame.reported_frame_id if frame.reported_frame_id is not None else 2**64-1, frame.reported_capture_ns or 0, frame.receive_monotonic_ns, len(frame.jpeg)) + frame.jpeg
                await asyncio.wait_for(loop.sock_sendall(frame_parent, packet), 1)
                counts['fed'] += 1
            raise ConnectionError('Source disconnected')
        async def returning():
            nonlocal writer
            activated = False
            while True:
                try:
                    packet = await asyncio.wait_for(loop.sock_recv(receive, 65536), .1)
                except asyncio.TimeoutError:
                    if process.poll() is not None:
                        raise RuntimeError('SDK runner exited before next frame')
                    continue
                item = json.loads(packet)
                counts['sdk'] += 1
                if item['source_epoch'] != session.epoch or 'input_sequence' not in item:
                    raise ValueError('Missing live PTS provenance')
                if writer is None:
                    transition('first_sdk_frame')
                    _, writer = await asyncio.wait_for(asyncio.open_connection(a.return_host, a.return_port), 2)
                    transition('return_connected')
                    tasks.append(asyncio.create_task(mailbox.push(writer)))
                trace.write(json.dumps(item)+'\n')
                trace.flush()
                records = [dict(r, detector_associated=True) for r in item['records']]
                activated |= any(r['track_id'] == lock.track_id for r in records)
                args = dict(frame_sequence=item['input_sequence'], capture_time_ns=item['reported_capture_ns'], publish_time_ns=time.monotonic_ns(), width=item['width'], height=item['height'])
                adapter.clock_id = 'unix_realtime_ns' if item['reported_capture_ns'] else 'unknown-original-sensor-capture'
                if activated and not lock.retired:
                    adapter.locked_frame(lock, records=records, **args)
                else:
                    adapter.frame(records=[], selected_target_id=lock.target_id, lock_generation=lock.generation, **args)
        while not (output/'native.jsonl.ready').exists():
            if phase.expired(time.monotonic()) or process.poll() is not None:
                raise TimeoutError('Engine readiness failed')
            await asyncio.sleep(.02)
        phase.ready(time.monotonic())
        transition('engine_ready')
        worker = threading.Thread(target=capture, daemon=True)
        worker.start()
        tasks.extend([asyncio.create_task(feed()), asyncio.create_task(returning())])
        done, pending = await asyncio.wait(tasks, timeout=a.seconds, return_when=asyncio.FIRST_COMPLETED)
        for task in done:
            task.result()
    finally:
        transition('cleanup')
        stop.set()
        for task in tasks:
            task.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)
        if writer:
            writer.close()
            writer.transport.abort()
        frame_parent.close(); frame_child.close(); receive.close(); send.close()
        if process:
            if process.poll() is None:
                process.terminate()
            try:
                process.wait(timeout=1)
            except subprocess.TimeoutExpired:
                process.kill(); process.wait(timeout=1)
        if worker:
            worker.join(timeout=1.2)
        trace.close()
        stderr.close()
        session.close()
        (output/'summary.json').write_text(json.dumps(dict(transitions=transitions, counts=counts, startup_s=phase.ready_at-phase.start if phase.ready_at else None, measurement_s=time.monotonic()-phase.ready_at if phase.ready_at else None, camera_errors=failures, camera_thread_stopped=not worker or not worker.is_alive(), runner_exit=process.returncode if process else None, sensor_e2e_ns=None)))


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    for name in ('camera-url', 'camera-origin', 'return-host', 'runner', 'infer-config', 'tracker-config', 'output'):
        p.add_argument('--'+name, required=True)
    for name in ('return-port', 'target-id', 'track-id', 'lock-generation'):
        p.add_argument('--'+name, type=int, required=True)
    p.add_argument('--seconds', type=int, default=28)
    asyncio.run(run(p.parse_args()))
