"""One bounded existing-stream detector-only trial; no actuation imports."""
from email.message import Message
import json
from pathlib import Path
import resource
import threading
import time
from urllib.request import urlopen
import cv2
import numpy as np
from ncnn_adapter import DirectNCNN
from observation import Publisher, LatestReceiver, reserve_epoch
from transport_lifecycle import ControllerTransport, finish
from selected_lock import SelectedLock

root = Path('/home/pinky/pf-v2-ncnn-1207')
result = root/'results/live-operator-now'
result.mkdir(exist_ok=False)
# Last-moment read-only process guard. No serial probe or motor command.
processes = []
for path in Path('/proc').glob('[0-9]*/cmdline'):
    try:
        command = path.read_bytes().replace(b'\0',b' ').decode(errors='replace')
    except (OSError,ProcessLookupError):
        continue
    if any(token in command for token in ('robot_node','motor_node','motor_controller','pinky_motor','dynamixel_controller')):
        processes.append(command)
(result/'process-guard.json').write_text(json.dumps(processes))
assert not processes, 'motor controller appeared; abort'
lock = None
selection_record = None
publisher = Publisher('pi-live-operator-sole-person',200_000_000,reserve_epoch(root/'live-epochs'))
model = DirectNCNN(root/'model/model.ncnn.param',root/'model/model.ncnn.bin','in0','out0',verified_raw=True,threads=2)
receiver = LatestReceiver(200_000_000,publisher.source,publisher.epoch)
bridge = ControllerTransport(receiver,200_000_000)
mutex = threading.Lock()
stop = threading.Event()
slot = None
received = overwritten = 0
reader_error = None
deadline = time.monotonic()+25

def reader():
    global slot, received, overwritten, reader_error
    try:
        with urlopen('http://127.0.0.1:5000/video_feed',timeout=2) as response:
            msg = Message()
            msg['Content-Type'] = response.headers.get('Content-Type','')
            assert msg.get_content_type() == 'multipart/x-mixed-replace'
            boundary = b'--'+msg.get_param('boundary').encode('ascii')
            while not stop.is_set() and time.monotonic()<deadline:
                line = response.readline(4097)
                if not line:
                    break
                if len(line)>4096:
                    raise ValueError('oversized boundary')
                if line.rstrip()!=boundary:
                    continue
                headers = {}
                for _ in range(32):
                    line = response.readline(4097)
                    if line in (b'\r\n',b'\n'):
                        break
                    if len(line)>4096 or b':' not in line:
                        raise ValueError('bad header')
                    key,value = line.split(b':',1)
                    headers[key.decode().lower()] = value.strip().decode()
                if 'content-length' in headers:
                    size = int(headers['content-length'])
                    if not 0<size<=4*1024*1024:
                        raise ValueError('oversized JPEG')
                    jpeg = response.read(size)
                    if len(jpeg)!=size:
                        raise ValueError('truncated JPEG')
                else:
                    data = bytearray()
                    while len(data)<=4*1024*1024:
                        chunk = response.readline(8192)
                        if not chunk:
                            raise ValueError('truncated legacy JPEG')
                        data.extend(chunk)
                        if data.endswith((b'\xff\xd9\r\n',b'\xff\xd9\n')):
                            break
                    else:
                        raise ValueError('oversized legacy JPEG')
                    jpeg = bytes(data).rstrip(b'\r\n')
                receipt = time.monotonic_ns()
                with mutex:
                    received += 1
                    overwritten += slot is not None
                    slot = (received,receipt,jpeg,headers)
    except Exception as error:
        reader_error = repr(error)
    finally:
        stop.set()
        bridge.eof()
        with mutex:
            slot = None

start = time.monotonic()
cpu_start = time.process_time()
thread = threading.Thread(target=reader,daemon=True)
thread.start()
rows = []
last_positive_ingress = None
try:
    with (result/'raw.jsonl').open('x') as rawlog, (result/'observations.jsonl').open('x') as wire:
        while time.monotonic()<deadline and not stop.is_set():
            if bridge.last_receive_ns is not None and not bridge.poll(time.monotonic_ns()):
                break
            with mutex:
                item,slot = slot,None
            if item is None:
                stop.wait(.001)
                continue
            if bridge.last_receive_ns is not None and not bridge.poll(time.monotonic_ns()):
                break
            sequence,receipt,jpeg,headers = item
            decode_start = time.monotonic_ns()
            frame = cv2.imdecode(np.frombuffer(jpeg,np.uint8),cv2.IMREAD_COLOR)
            decode_end = time.monotonic_ns()
            if frame is None:
                continue
            detections = model.detect(frame)
            infer_end = time.monotonic_ns()
            if lock is None and len(detections) == 1:
                lock = SelectedLock(detections[0]['bbox_xyxy'], 1, 1)
                selection_record = dict(frame_sequence=sequence, bbox_xyxy=lock.box, target_id=1, lock_generation=1, basis='user-authorized sole visible current-frame person', timestamp_ns=infer_end)
                (result/'initial-selection.json').write_text(json.dumps(selection_record,indent=2))
            selected = lock.associate(detections) if lock is not None else None
            if selected is not None:
                last_positive_ingress = receipt
            evidence_age = infer_end-last_positive_ingress if last_positive_ingress is not None else None
            status = 'valid' if selected is not None else 'lost'
            if stop.is_set() or not detections or evidence_age is None or evidence_age>200_000_000:
                status = 'invalid'
            publish_ns = time.monotonic_ns()
            payload = publisher.publish(sequence,receipt, selected['bbox_xyxy'] if selected else None,
                selected['confidence'] if selected else 0., target_id=lock.target_id if lock is not None else None,
                lock_generation=lock.generation if lock is not None else 0,now_ns=publish_ns,status=status)
            observation = json.loads(payload)
            # v1 clock denotes ingress, explicitly NOT sensor capture.
            observation['capture_clock_id'] = 'pi-local-monotonic-ingress-only'
            if receiver.receive(json.dumps(observation),time.monotonic_ns()):
                bridge.received(time.monotonic_ns())
            wire.write(json.dumps(observation)+'\n')
            row = dict(frame_sequence=sequence,jpeg_receipt_ns=receipt,decode_start_ns=decode_start,
                decode_end_ns=decode_end,detector_end_ns=infer_end,publish_time_ns=publish_ns,observation_log_ns=time.monotonic_ns(),
                jpeg_bytes=len(jpeg),ingress_to_detection_end_ms=(infer_end-receipt)/1e6,
                decode_ms=(decode_end-decode_start)/1e6,detector_ms=(infer_end-decode_end)/1e6,
                last_positive_ingress_ns=last_positive_ingress,evidence_age_ns=evidence_age,
                detections=detections,status=observation['status'],source_headers=headers,
                process_cpu_s=time.process_time(),peak_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
                temperature_c=float(Path('/sys/class/thermal/thermal_zone0/temp').read_text())/1000,
                linear_mps=0.,angular_radps=0.,ready=False)
            row['ingress_to_observation_log_stamp_ms'] = (row['observation_log_ns']-receipt)/1e6
            rows.append(row)
            rawlog.write(json.dumps(row)+'\n')
finally:
    stop.set()
    thread.join(timeout=2.5)
    def send_terminal(payload):
        with (result/'observations.jsonl').open('a') as terminal_wire:
            terminal_wire.write(payload+'\n')
        (result/'terminal.json').write_text(json.dumps(dict(reason=reader_error or 'EOF/deadline/finally', terminal_frame_is_ordering_watermark=True, observation=json.loads(payload)),indent=2))
    finish(publisher,received,time.monotonic_ns(),send_terminal,bridge.eof,
           lock.target_id if lock is not None else None,lock.generation if lock is not None else 0)
elapsed = time.monotonic()-start
def percentiles(key):
    return {str(q):float(np.percentile([r[key] for r in rows],q)) for q in (50,95,99)} if rows else None
summary = dict(elapsed_s=elapsed,frames=len(rows),received=received,overwritten=overwritten,
    fps=len(rows)/elapsed,cpu_percent_one_core=100*(time.process_time()-cpu_start)/elapsed,
    counts={s:sum(r['status']==s for r in rows) for s in ('valid','lost','invalid')},
    detection_positive_frames=sum(bool(r['detections']) for r in rows),
    ingress_to_detection_end_ms=percentiles('ingress_to_detection_end_ms'),
    ingress_to_observation_log_stamp_ms=percentiles('ingress_to_observation_log_stamp_ms'),detector_ms=percentiles('detector_ms'),
    decode_ms=percentiles('decode_ms'),peak_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
    temperature_max_c=max((r['temperature_c'] for r in rows),default=None),
    initial_selection=selection_record,reader_error=reader_error,reader_stopped=not thread.is_alive(),sensor_E2E=None,
    reason='capture provenance/clock mapping unverified; ingress clock only; sole-person selection is not verified human identity')
(result/'summary.json').write_text(json.dumps(summary,indent=2))
print(json.dumps(summary),flush=True)
