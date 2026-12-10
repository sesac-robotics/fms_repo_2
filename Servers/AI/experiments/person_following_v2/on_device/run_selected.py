"""32-frame detector-only fixture replay to a hardcoded no-motion harness."""
import json
from pathlib import Path
import time
import cv2
from ncnn_adapter import DirectNCNN
from observation import Publisher, LatestReceiver, reserve_epoch
from selected_lock import SelectedLock

root = Path('/home/pinky/pf-v2-ncnn-1207')
fixture = json.loads((root/'operator_fixture.json').read_text())
lock = SelectedLock(fixture['initial_bbox_xyxy'], fixture['target_id'],fixture['lock_generation'])
epoch = reserve_epoch(root/'selected-epochs')
publisher = Publisher('offline-selected-fixture', 200_000_000,epoch)
receiver = LatestReceiver(200_000_000,'offline-selected-fixture',epoch)
model = DirectNCNN(root/'model/model.ncnn.param',root/'model/model.ncnn.bin','in0','out0',verified_raw=True,threads=2)
cap = cv2.VideoCapture(str(root/'input/selected.mp4'))
counts = dict(valid=0,lost=0,invalid=0)
start = time.monotonic()
with (root/'results/selected-observations.jsonl').open('x') as wire, (root/'results/no-motion.jsonl').open('x') as harness, (root/'results/selected-detections.jsonl').open('x') as detections_log:
    for index in range(32):
        if time.monotonic()-start > 110:
            break
        ok, frame = cap.read()
        if not ok:
            break
        capture = time.monotonic_ns()  # File-read completion, NOT sensor exposure.
        detections = model.detect(frame)
        detections_log.write(json.dumps(dict(frame=index,detections=detections))+'\n')
        selected = lock.associate(detections)
        payload = publisher.publish(index,capture,
            selected['bbox_xyxy'] if selected else None,
            selected['confidence'] if selected else 0.,target_id=lock.target_id,
            lock_generation=lock.generation,status='valid' if selected else 'lost')
        wire.write(payload+'\n')
        assert receiver.receive(payload,time.monotonic_ns())
        observed = receiver.read(time.monotonic_ns())
        counts[observed['status']] += 1
        assert observed['range_m'] is None
        # Fixed no-motion proposal: observation never grants readiness.
        harness.write(json.dumps(dict(frame=index,linear_mps=0.,angular_radps=0.,
                           ready=False,reason='offline harness; range unknown',observation_status=observed['status']))+'\n')
cap.release()
receiver.disconnect()
summary = dict(counts=counts,elapsed_s=time.monotonic()-start,epoch=epoch,
               disconnected_latest=receiver.read(time.monotonic_ns()),
               scope='operator fixture simulation; file-read clock only; no readiness')
(root/'results/selected-summary.json').write_text(json.dumps(summary,indent=2))
print(json.dumps(summary),flush=True)
