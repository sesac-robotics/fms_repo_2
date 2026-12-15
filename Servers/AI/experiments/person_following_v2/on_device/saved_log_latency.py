"""Read-only timing derivation; preserve original logs and old metric names."""
import argparse
import hashlib
import json
from pathlib import Path

p = argparse.ArgumentParser()
p.add_argument('raw',type=Path)
a = p.parse_args()
content = a.raw.read_bytes()
rows = [json.loads(line) for line in content.splitlines()]
def stats(values):
    values = sorted(values)
    def quantile(q):
        position = (len(values)-1)*q
        low = int(position)
        high = min(low+1,len(values)-1)
        return values[low]+(values[high]-values[low])*(position-low)
    return {str(q):quantile(q/100) for q in (50,95,99)}
print(json.dumps(dict(input_sha256=hashlib.sha256(content).hexdigest(),frames=len(rows),
    ingress_to_detection_end_ms=stats([(r['detector_end_ns']-r['jpeg_receipt_ns'])/1e6 for r in rows]),
    ingress_to_observation_log_stamp_ms=stats([(r['observation_log_ns']-r['jpeg_receipt_ns'])/1e6 for r in rows]),
    detection_end_to_log_stamp_ms=stats([(r['observation_log_ns']-r['detector_end_ns'])/1e6 for r in rows]),
    scope='log stamp follows wire.write call; buffered write, not flush/fsync; raw-row log I/O excluded'),indent=2))
