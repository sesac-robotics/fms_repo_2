"""Read-only real artifact review; never supplies missing trust bindings."""
import hashlib
import json
from pathlib import Path
import sys
from harness import Harness
from controller import Controller


def stats(values):
    values = sorted(values)
    def p(q):
        r = (len(values)-1)*q
        i = int(r)
        return values[i]+(values[min(i+1,len(values)-1)]-values[i])*(r-i)
    return dict(p50=p(.5), p95=p(.95), p99=p(.99), max=p(1))


root = Path(sys.argv[1])
path = root/'v1_receive.jsonl'
assert hashlib.sha256(path.read_bytes()).hexdigest() == '5801f0c36b88ca5658ef999b270b757e6d9fb72876af10c05241e87aacba841f'
rows = [json.loads(x) for x in path.read_text().splitlines()]
# Experiment-only constructor values are irrelevant to output: no trust binding.
c = Controller(clock_id='review-receiver', max_age_ns=1, max_safety_age_ns=1,
               stand_off_m=0, forward_gain=0, max_forward=0, max_turn=0)
h = Harness(c, None)
counts = dict(rows=len(rows), valid=0, lost=0, rejected_no_mapping=0, nonzero_sink=0)
for row in rows:
    m = row['message']
    assert (m['source'],m['source_epoch'],m['target_id'],m['lock_generation']) == ('deepstream-offline',5,50,1)
    counts[m['status']] += 1
    result = h.consume(m,row['received_ns'],row['now_ns'])
    counts['rejected_no_mapping'] += c.latest is None
    counts['nonzero_sink'] += result != (0.,0.)
assert h.disconnect() == (0.,0.)
raw = [json.loads(x) for x in (root/'receive.jsonl').read_text().splitlines()]
values = [(x['sdk']['frame_sequence'],(x['receive_monotonic_ns']-x['sdk']['decode_ingress_monotonic_ns'])/1e6) for x in raw]
print(json.dumps(dict(replay=counts, decode_all_ms=stats([v for _,v in values]),
                     largest_decode_frames=sorted(values,key=lambda x:x[1],reverse=True)[:12],
                     diagnostic_frames_10_onward_ms=stats([v for i,v in values if i>=10])),indent=2))
