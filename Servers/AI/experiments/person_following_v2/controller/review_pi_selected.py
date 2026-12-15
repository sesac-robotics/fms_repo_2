"""CPU replay of real Pi selected fixture, without sensor mapping."""
import hashlib
import json
from pathlib import Path
import sys
import time
from controller import Controller
from harness import Harness

path = Path(sys.argv[1])
assert hashlib.sha256(path.read_bytes()).hexdigest() == '52891a46cfed3e586780491308d6bd36916e23c06a91bd4734c55ff4e49308f2'
def controller():
    return Controller(clock_id='local-review-receiver', max_age_ns=1,
                      max_safety_age_ns=1, stand_off_m=0, forward_gain=0,
                      max_forward=0, max_turn=0)
h = Harness(controller(), None)
validator = controller()
result = dict(rows=0, valid=0, lost=0, invalid=0, structural_accepted=0,
              rejected_no_mapping=0, nonzero_sink=0)
for line in path.read_text().splitlines():
    message = json.loads(line)
    assert (message['source'],message['source_epoch'],message['target_id'],message['lock_generation']) == ('offline-selected-fixture',0,1,1)
    result['rows'] += 1
    result[message['status']] += 1
    # Actual arrival on local replay only, not invented original Pi receipt.
    received = time.monotonic_ns()
    result['structural_accepted'] += validator.receive(message, received)
    output = h.consume(message, received, time.monotonic_ns())
    result['rejected_no_mapping'] += h.controller.latest is None
    result['nonzero_sink'] += output != (0., 0.)
assert h.disconnect() == (0.,0.)
print(json.dumps(result, indent=2))
