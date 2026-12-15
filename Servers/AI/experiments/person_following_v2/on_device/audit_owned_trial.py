"""Read-only join of same-Pi monotonic raw ingress and controller events."""
import argparse
import json
from pathlib import Path

p=argparse.ArgumentParser()
p.add_argument('root',type=Path)
a=p.parse_args()
summary=json.loads((a.root/'assembly-summary.json').read_text())
raw=[json.loads(x) for x in (a.root/'raw-capture-diagnostics.jsonl').read_text().splitlines()]
packets=[json.loads(x) for x in (a.root/'producer-observations.jsonl').read_text().splitlines()]
events={x['sequence']:x for x in summary['final']['events'] if x['kind']=='delivered'}
assert len(raw)==len(packets)==len(events)==439
assert all(o==[0.,0.] for o in summary['final']['outputs']) and summary['final']['latest'] is None
controller=[];producer=[]
for r,packet in zip(raw,packets):
    assert r['frame']==packet['frame_sequence']
    ingress=r['metadata']['capture_received_monotonic_ns']
    assert ingress==packet['capture_time_ns']
    controller.append((events[packet['sequence']]['time_ns']-ingress)/1e6)
    producer.append((r['timing']['decision_monotonic_ns']-ingress)/1e6)
def stats(v):
    v=sorted(v)
    def q(p):
        x=(len(v)-1)*p;i=int(x);j=min(i+1,len(v)-1)
        return v[i]+(v[j]-v[i])*(x-i)
    return {str(k):q(k/100) for k in (50,95,99)}
print(json.dumps(dict(frames=len(raw),controller_ingress_to_sink_event_ms=stats(controller),
    producer_ingress_to_diagnostic_stamp_ms=stats(producer),ack_ms=stats(summary['direct_receive_ack_ms']),
    valid_span_s=(packets[-1]['publish_time_ns']-packets[0]['publish_time_ns'])/1e9,
    sensor_event_domain_verified=False,exposure_latency=None,all_zero=True),indent=2))
