"""Read-only audit of saved live operator results; no device or inference."""
import hashlib,json,sys,time
from pathlib import Path
from controller import Controller
from harness import Harness
root=Path(sys.argv[1])
hashes={'observations.jsonl':'3503c3411c5fc45a30faddfb49a039053a05363c8c5281fbfd5fdc23761cadc4','raw.jsonl':'7aff29e311f71f497c66249e2c17be5af8a43c0d52a9c07d79e6df8a6b596562','summary.json':'6026a5a293d58cd2950c939b33141552dd687c5fe067300c5d1482d1a39634d9','initial-selection.json':'c293e2e3c4f99e7e3900b4995298e5165342e55945ca4456235e2a844cf4599e','process-guard.json':'4f53cda18c2baa0c0354bb5f9a3ecbe5ed12ab4d8e11ba873c2f11161202b945'}
for name,digest in hashes.items():
    assert hashlib.sha256((root/name).read_bytes()).hexdigest()==digest,name
raw=[json.loads(x) for x in (root/'raw.jsonl').read_text().splitlines()]
wire=[json.loads(x) for x in (root/'observations.jsonl').read_text().splitlines()]
summary=json.loads((root/'summary.json').read_text())
c=Controller(clock_id='review',max_age_ns=1,max_safety_age_ns=1,stand_off_m=0,forward_gain=0,max_forward=0,max_turn=0)
h=Harness(c,None)
valid=[r for r in raw if r['status']=='valid']
assert len(raw)==len(wire)==388
for r,m in zip(raw,wire):
    assert r['frame_sequence']==m['frame_sequence'] and r['status']==m['status']
    assert r['linear_mps']==r['angular_radps']==0 and r['ready'] is False
    assert h.consume(m,time.monotonic_ns(),time.monotonic_ns())==(0.,0.)
    assert c.latest is None
    for key,delta in [('ingress_to_observation_ms',r['detector_end_ns']-r['jpeg_receipt_ns']),('decode_ms',r['decode_end_ns']-r['decode_start_ns']),('detector_ms',r['detector_end_ns']-r['decode_end_ns'])]:
        assert abs(r[key]-delta/1e6)<1e-9
    if r['status']=='valid':
        assert r['last_positive_ingress_ns']==r['jpeg_receipt_ns']
        assert r['evidence_age_ns']==r['detector_end_ns']-r['jpeg_receipt_ns']<=200_000_000
        assert (m['target_id'],m['lock_generation'])==(1,1)
def percentiles(key):
    values=sorted(r[key] for r in raw)
    def p(q):
        rank=(len(values)-1)*q/100; i=int(rank)
        return values[i]+(values[min(i+1,len(values)-1)]-values[i])*(rank-i)
    return {str(q):p(q) for q in (50,95,99)}
print(json.dumps(dict(rows=len(raw),valid=len(valid),preselection_invalid=sum(r['status']=='invalid' for r in raw),lost=sum(r['status']=='lost' for r in raw),first_last_frame=[raw[0]['frame_sequence'],raw[-1]['frame_sequence']],first_valid_processed_index=raw.index(valid[0]),first_valid_frame=valid[0]['frame_sequence'],last_valid_frame=valid[-1]['frame_sequence'],association_elapsed_s=(valid[-1]['detector_end_ns']-valid[0]['detector_end_ns'])/1e9,max_valid_receipt_gap_ms=max((b['jpeg_receipt_ns']-a['jpeg_receipt_ns'])/1e6 for a,b in zip(valid,valid[1:])),fps=len(raw)/summary['elapsed_s'],ingress=percentiles('ingress_to_observation_ms'),detector=percentiles('detector_ms'),decode=percentiles('decode_ms'),single_candidate=sum(len(r['detections'])==1 for r in raw),two_candidates=sum(len(r['detections'])==2 for r in raw),rejected_no_mapping=len(wire),nonzero_motion=0),indent=2))
