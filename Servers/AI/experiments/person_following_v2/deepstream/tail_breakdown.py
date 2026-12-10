"""CPU-only startup breakdown of existing recorded inference, no rerun."""
import json
from pathlib import Path
import sys
from summarize_run import stats


path=Path(sys.argv[1])
raw=[json.loads(line) for line in (path/'receive.jsonl').read_text().splitlines()]
tracker={x['frame']:x['tracker_residence_ms'] for x in
         (json.loads(line) for line in (path/'sdk.jsonl').read_text().splitlines())
         if x['type']=='native_output'}
rows=[]
for record in raw:
    frame=record['sdk']
    if frame.get('decode_ingress_monotonic_ns') is None:
        continue
    rows.append(dict(frame=frame['frame_sequence'],
        decode_to_receive_ms=(record['receive_monotonic_ns']-frame['decode_ingress_monotonic_ns'])/1e6,
        decode_to_infer_ms=(frame['infer_ingress_monotonic_ns']-frame['decode_ingress_monotonic_ns'])/1e6,
        infer_to_publish_ms=(frame['publish_monotonic_ns']-frame['infer_ingress_monotonic_ns'])/1e6,
        tracker_ms=tracker[frame['frame_sequence']]))
result=dict(groups={
    name:dict(count=len(group), decode_to_receive_ms=stats([x['decode_to_receive_ms'] for x in group]))
    for name,group in [('first10',rows[:10]),('first30',rows[:30]),('after30',rows[30:])]},
    top10=sorted(rows,key=lambda x:x['decode_to_receive_ms'],reverse=True)[:10],
    frames_over100ms=[x['frame'] for x in rows if x['decode_to_receive_ms']>100])
print(json.dumps(result,indent=2))
(path/'tail_breakdown.json').write_text(json.dumps(result,indent=2))
