"""Small real-record replay -> passthrough -> actual Controller app test."""
import argparse
import json
from pathlib import Path
import tempfile
from assembly import run


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--recorded-v1',required=True,type=Path)
    p.add_argument('--controller-module',required=True,type=Path)
    a = p.parse_args()
    # Preserve original log. Explicit derived fixture is a subset, not a rewrite.
    valid = [line for line in a.recorded_v1.read_text().splitlines() if json.loads(line)['status']=='valid'][:8]
    first = json.loads(valid[0])
    results = []
    with tempfile.TemporaryDirectory(prefix='assembly-e2e-') as scratch:
        root = Path(scratch)
        records = root/'selected-real-packets.jsonl'
        records.write_text('\n'.join(valid)+'\n')
        for fault in ('eof','expiry'):
            config = dict(output=str(root/fault),session_state=str(root/(fault+'-state.json')),
                controller_module=str(a.controller_module),replay=str(records),video=None,stream=None,
                source=first['source'],epoch=first['source_epoch'],target_id=first['target_id'],
                generation=first['lock_generation'],frames=8,seconds=3,deadline_ms=150,
                replay_interval_ms=30,pause_after_frame=1 if fault=='expiry' else 0,
                pause_ms=400 if fault=='expiry' else 0)
            result = run(config)
            assert result['final']['latest'] is None and result['eof_ack']['ok']
            assert result['final']['outputs'] and all(o==[0.,0.] for o in result['final']['outputs'])
            reasons = [e.get('reason') for e in result['final']['events'] if e['kind']=='invalidated']
            if fault=='eof':
                assert result['eof_seen'] and 'transport_eof' in reasons
                assert result['submitted']==8 and len(result['final']['outputs'])==8
            else: assert 'deadline' in reasons
            results.append(dict(fault=fault,submitted=result['submitted'],reasons=reasons,
                                zero_outputs=len(result['final']['outputs']),eof_ack=True))
    print(json.dumps(dict(assembly_tests=results)),flush=True)


if __name__ == '__main__': main()
