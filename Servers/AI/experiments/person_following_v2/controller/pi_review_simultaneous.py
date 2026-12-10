import pathlib,json,hashlib
r=pathlib.Path('/home/pinky/pf-v2-controller-1207/simultaneous-actual-1')
p=r/'target-scan.jsonl'
print('EXISTS',p.exists())
if p.exists():
 rows=[json.loads(x) for x in p.read_text().splitlines()];print('ROWS',len(rows),'valid',sum(x['target']['status']=='valid' for x in rows),'withscan',sum('scan' in x['local'] for x in rows),'sample',rows[-1] if rows else None);print('HASH',hashlib.sha256(p.read_bytes()).hexdigest())
for p in r.glob('trial-*.log'):print('TRIALLOG',p.read_text()[-1600:])
for p in r.glob('raw-trial-*/assembly-summary.json'):
 s=json.loads(p.read_text());print('SUMMARY_KEYS',list(s));print('SUMMARY',json.dumps(s)[:900])
