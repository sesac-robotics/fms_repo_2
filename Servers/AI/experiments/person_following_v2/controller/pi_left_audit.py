import pathlib,json,hashlib
r=pathlib.Path('/home/pinky/pf-v2-controller-1207/marker-left-v2');o=r/'raw-trial-1796578222194244903'
for name in ['marker-roi-left.json','marker-projections.jsonl','producer-observations.jsonl']:
 p=o/name;print(name,'exists',p.exists(),'hash',hashlib.sha256(p.read_bytes()).hexdigest() if p.exists() else None)
 if p.exists() and name.endswith('jsonl'):
  rows=[json.loads(x) for x in p.read_text().splitlines()];print('COUNT',len(rows));
  if name=='marker-projections.jsonl':
   print('FIRST',rows[0]);print('LAST',rows[-1]);print('TF',sum(x.get('current_tf_verified') is True for x in rows),'SYNC',sum(x.get('sensor_sync_valid') is True for x in rows))
 if name.endswith('.json') and p.exists():print(p.read_text())
print('TAIL',(r/'trial-1796578222194244903.log').read_text()[-600:])
