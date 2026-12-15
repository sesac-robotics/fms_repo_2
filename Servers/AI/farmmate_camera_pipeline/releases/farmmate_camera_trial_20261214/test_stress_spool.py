import tempfile
from pathlib import Path
from durable import Spool
with tempfile.TemporaryDirectory() as d:
 s=Spool(d,quota=64000,min_free=0);peak=0
 for n in range(100):
  a={'session_id':'s','object_uuid':str(n),'observation_id':'v','inspection_type':'ripeness','attempt':0};b={**a,'inspection_type':'disease'};s.submit_pair([a,b],b'x'*1000)
  peak=max(peak,sum(p.stat().st_size for p in (Path(d)/'items').glob('*')))
  for _ in range(2):j=s.claim();assert j;s.complete(j['key'],'COMPLETED',{})
  assert s.finalize_object(str(n));assert not list((Path(d)/'items').glob('*'))
 assert s.db.execute('select count(*) from final_results').fetchone()[0]==100;s.close()
 s=Spool(d,quota=64000,min_free=0);assert not s.problems;s.close();print('100 objects, 200 jobs, peak bytes',peak,'final active bytes 0')
