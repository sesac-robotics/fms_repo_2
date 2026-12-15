import tempfile,subprocess,sys,os
from pathlib import Path
from durable import Spool
with tempfile.TemporaryDirectory() as d:
 program='''import os,sys\nfrom durable import Spool\ns=Spool(sys.argv[1],min_free=0)\na={'session_id':'s','object_uuid':'o','observation_id':'v','inspection_type':'ripeness','attempt':0};b={**a,'inspection_type':'disease'}\ns.submit_pair([a,b],b'img')\nfor _ in range(2):\n j=s.claim();s.complete(j['key'],'COMPLETED',{})\ns.cleanup=lambda:os._exit(91)\ns.finalize_object('o')\n'''
 r=subprocess.run([sys.executable,'-c',program,d],env={**os.environ,'PYTHONPATH':str(Path(__file__).resolve().parents[3] / 'app' / 'strawberry')});assert r.returncode==91
 s=Spool(d,min_free=0);assert s.db.execute('select count(*) from final_results').fetchone()[0]==1;assert not list((Path(d)/'items').glob('*'));assert not s.problems;s.close()
print('SIGKILL equivalent at cleanup: final DB kept, restart cleaned')
