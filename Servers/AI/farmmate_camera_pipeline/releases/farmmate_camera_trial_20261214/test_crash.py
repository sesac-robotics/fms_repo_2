import tempfile,subprocess,sys,time,os,sqlite3
from pathlib import Path
from durable import Spool
with tempfile.TemporaryDirectory() as d:
 code='''from durable import Spool\nimport sys,time\ns=Spool(sys.argv[1]);s.submit(dict(session_id="s",object_uuid="o",observation_id="v",inspection_type="disease",attempt=0),b"crop");assert s.claim();print("claimed",flush=True);time.sleep(100)'''
 p=subprocess.Popen([sys.executable,'-c',code,d],stdout=subprocess.PIPE,text=True,cwd=Path(__file__).parent)
 assert p.stdout.readline().strip()=='claimed';p.kill();p.wait(timeout=5)
 s=Spool(d);row=s.claim();assert row and row['object_uuid']=='o';assert s.complete(row['key'],'COMPLETED',{'ok':True});s.close()
print('SIGKILL during RUNNING job recovered')
