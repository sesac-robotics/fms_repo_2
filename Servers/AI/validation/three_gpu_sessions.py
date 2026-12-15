"""Host GPU verification: three sessions in one server, never deletes prior data."""
import argparse
import json
import os
from pathlib import Path
import signal
import sqlite3
import subprocess
import time
import urllib.request

ROOT=Path(__file__).resolve().parents[1]
def request(port,path,data=None):
    req=urllib.request.Request(f'http://127.0.0.1:{port}'+path,data=None if data is None else json.dumps(data).encode(),headers={'Content-Type':'application/json'})
    with urllib.request.urlopen(req,timeout=5) as response:return json.loads(response.read())

def run(args):
    out=Path(args.output).resolve();out.mkdir(parents=True,exist_ok=False)
    env={**os.environ,'STRAWBERRY_PYTHON':args.inference_python,'SERVER_PYTHON':args.server_python,'STRAWBERRY_DYNAMIC_SESSIONS':'1','STRAWBERRY_RUNS_DIR':str(out),'AI_PORT':str(args.port),'STRAWBERRY_INPUT_FPS':'30','STRAWBERRY_PROCESSING_FPS':'15','YOLO_CONFIG_DIR':str(out/'yolo'),'MPLCONFIGDIR':str(out/'mpl')}
    log=(out/'server.log').open('w');p=subprocess.Popen([str(ROOT/'start.sh')],cwd=ROOT,env=env,stdout=log,stderr=subprocess.STDOUT)
    records=[]
    try:
        deadline=time.monotonic()+180
        while time.monotonic()<deadline:
            try:
                if request(args.port,'/health')['strawberry_ready']:break
            except Exception:pass
            if p.poll() is not None:raise RuntimeError('server exited; inspect server.log')
            time.sleep(.2)
        else:raise TimeoutError('server readiness')
        worker=subprocess.check_output(['pgrep','-P',str(p.pid)],text=True).split();assert len(worker)==1
        print('server',p.pid,'worker',worker[0],flush=True)
        all_ids=set()
        for index in range(3):
            start=request(args.port,'/strawberry/session/start',{'robot_id':'mate3','task_id':str(index),'input':args.video});sid=start['session_id'];print('start',sid,flush=True)
            time.sleep(args.duration)
            request(args.port,'/strawberry/session/stop',{})
            session=out/('run_'+sid);deadline=time.monotonic()+90
            while time.monotonic()<deadline:
                try:state=json.loads((session/'session_status.json').read_text())
                except (OSError,ValueError):state={}
                if state.get('status') in ('COMPLETED','FAILED'):break
                time.sleep(.2)
            else:raise TimeoutError('session drain')
            with sqlite3.connect(session/'durable_spool/spool.sqlite') as db:
                results=[json.loads(x[0]) for x in db.execute('select result from final_results')]
                jobs=dict(db.execute('select state,count(*) from jobs group by state'))
            objects=[json.loads(line) for line in (session/'objects.jsonl').read_text().splitlines()]
            ids={item['object_uuid'] for item in results}
            assert state['status']=='COMPLETED' and state['processed_frames']>0 and results
            assert len(results)==len(objects) and not set(jobs).intersection(('QUEUED','RUNNING','FAILED'))
            assert all(item['session_id']==sid for item in results) and not all_ids.intersection(ids)
            assert subprocess.check_output(['pgrep','-P',str(p.pid)],text=True).split()==worker
            all_ids.update(ids);records.append({'session_id':sid,'status':state,'jobs':jobs,'objects':len(objects),'results':len(results),'end_reasons':sorted({x['end_reason'] for x in objects})})
            print('completed',sid,'frames',state['processed_frames'],'objects',len(objects),'jobs',jobs,flush=True)
            while request(args.port,'/health')['strawberry'].get('input')!='idle':time.sleep(.1)
        (out/'verification.json').write_text(json.dumps({'server_pid':p.pid,'worker_pid':int(worker[0]),'sessions':records},indent=2))
    finally:
        if p.poll() is None:p.send_signal(signal.SIGINT)
        try:p.wait(timeout=60)
        except subprocess.TimeoutExpired:p.kill();p.wait()
        log.close()
    if p.returncode:raise RuntimeError('server shutdown failed: '+str(p.returncode))

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--video',required=True);parser.add_argument('--output',required=True);parser.add_argument('--server-python',required=True);parser.add_argument('--inference-python',required=True);parser.add_argument('--port',type=int,default=19512);parser.add_argument('--duration',type=float,default=9);run(parser.parse_args())
