"""Drain previously persisted object jobs; no camera or robot connection."""
import os,sys,json,time
from pathlib import Path
ROOT=Path.cwd();sys.path.insert(0,str(ROOT/'pipelines/current'))
from candidate import Gate
from dispatcher_v2 import Dispatcher
out=Path(sys.argv[1]).resolve();assert (out/'objects.jsonl').exists(),'objects.jsonl missing'
g=Gate();g.next_deadline=time.monotonic()+10000
w={'t05':ROOT/'results/T05_integrated_20261212/model/weights/best.pt','resnet':ROOT/'models/disease_resnet50.pt'}
d=Dispatcher(out,g,w);result=d.finish();(out/'recovery_results.json').write_text(json.dumps(result,ensure_ascii=False,indent=2));print('recovered jobs:',result['jobs'],'failed:',result['failed'],'issues:',result['recovery_problems'])
