import pathlib,json,hashlib,ast
r=pathlib.Path('/home/pinky/pf-v2-controller-1207');n=r/'marker-ready-1'
p=n/'assembly.py';s=p.read_text();s=s.replace("OwnedRawSource(config['capture_module'],config['seconds'],0,","OwnedRawSource(config['capture_module'],config['seconds']+60,0,")
s=s.replace("confirmation=marker_callback(frame,phase=requested,","roi_wait_started=time.monotonic()\n                            confirmation=marker_callback(frame,phase=requested,")
s=s.replace("marker_confirmed.add(requested)","deadline+=time.monotonic()-roi_wait_started\n                            marker_confirmed.add(requested)")
s=s.replace("config['seconds']+5:","config['seconds']+65:")
ast.parse(s);p.write_text(s)
manifest=json.loads((n/'manifest.json').read_text());manifest[str(p)]=hashlib.sha256(p.read_bytes()).hexdigest();(n/'manifest.json').write_text(json.dumps(manifest,indent=2))
# One executable launch gate, does not run until invoked after final approval.
text='''import os,pathlib,json,hashlib,runpy
r=pathlib.Path('/home/pinky/pf-v2-controller-1207');n=r/'marker-ready-1'
for p,h in json.loads((n/'manifest.json').read_text()).items():
 assert hashlib.sha256(pathlib.Path(p).read_bytes()).hexdigest()==h,p
os.environ.update(PFV2_LOCAL_CONFIG=str(r/'simultaneous-actual-1/local.json'),PFV2_SIMULTANEOUS_LOG=str(n/'marker-decisions.jsonl'),PYTHONPATH=str(r)+':'+os.environ.get('PYTHONPATH',''),PYTHONDONTWRITEBYTECODE='1',ROS_DOMAIN_ID='11')
runpy.run_path(str(n/'supervise.py'),run_name='__main__')
'''
(n/'start.py').write_text(text)
print('AST_OK;25sec sampling+shared60secROI wait; outer100sec; NOT STARTED')
