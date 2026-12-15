import pathlib,hashlib,json,os,subprocess
root=pathlib.Path('/home/pinky/pf-v2-controller-1207/simultaneous-actual-1')
manifest={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in root.rglob('*.py')}
for p in [root/'local.json',pathlib.Path('/home/pinky/pf-v2-controller-1207/controller.py'),pathlib.Path('/home/pinky/pf-v2-controller-1207/simultaneous_controller.py'),pathlib.Path('/home/pinky/person_following/control.yaml'),pathlib.Path('/home/pinky/person_following/sensor_fusion/mate1.yaml')]:manifest[str(p)]=hashlib.sha256(p.read_bytes()).hexdigest()
(root/'manifest.json').write_text(json.dumps(manifest,indent=2))
os.environ.update(PFV2_LOCAL_CONFIG=str(root/'local.json'),PFV2_SIMULTANEOUS_LOG=str(root/'target-scan.jsonl'),PYTHONDONTWRITEBYTECODE='1',PYTHONPATH='/home/pinky/pf-v2-controller-1207:'+os.environ.get('PYTHONPATH',''),ROS_DOMAIN_ID='11')
for p,h in manifest.items():assert hashlib.sha256(pathlib.Path(p).read_bytes()).hexdigest()==h
subprocess.run(['/usr/bin/python3',str(root/'supervise.py')],check=True)
