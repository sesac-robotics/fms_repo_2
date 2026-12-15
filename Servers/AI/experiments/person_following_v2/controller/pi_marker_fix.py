import pathlib,json,hashlib,os
r=pathlib.Path('/home/pinky/pf-v2-controller-1207');n=r/'marker-ready-1'
p=n/'local_range_hook.py';s=p.read_text().replace("self.cfg=config['fusion_config']","self.cfg=config['fusion_config']\n        self.cfg['calibration_yaml']=Path(self.cfg['calibration_yaml'])");p.write_text(s)
proc=pathlib.Path('/proc/19472');snap=dict(pid=19472,cmd=[os.fsdecode(x) for x in proc.joinpath('cmdline').read_bytes().rstrip(b'\0').split(b'\0')],cwd=str(proc.joinpath('cwd').resolve()),exe=str(proc.joinpath('exe').resolve()),start=proc.joinpath('stat').read_text().split(') ',1)[1].split()[19])
assert 'person_following.camera.camera_stream_app' in snap['cmd']
for name,data in [('launch.json',json.dumps(snap).encode()),('environment.bin',proc.joinpath('environ').read_bytes())]:
 q=n/'rollback'/name;q.write_bytes(data);q.chmod(0o600)
m=json.loads((n/'manifest.json').read_text());m[str(p)]=hashlib.sha256(p.read_bytes()).hexdigest();(n/'manifest.json').write_text(json.dumps(m,indent=2))
