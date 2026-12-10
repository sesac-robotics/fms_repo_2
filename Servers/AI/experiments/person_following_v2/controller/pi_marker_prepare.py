import pathlib,json,hashlib,os,socket,shutil,subprocess
import yaml
r=pathlib.Path('/home/pinky/pf-v2-controller-1207');old=r/'simultaneous-actual-1';n=r/'marker-ready-1';n.mkdir(exist_ok=True)
for p in old.glob('*.py'):shutil.copy2(p,n/p.name)
for name in ['assembly.py','local_range_hook.py']:shutil.copy2(r/name,n/name)
shutil.copytree(old/'capture-source',n/'capture-source',dirs_exist_ok=True)
(n/'rollback').mkdir(mode=0o700,exist_ok=True)
p=pathlib.Path('/proc/18509');source=pathlib.Path('/home/pinky/person_following/camera/camera_stream_app.py');assert hashlib.sha256(source.read_bytes()).hexdigest()=='96b2b740b7db0a2b0b2dd314988d8c5730f3b104ccaea93cfa2f8a3ba3bce885'
cmd=[os.fsdecode(x) for x in p.joinpath('cmdline').read_bytes().rstrip(b'\0').split(b'\0')];assert 'person_following.camera.camera_stream_app' in cmd
snap=dict(pid=18509,cmd=cmd,cwd=str(p.joinpath('cwd').resolve()),exe=str(p.joinpath('exe').resolve()),start=p.joinpath('stat').read_text().split(') ',1)[1].split()[19])
for name,data in [('launch.json',json.dumps(snap).encode()),('environment.bin',p.joinpath('environ').read_bytes())]:
 q=n/'rollback'/name;q.write_bytes(data);q.chmod(0o600)
profile=pathlib.Path('/home/pinky/person_following/sensor_fusion/mate1.yaml');control=pathlib.Path('/home/pinky/person_following/control.yaml');cal=profile.parent/'camera_calibration.yaml'
cfg=yaml.safe_load(profile.read_text())['sources'][0];cfg['calibration_yaml']=str(cal)
assert cfg['static_extrinsic']['enabled'] is False and cfg['system_clocks_verified'] is False
fusion=dict(fusion_config=cfg,association=yaml.safe_load(control.read_text())['spatial']['lidar'],calibration_sha256=hashlib.sha256(cal.read_bytes()).hexdigest(),calibration_manifest={'provenance_verified':False},physical_calibration_verified=False)
(n/'fusion.json').write_text(json.dumps(fusion,indent=2));(r/'marker-phase-request.json').write_text(json.dumps({'phase':'center'}))
s=(old/'supervise.py').read_text().replace(str(old),str(n)).replace('timeout=45','timeout=100')
s=s.replace("'--calibration-sha256',","'--marker-roi-module',str(Path('/home/pinky/pf-v2-controller-1207/marker_roi.py')),'--marker-phase-request',str(Path('/home/pinky/pf-v2-controller-1207/marker-phase-request.json')),'--range-route-module',str(Path('/home/pinky/pf-v2-controller-1207/range_route.py')),'--local-range-config',str(root/'fusion.json'),'--calibration-sha256',")
(n/'supervise.py').write_text(s)
manifest={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in n.glob('*.py')}
for p in [profile,control,cal,n/'fusion.json',r/'marker_roi.py',r/'marker_ui.py',r/'range_route.py',r/'log_audit.py',r/'local_capture.py',r/'timestamps.py']:manifest[str(p)]=hashlib.sha256(p.read_bytes()).hexdigest()
(n/'manifest.json').write_text(json.dumps(manifest,indent=2))
# CLI parser validation only: --help cannot initialize producer/camera.
print(subprocess.run(['/home/pinky/pf-v2-ncnn-1207/venv/bin/python',str(n/'assembly.py'),'--help'],capture_output=True,text=True).returncode)
sock=socket.socket();sock.bind(('127.0.0.1',19653));sock.close();print('PI_PORT_FREE; READY',n)
