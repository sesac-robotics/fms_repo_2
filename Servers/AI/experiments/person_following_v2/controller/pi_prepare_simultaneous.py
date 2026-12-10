import pathlib,json,os,hashlib,shutil,subprocess
root=pathlib.Path('/home/pinky/pf-v2-controller-1207/simultaneous-actual-1');root.mkdir(exist_ok=True)
old=pathlib.Path('/home/pinky/pf-v2-ncnn-1207/raw-assembly-1')
for name in ['assembly.py','application.py','observation.py','owned_raw_source.py','selected_lock.py','target_observation.py','local_geometry.py','ncnn_adapter.py']:
 shutil.copy2(old/name,root/name)
shutil.copytree(old/'capture-source',root/'capture-source',dirs_exist_ok=True)
(root/'rollback').mkdir(mode=0o700,exist_ok=True)
p=pathlib.Path('/proc/17383');source=pathlib.Path('/home/pinky/person_following/camera/camera_stream_app.py')
assert hashlib.sha256(source.read_bytes()).hexdigest()=='96b2b740b7db0a2b0b2dd314988d8c5730f3b104ccaea93cfa2f8a3ba3bce885'
cmd=[os.fsdecode(x) for x in p.joinpath('cmdline').read_bytes().rstrip(b'\0').split(b'\0')]
assert any('person_following.camera.camera_stream_app' == x for x in cmd)
snap=dict(pid=17383,cmd=cmd,cwd=str(p.joinpath('cwd').resolve()),exe=str(p.joinpath('exe').resolve()),start=p.joinpath('stat').read_text().split(') ',1)[1].split()[19])
for name,data in [('launch.json',json.dumps(snap).encode()),('environment.bin',p.joinpath('environ').read_bytes())]:
 q=root/'rollback'/name;q.write_bytes(data);q.chmod(0o600)
cfg=dict(profile='/home/pinky/person_following/sensor_fusion/mate1.yaml',profile_sha256='aea9dd0cfed76865f29833997d2a298e4af1c692cb698f1697bda541ad879692',control='/home/pinky/person_following/control.yaml',control_sha256='fc0e955e4e3d1728f318ae29fcdee7ac49e53b48418d20fbac1d22daf3686ec8',joint_topic='/mate1/joint_states')
(root/'local.json').write_text(json.dumps(cfg))
text=(old/'supervise_raw_trial.py').read_text().replace(str(old),str(root)).replace("root.parent/'venv/bin/python'","Path('/home/pinky/pf-v2-ncnn-1207/venv/bin/python')").replace("root.parent/'model/model.ncnn.param'","Path('/home/pinky/pf-v2-ncnn-1207/model/model.ncnn.param')").replace("root.parent/'model/model.ncnn.bin'","Path('/home/pinky/pf-v2-ncnn-1207/model/model.ncnn.bin')").replace("str(root/'controller-source/controller.py')","'/home/pinky/pf-v2-controller-1207/simultaneous_controller.py'").replace("'--seconds','30'","'--seconds','25'")
(root/'supervise.py').write_text(text)
print('STAGED',root)
