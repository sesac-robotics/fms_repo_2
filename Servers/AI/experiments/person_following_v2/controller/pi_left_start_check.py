import pathlib,json,os,socket,hashlib
r=pathlib.Path('/home/pinky/pf-v2-controller-1207');n=r/'marker-left-v2'
s=socket.socket();s.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1);s.bind(('127.0.0.1',19653));s.close()
p=pathlib.Path('/proc/20376');cmd=[os.fsdecode(x) for x in p.joinpath('cmdline').read_bytes().rstrip(b'\0').split(b'\0')];assert 'person_following.camera.camera_stream_app' in cmd
assert hashlib.sha256(pathlib.Path('/home/pinky/person_following/camera/camera_stream_app.py').read_bytes()).hexdigest()=='96b2b740b7db0a2b0b2dd314988d8c5730f3b104ccaea93cfa2f8a3ba3bce885'
snap=dict(pid=20376,cmd=cmd,cwd=str(p.joinpath('cwd').resolve()),exe=str(p.joinpath('exe').resolve()),start=p.joinpath('stat').read_text().split(') ',1)[1].split()[19])
for name,data in [('launch.json',json.dumps(snap).encode()),('environment.bin',p.joinpath('environ').read_bytes())]:
 q=n/'rollback'/name;q.write_bytes(data);q.chmod(0o600)
print('PORT_FREE; OWNER20376_FRESH; LEFT_ONLY')
