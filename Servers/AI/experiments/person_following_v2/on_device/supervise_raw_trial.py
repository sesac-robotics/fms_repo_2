"""Task-only approved takeover supervisor. Never prints saved environment."""
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time
from urllib.request import urlopen

root=Path('/home/pinky/pf-v2-ncnn-1207/raw-assembly-1')
rollback=root/'rollback'
snapshot=json.loads((rollback/'launch.json').read_text())
camera_source=Path('/home/pinky/person_following/camera/camera_stream_app.py')
expected='96b2b740b7db0a2b0b2dd314988d8c5730f3b104ccaea93cfa2f8a3ba3bce885'
digest=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
pid=snapshot['pid']
proc=Path('/proc')/str(pid)
assert proc.joinpath('cmdline').read_bytes().rstrip(b'\0').split(b'\0')==[x.encode() for x in snapshot['cmd']]
assert str(proc.joinpath('cwd').resolve())==snapshot['cwd']
assert str(proc.joinpath('exe').resolve())==snapshot['exe']
assert proc.joinpath('stat').read_text().split(') ',1)[1].split()[19]==str(snapshot['start'])
assert digest(camera_source)==expected
environment={}
for entry in (rollback/'environment.bin').read_bytes().split(b'\0'):
    if entry:
        key,value=entry.split(b'=',1)
        environment[os.fsdecode(key)]=os.fsdecode(value)
stamp=str(time.time_ns())
output=root/('raw-trial-'+stamp)
audit=root/('takeover-'+stamp+'.json')
record=dict(original_pid=pid,original_source_sha256=expected,output=str(output))
task=None
stopped=False
try:
    os.kill(pid,signal.SIGTERM)
    stopped=True
    deadline=time.monotonic()+5
    while proc.exists() and time.monotonic()<deadline: time.sleep(.05)
    assert not proc.exists(),'old owner did not exit; do not open second camera'
    record['old_owner_exited']=True
    state=Path('/home/pinky/pf-v2-ncnn-1207/raw-session-state.json')
    old=json.loads(state.read_text()) if state.exists() else {}
    epoch=old.get('pi-owned-raw-ingress',-1)+1
    cmd=[str(root.parent/'venv/bin/python'),str(root/'assembly.py'),'--capture-module',str(root/'capture-source/local_capture.py'),
         '--confirm-exclusive-owner','--controller-module',str(root/'controller-source/controller.py'),
         '--param',str(root.parent/'model/model.ncnn.param'),'--weights',str(root.parent/'model/model.ncnn.bin'),
         '--input-blob','in0','--output-blob','out0','--source','pi-owned-raw-ingress','--epoch',str(epoch),
         '--target-id','1','--generation','1','--sole-person','--session-state',str(state),'--output',str(output),
         '--frames','10000','--seconds','30','--deadline-ms','1000','--calibration',
         '/home/pinky/person_following/sensor_fusion/camera_calibration.yaml','--calibration-sha256',
         '7fbf93666c6683c19f678e75baeba689cecf1623a8637b3127bf553468acec48']
    record['command']=cmd
    with (root/('trial-'+stamp+'.log')).open('xb') as log:
        task=subprocess.Popen(cmd,cwd=root,stdout=log,stderr=subprocess.STDOUT,start_new_session=True,
                              env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1'))
        record['task_pid']=task.pid
        try: record['task_returncode']=task.wait(timeout=45)
        except subprocess.TimeoutExpired:
            record['outer_timeout']=True
            os.killpg(task.pid,signal.SIGINT)
            try: task.wait(timeout=2)
            except subprocess.TimeoutExpired:
                os.killpg(task.pid,signal.SIGKILL);task.wait(timeout=2)
finally:
    if task is not None:
        # Kill only this task process group, after normal source cleanup as well.
        try: os.killpg(task.pid,signal.SIGTERM)
        except ProcessLookupError: pass
        time.sleep(.2)
        try: os.killpg(task.pid,signal.SIGKILL)
        except ProcessLookupError: pass
        record['task_group_released']=True
    if stopped:
        assert digest(camera_source)==expected,'original camera source changed'
        logfile=root/('restored-camera-'+stamp+'.log')
        with logfile.open('xb') as log:
            restored=subprocess.Popen(snapshot['cmd'],executable=snapshot['exe'],cwd=snapshot['cwd'],
                env=environment,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        record['restored_pid']=restored.pid
        headers={}
        for attempt in range(15):
            try:
                with urlopen('http://127.0.0.1:5000/video_feed',timeout=2) as response:
                    for _ in range(40):
                        line=response.readline(4097)
                        if b':' in line:
                            key,value=line.split(b':',1)
                            if key.lower() in (b'x-frame-id',b'x-capture-timestamp-ns',b'x-clock-domain'):
                                headers[key.decode()]=value.strip().decode()
                        if len(headers)==3: break
                if len(headers)==3: break
            except Exception: time.sleep(.5)
        record['restored_frame_headers']=headers
        record['restored_alive']=restored.poll() is None
        record['restored_source_sha256']=digest(camera_source)
    audit.write_text(json.dumps(record,indent=2))
    print(json.dumps(record),flush=True)
