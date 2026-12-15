"""Strict source-only launcher for existing W1 fenced assembly+rollback supervisor."""
import argparse
import hashlib
import json
import os
from pathlib import Path


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--manifest',required=True)
    p.add_argument('--execute-approved-takeover',action='store_true')
    a=p.parse_args();cfg=json.loads(Path(a.manifest).read_text())
    for path,digest in cfg['files'].items():
        if hashlib.sha256(Path(path).read_bytes()).hexdigest()!=digest:raise ValueError('Source/config hash mismatch: '+path)
    root=Path('/home/pinky/pf-v2-ncnn-1207/raw-assembly-1')
    snapshot=json.loads((root/'rollback/launch.json').read_text())
    proc=Path('/proc')/str(snapshot['pid'])
    if proc.joinpath('stat').read_text().split(') ',1)[1].split()[19]!=str(snapshot['start']):raise ValueError('Rollback snapshot stale: coordinator/W1 must capture current owner securely')
    for path in (root/'assembly.py',root/'capture-source/local_capture.py',root.parent/'model/model.ncnn.param',root.parent/'model/model.ncnn.bin',root/'rollback/environment.bin'):
        if not path.is_file():raise ValueError('Missing existing runtime dependency: '+str(path))
    out=Path(cfg['simultaneous_log'])
    if out.exists():raise ValueError('Fresh simultaneous output required')
    os.environ['PFV2_LOCAL_CONFIG']=cfg['local_config']
    os.environ['PFV2_SIMULTANEOUS_LOG']=str(out)
    os.environ['ROS_DOMAIN_ID']='11'
    os.environ['PYTHONPATH']=str(Path(__file__).parent)+':'+os.environ.get('PYTHONPATH','')
    source=Path(cfg['supervisor']).read_text()
    old="str(root/'controller-source/controller.py')"
    if source.count(old)!=1:raise ValueError('Reviewed supervisor injection seam changed')
    source=source.replace(old,repr(str(Path(__file__).with_name('simultaneous_controller.py'))))
    # Original source retains exact camera PID/source/cwd/env revalidation,
    # fenced assembly.run epoch and process-group cleanup/finally restoration.
    if not a.execute_approved_takeover:
        print('Preflight passed; no camera or ROS opened. Explicit takeover authorization required.');return
    exec(compile(source,cfg['supervisor'],'exec'),{'__name__':'__main__'})


if __name__=='__main__':main()
