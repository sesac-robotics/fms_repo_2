import ast,pathlib,threading
from types import SimpleNamespace
import numpy as np
from frozen_pair import FrozenPair
for name in ('frozen_pair.py','stage_distance_pair.py'):ast.parse(pathlib.Path(name).read_text())
scan=SimpleNamespace(stamp_ns=1,receive_ns=2,received=3.,frame_id='fixture',angle_min=0.,angle_increment=.1,range_min=.1,range_max=10.,scan_time=.1,time_increment=.01,ranges=[1.,float('inf')],camera_from_scan=np.eye(4),base_from_scan=np.eye(4))
b=SimpleNamespace(condition=threading.Condition(),scans=[scan])
p=FrozenPair.capture(np.zeros((2,2,3),dtype=np.uint8),dict(frame_id=7,owner_session='TEST'),b,dict(forward_m=1.,forward_uncertainty_m=None,lateral_m=None))
scan.ranges[0]=9.
import json
assert json.loads(p.wire)['scan']['ranges']==[1.,'+inf']
try:p.confirmed(dict(saved=True,frame_sequence=8));raise AssertionError()
except ValueError:pass
print('Immutable full-ray snapshot and frame binding passed; synthetic structure only')
