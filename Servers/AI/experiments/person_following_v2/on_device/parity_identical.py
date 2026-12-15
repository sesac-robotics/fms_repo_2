"""One-frame preprocessing/backend diagnostic; no acceptance threshold."""
import argparse
import hashlib
import json
from pathlib import Path
import cv2
import ncnn
import numpy as np
from ncnn_adapter import preprocess, decode_yolo26_raw

p = argparse.ArgumentParser()
p.add_argument('--root', type=Path, required=True)
p.add_argument('--video', required=True)
p.add_argument('--host', action='store_true')
a = p.parse_args()
cap = cv2.VideoCapture(a.video)
ok, frame = cap.read()
cap.release()
assert ok
local, geometry = preprocess(frame)
digest = lambda tensor: hashlib.sha256(tensor.tobytes()).hexdigest()
if a.host:
    np.save(a.root/'identical_tensor.npy', local)
tensor = np.load(a.root/'identical_tensor.npy')
net = ncnn.Net()
for key in ('use_vulkan_compute','use_fp16_packed','use_fp16_storage','use_fp16_arithmetic'):
    setattr(net.opt,key,False)
net.opt.num_threads = 2
assert net.load_param(str(a.root/'model/model.ncnn.param')) == 0
assert net.load_model(str(a.root/'model/model.ncnn.bin')) == 0
with net.create_extractor() as ex:
    assert ex.input('in0',ncnn.Mat(tensor)) == 0
    code, output = ex.extract('out0')
    assert code == 0
    raw = np.array(output,copy=True)
report = dict(local_preprocessed_sha256=digest(local), fed_tensor_sha256=digest(tensor),
              local_equals_host=bool(np.array_equal(local,tensor)),
              local_tensor_max_abs=float(np.abs(local-tensor).max()),
              raw_shape=list(raw.shape), decoded=decode_yolo26_raw(raw,geometry))
if a.host:
    np.save(a.root/'identical_host_output.npy',raw)
else:
    ref = np.load(a.root/'identical_host_output.npy')
    report.update(raw_max_abs=float(np.abs(raw-ref).max()),
                  raw_mean_abs=float(np.abs(raw-ref).mean()),
                  raw_allclose=bool(np.allclose(raw,ref,rtol=1e-3,atol=.02)),
                  host_decoded=decode_yolo26_raw(ref,geometry))
name = 'identical-host' if a.host else 'identical-pi'
(a.root/(name+'.json')).write_text(json.dumps(report,indent=2))
print(json.dumps(report),flush=True)
