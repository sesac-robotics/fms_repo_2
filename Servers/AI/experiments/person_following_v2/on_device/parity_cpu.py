"""One selected offline frame, identical preprocessed tensor, CPU reference parity."""
import json
from pathlib import Path
import cv2
import numpy as np
import torch
import ncnn
from ultralytics import YOLO
from ncnn_adapter import preprocess, decode_yolo26_raw

root = Path('/tmp/fms-dev/v2-ncnn-real')
cap = cv2.VideoCapture('/workspace/fms_repo_2/Servers/AI/data/test_dataset/dynamic/forward_backward/1_forward_backward_20261124_152311_334986.mp4')
ok, frame = cap.read()
cap.release()
assert ok
tensor, geometry = preprocess(frame)
model = YOLO(str(root/'yolo26n.pt')).model.cpu().eval()
model.model[-1].export = True
with torch.no_grad():
    reference = model(torch.from_numpy(tensor[None]))
if isinstance(reference, (tuple, list)):
    reference = reference[0]
reference = reference.numpy().squeeze(0)
net = ncnn.Net()
net.opt.use_vulkan_compute = False
net.opt.num_threads = 1
assert net.load_param(str(root/'yolo26n_ncnn_model/model.ncnn.param')) == 0
assert net.load_model(str(root/'yolo26n_ncnn_model/model.ncnn.bin')) == 0
with net.create_extractor() as ex:
    assert ex.input(net.input_names()[0], ncnn.Mat(tensor)) == 0
    code, out = ex.extract(net.output_names()[0])
    assert code == 0
    actual = np.array(out, copy=True)
np.save(root/'reference_ncnn.npy', actual)
print('SHAPES', reference.shape, actual.shape, flush=True)
print('SAMPLE', actual.reshape(-1)[:12], flush=True)
report = dict(input_names=list(net.input_names()), output_names=list(net.output_names()),
              reference_shape=reference.shape, ncnn_shape=actual.shape,
              reference_people=decode_yolo26_raw(reference, geometry),
              ncnn_people=decode_yolo26_raw(actual, geometry))
if reference.shape == actual.shape:
    report['max_abs_all_rows'] = float(np.abs(reference-actual).max())
(root/'parity.json').write_text(json.dumps(report, indent=2))
print(json.dumps(report))
