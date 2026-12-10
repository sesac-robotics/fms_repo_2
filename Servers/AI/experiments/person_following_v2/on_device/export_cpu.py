"""Task-owned CPU export; run with isolated dependencies and network denied."""
import hashlib
import importlib.metadata as metadata
from pathlib import Path
import shutil
import socket
import os

os.environ.update(YOLO_AUTOINSTALL='False', YOLO_OFFLINE='True', CUDA_VISIBLE_DEVICES='')
root = Path('/tmp/fms-dev/v2-ncnn-real')
os.chdir(root)
os.environ['YOLO_CONFIG_DIR'] = str(root/'config')
def denied(*args, **kwargs):
    raise RuntimeError('network denied in export')
socket.socket.connect = denied
socket.create_connection = denied
assert metadata.version('pnnx') == '20260526'
assert metadata.version('ncnn') == '1.0.20261020'
source = Path('/root/fms_repo_2/Servers/AI/models/yolo26n.pt')
assert hashlib.sha256(source.read_bytes()).hexdigest() == '9b09cc8bf347f0fc8a5f7657480587f25db09b34bf33b0652110fb03a8ad4fef'
checkpoint = root/'yolo26n.pt'
shutil.copyfile(source, checkpoint)
from ultralytics import YOLO
import ultralytics.utils.checks as checks
def requirements(requirements, *args, **kwargs):
    # No installer path is allowed. Known export dependencies checked above.
    if requirements not in ('ncnn', 'pnnx==20260526'):
        raise RuntimeError(f'unexpected requirements: {requirements}')
    return True
checks.check_requirements = requirements
model = YOLO(str(checkpoint))
model.export(format='ncnn', imgsz=320, batch=1, device='cpu', quantize=None)
