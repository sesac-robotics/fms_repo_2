"""Unmodified ResNet helpers extracted from finetune/fit_ood.py."""
import cv2
import numpy as np
import torch
import torch.nn as nn
import torchvision
UPSTREAM_SHA256 = '3eef4d88ba0a23c5c55197ddf3ec51ae7d7c3edad837231b971e2c8ec61b6438'

MEAN = np.array([0.485, 0.456, 0.406], np.float32)

STD = np.array([0.229, 0.224, 0.225], np.float32)

def load_model(path, dev):
    ck = torch.load(path, map_location='cpu', weights_only=True)
    m = torchvision.models.resnet50(weights=None)
    m.fc = nn.Linear(m.fc.in_features, len(ck['classes']))
    m.load_state_dict(ck['model_state_dict'])
    return m.to(dev).eval(), ck['classes']

def to_tensor(bgr):
    h, w = bgr.shape[:2]
    s = min(h, w)
    bgr = bgr[(h - s) // 2:(h - s) // 2 + s, (w - s) // 2:(w - s) // 2 + s]
    rgb = cv2.resize(bgr, (512, 512), interpolation=cv2.INTER_AREA)[:, :, ::-1]
    return ((rgb.astype(np.float32) / 255.0 - MEAN) / STD).transpose(2, 0, 1)

@torch.no_grad()
def features(model, batch, dev):
    """batch: (N,3,512,512) float32 → (logits, 2048 features)"""
    m = model
    x = torch.from_numpy(np.ascontiguousarray(batch)).to(dev)
    with torch.autocast('cuda', dtype=torch.float16, enabled=dev == 'cuda'):
        x = m.maxpool(m.relu(m.bn1(m.conv1(x))))
        x = m.layer4(m.layer3(m.layer2(m.layer1(x))))
        f = torch.flatten(m.avgpool(x), 1)
        logits = m.fc(f)
    return logits.float().cpu().numpy(), f.float().cpu().numpy()
