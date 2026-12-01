#!/usr/bin/env python3
"""
4단계: YOLO11n-seg 학습 (RTX 3050 4GB 기준)

사용법 (~/pinky_pro/vision 에서):
  python3 train_yolo.py                                              # 기존 데이터셋 → path_v2
  python3 train_yolo.py --dataset dataset/path_seg_v2 --name path_v3  # 새 데이터셋

  --dataset : Roboflow에서 받은 zip을 푼 폴더 (data.yaml, train/, valid/ 가 있는 곳)
              → 그 안에 이 PC 경로용 data_local.yaml 을 자동으로 만들어서 사용
  --name    : 결과 폴더 이름 → runs/segment/<name>/weights/best.pt

(주의: ~/pinky_pro/yolo11n-seg.pt 는 학습 전 '기본 모델'이고, 학습 결과가 아님)
"""
import argparse
import os

import torch
import yaml
from ultralytics import YOLO

ap = argparse.ArgumentParser()
ap.add_argument('--dataset', default='dataset/path_seg')
ap.add_argument('--name', default='path_v2')
ap.add_argument('--epochs', type=int, default=150)
ap.add_argument('--batch', type=int, default=8)
ap.add_argument('--base', default='yolo11n-seg.pt', help='시작 모델 (기본: 사전학습 모델)')
args = ap.parse_args()

ds = os.path.abspath(os.path.expanduser(args.dataset))
with open(os.path.join(ds, 'data.yaml')) as f:
    src = yaml.safe_load(f)
local = {
    'path': ds,
    'train': 'train/images',
    'val': 'valid/images' if os.path.isdir(os.path.join(ds, 'valid/images')) else 'train/images',
    'nc': src['nc'],
    'names': src['names'],
}
data_yaml = os.path.join(ds, 'data_local.yaml')
with open(data_yaml, 'w') as f:
    yaml.safe_dump(local, f, allow_unicode=True, sort_keys=False)
n_train = len(os.listdir(os.path.join(ds, 'train/images')))
print(f'데이터셋: {ds}  (train {n_train}장, 클래스 {src["names"]})')
print('결과 폴더:', os.path.abspath(f'runs/segment/{args.name}'))

print('CUDA 사용 가능:', torch.cuda.is_available())
if torch.cuda.is_available():
    print('GPU:', torch.cuda.get_device_name(0))

model = YOLO(args.base)  # 처음 실행 시 자동 다운로드
model.train(
    data=data_yaml,
    imgsz=640,
    epochs=args.epochs,
    patience=0,        # 조기 종료 끔: 데이터가 적어 초반 검증 점수가 크게 흔들림 (v1은 31 epoch에서 잘못 멈춤)
    batch=args.batch,  # 4GB VRAM이면 8이 안전. 메모리 부족(OOM) 나면 4로
    device=0 if torch.cuda.is_available() else 'cpu',
    workers=2,
    project=os.path.abspath('runs/segment'),
    name=args.name,
    cache=True,        # 이미지를 메모리에 올려 속도 향상
    exist_ok=True,
    # --- 증강: 이 환경에 맞게 조정 ---
    fliplr=0.5,        # 좌우 반전: 통로는 좌우 대칭이라 OK (라벨도 같이 반전됨)
    flipud=0.0,        # 상하 반전 금지: 바닥은 항상 아래
    degrees=5.0,       # 약간의 기울기
    hsv_v=0.5,         # 밝기 변화 (조명 대비)
    mosaic=1.0,
    close_mosaic=10,
)

metrics = model.val()
print('mask mAP50   :', round(metrics.seg.map50, 3))
print('mask mAP50-95:', round(metrics.seg.map, 3))
print('모델:', os.path.abspath(f'runs/segment/{args.name}/weights/best.pt'))
