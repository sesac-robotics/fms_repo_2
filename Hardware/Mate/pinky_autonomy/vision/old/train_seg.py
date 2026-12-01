#!/usr/bin/env python3
"""
4단계: YOLO11n-seg 학습 (RTX 3050 4GB 기준)

사용법 (~/pinky_pro/vision 에서):
  python3 train_seg.py
결과: ~/pinky_pro/runs/segment/path_v2/weights/best.pt
(주의: ~/pinky_pro/yolo11n-seg.pt 는 학습 전 '기본 모델'이고, 학습 결과가 아님)
"""
import torch
from ultralytics import YOLO

print('CUDA 사용 가능:', torch.cuda.is_available())
if torch.cuda.is_available():
    print('GPU:', torch.cuda.get_device_name(0))

model = YOLO('yolo11n-seg.pt')  # 처음 실행 시 자동 다운로드
model.train(
    data='/home/jiu/pinky_pro/vision/dataset/path_seg/data_local.yaml',
    imgsz=640,
    epochs=150,
    patience=0,        # 조기 종료 끔: 데이터가 적어 초반 검증 점수가 크게 흔들림 (v1은 31 epoch에서 잘못 멈춤)
    batch=8,           # 4GB VRAM이면 8이 안전. 메모리 부족(OOM) 나면 4로
    device=0 if torch.cuda.is_available() else 'cpu',
    workers=2,
    project='/home/jiu/pinky_pro/vision/runs/segment',
    name='path_v2',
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
