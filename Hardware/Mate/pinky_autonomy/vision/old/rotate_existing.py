#!/usr/bin/env python3
"""이미 저장된 jpg를 제자리에서 180도 회전 (한 번만 실행할 것!)
사용법: python3 rotate_existing.py ~/pinky_pro/dataset/raw
"""
import glob, os, sys
import cv2

d = os.path.expanduser(sys.argv[1])
files = sorted(glob.glob(os.path.join(d, '*.jpg')))
for f in files:
    cv2.imwrite(f, cv2.rotate(cv2.imread(f), cv2.ROTATE_180))
print(f'{len(files)}장 회전 완료')
