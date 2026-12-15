#!/bin/bash
# 기본 3회 + 칸 조합 12가지 1회씩. 사용: ./sweep_all.sh <sim 파일> <결과 폴더> [FMS 루트, 기본 이 저장소]
# 파이썬: PY=... ./sweep_all.sh ... (numpy · pillow · pyyaml · httpx · fastapi 필요)
PY=${PY:-python3}
cd "$(dirname "$0")"
SIM_FMS=$3 timeout 1500 $PY -B $1 --runs 3 --out "$2/기본3회" > /dev/null 2>&1
for pair in 3-2,3-3 1-1,1-4 1-2,2-2 2-1,2-3 4-1,4-4 3-1,4-2 1-3,3-3 2-2,4-3 1-4,4-1 2-3,3-1 4-2,1-2 3-3,2-1; do
  SIM_FMS=$3 SIM_PAIR=$pair timeout 900 $PY -B $1 --runs 1 --out "$2/조합/$pair" > /dev/null 2>&1
done
