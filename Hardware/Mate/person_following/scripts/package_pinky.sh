#!/usr/bin/env bash
# Pinky에 복사할 person_following 패키지 압축 파일을 만든다(네트워크·로봇 접근 없음).
# usage: Hardware/Mate/person_following/scripts/package_pinky.sh [OUT_DIR]
# 결과: OUT_DIR/person_following_pinky_<commit>.tar.gz (기본 OUT_DIR: Hardware/Mate/person_following/dist, Git 제외)
# 장치별 프로필·보정 파일·키·선택 설정 스냅샷(AI Server 전용)은 넣지 않는다.
set -euo pipefail
HERE=$(cd "$(dirname "$0")/.." && pwd)
REPO=$(cd "$HERE/../../.." && pwd)
OUT=${1:-$HERE/dist}
mkdir -p "$OUT"
NAME="person_following_pinky_$(git -C "$REPO" rev-parse --short HEAD).tar.gz"
tar -C "$REPO/Servers/AI" \
    --exclude=__pycache__ --exclude='*.pyc' --exclude='person_following/selected_configs' \
    --exclude='person_following/sensor_fusion/mate1*.yaml' --exclude='person_following/sensor_fusion/camera_calibration.yaml' \
    --exclude='*.local.yaml' --exclude='*.key' --exclude='person_following/streams.yaml' \
    --exclude='person_following/ros_streams.yaml' \
    -czf "$OUT/$NAME" person_following
echo "$OUT/$NAME"
