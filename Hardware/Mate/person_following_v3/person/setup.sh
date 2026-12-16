#!/bin/bash
# One-time setup on the robot, run inside this folder:  bash setup.sh
# Makes ./venv (uses the system ROS 2 / picamera2 / OpenCV packages) and installs ncnn into it.
set -e
cd "$(dirname "$0")"
python3 -m venv --system-site-packages venv
./venv/bin/pip install -q ncnn
./venv/bin/python -c "import ncnn, cv2, picamera2, rclpy; print('setup ok: ncnn', ncnn.__version__)"
