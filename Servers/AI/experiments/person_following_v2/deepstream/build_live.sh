#!/bin/sh
set -eu
cd /task
g++ -std=c++17 -pthread sdk_runner.cpp -o sdk_runner -I/opt/nvidia/deepstream/deepstream/includes -I/usr/local/cuda/include $(pkg-config --cflags --libs gstreamer-app-1.0) -L/opt/nvidia/deepstream/deepstream/lib -lnvdsgst_meta -lnvds_meta -lnvdsgst_helper -Wl,-rpath,/opt/nvidia/deepstream/deepstream/lib
g++ -std=c++17 -pthread test_python_appsrc.cpp -o test_python_appsrc $(pkg-config --cflags --libs gstreamer-app-1.0)
PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 test_python_appsrc.py
