#!/usr/bin/env python3
"""로봇 카메라 → FM (VF): 카메라 사진(JPEG)을 조각내 UDP 로 보낸다. 패킷 모양은 Servers/FM/README.md
  python3 cam_udp.py 2 --usb                   # USB 카메라 (mate2, fmserver.local:5000 으로 초당 10장)
  python3 cam_udp.py 2                         # 핑키 카메라(picamera2)
  python3 cam_udp.py --list                    # 꽂힌 USB 카메라 보기
  python3 cam_udp.py 2 --usb --to 192.168.14.160   # 이름이 안 찾아지면 IP 로
USB 카메라는 카메라가 만든 JPEG 를 다시 압축하지 않고 그대로 보낸다 (로봇 CPU · 지연을 줄임).
카메라는 한 프로그램만 쓸 수 있다: ~/camera_stream/app.py (Flask) 가 켜져 있으면 먼저 끈다.
"""
import argparse
import csv
import glob
import os
import secrets
import socket
import struct
import time

import cv2
import numpy as np

HEADER = struct.Struct("!BBIHH")       # source(0 로봇), cam_id(로봇 번호), frame_id, chunk_idx, chunk_count
CHUNK = 1400


def send_jpeg(sock, addr, cam_id, frame_id, jpeg):
    parts = [jpeg[i:i + CHUNK] for i in range(0, len(jpeg), CHUNK)]
    for i, p in enumerate(parts):
        sock.sendto(HEADER.pack(0, cam_id, frame_id & 0xFFFFFFFF, i, len(parts)) + p, addr)


def resolve(host):
    while True:
        try:
            return socket.gethostbyname(host)
        except OSError:
            print(f"{host} 를 못 찾음, 3초 뒤 다시", flush=True)
            time.sleep(3)


def usb_cams():
    """꽂힌 USB 카메라 (영상이 나오는 index0 만)"""
    out, seen = [], set()
    for d in sorted(glob.glob("/dev/v4l/by-path/*-usb-*-video-index0")):   # 같은 카메라가 usb · usbv2 두 이름으로 보이기도 함
        if os.path.realpath(d) not in seen:
            seen.add(os.path.realpath(d))
            out.append(d)
    return out


def open_usb(dev, w, h, quality):
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)                           # 쌓인 옛 사진 말고 최신 사진
    st = {"raw": cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)}            # 카메라 JPEG 를 풀지 않고 그대로 받기
    if not cap.isOpened():
        raise SystemExit(f"카메라를 못 엶: {dev}")

    def grab():
        cap.grab()                                                # 버퍼에 남은 한 장 버리기
        ok, f = cap.read()
        if not ok or f is None:
            return None
        if st["raw"]:
            b = np.asarray(f).tobytes()
            if b[:2] == b"\xff\xd8":
                return b                                          # 카메라 JPEG 그대로
            print("카메라 JPEG 를 그대로 못 받음 → 로봇에서 압축해 보냄", flush=True)
            st["raw"] = False
            cap.set(cv2.CAP_PROP_CONVERT_RGB, 1)
            return None
        if f.ndim != 3 or f.shape[2] not in (1, 3, 4):
            return None
        ok, jpg = cv2.imencode(".jpg", f, [cv2.IMWRITE_JPEG_QUALITY, quality])
        return jpg.tobytes() if ok else None
    return grab, cap.release


def open_picam(w, h, quality, rotate):
    from picamera2 import Picamera2
    cam = Picamera2()
    cam.configure(cam.create_preview_configuration(main={"format": "RGB888", "size": (w, h)}))
    cam.start()

    def grab():
        f = cam.capture_array()
        if rotate == 180:
            f = cv2.rotate(f, cv2.ROTATE_180)                     # 핑키 카메라는 뒤집혀 있음
        ok, jpg = cv2.imencode(".jpg", f, [cv2.IMWRITE_JPEG_QUALITY, quality])
        return jpg.tobytes() if ok else None
    return grab, cam.close


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("robot_id", type=int, nargs="?")
    ap.add_argument("--to", default="fmserver.local")
    ap.add_argument("--port", type=int, default=5000)
    ap.add_argument("--fps", type=float, default=10.0)
    ap.add_argument("--size", default="640x480")
    ap.add_argument("--quality", type=int, default=80)
    ap.add_argument("--usb", nargs="?", const="auto", help="USB 카메라 (장치 경로, 없으면 첫 USB 카메라)")
    ap.add_argument("--rotate", type=int, choices=(0, 180), default=180, help="핑키 카메라 돌리기 (기본 180)")
    ap.add_argument("--list", action="store_true", help="꽂힌 USB 카메라 보기")
    ap.add_argument("--trace-file", help="전송 프레임 번호와 로봇 단조시계 기록 CSV (새 파일)")
    a = ap.parse_args()
    if a.list:
        print("\n".join(f"  {i + 1}. {d}" for i, d in enumerate(usb_cams())) or "  USB 카메라가 안 보임")
        return
    if a.robot_id is None:
        ap.error("robot_id 가 필요합니다 (예: python3 cam_udp.py 2 --usb)")
    w, h = map(int, a.size.split("x"))

    if a.usb:
        dev = a.usb if a.usb != "auto" else (usb_cams() or [None])[0]
        if dev is None:
            raise SystemExit("USB 카메라가 안 보임 (--list 로 확인)")
        (grab, close), name = open_usb(dev, w, h, a.quality), dev
    else:
        (grab, close), name = open_picam(w, h, a.quality, a.rotate), "핑키 카메라"

    trace_file = open(a.trace_file, 'x', newline='', buffering=1) if a.trace_file else None
    trace = csv.writer(trace_file) if trace_file else None
    if trace:
        trace.writerow(('frame_id', 'sent_monotonic_ns'))
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    ip, last_dns = resolve(a.to), time.monotonic()
    print(f"mate{a.robot_id} {name} → {a.to} ({ip}):{a.port}  초당 {a.fps}장", flush=True)
    # 측정 중 이전 카메라 실행의 프레임과 번호가 섞이지 않도록 높은 임의 번호에서 시작한다.
    t, fid = time.monotonic(), ((1 << 31) | secrets.randbits(30)) if trace else 0
    try:
        while True:
            jpg = grab()
            if jpg is None:
                time.sleep(0.05)
                continue
            try:
                send_jpeg(sock, (ip, a.port), a.robot_id, fid, jpg)
                if trace:
                    trace.writerow((fid & 0xffffffff, time.monotonic_ns()))
            except OSError as e:
                print("보내기 실패:", e, flush=True)
            if fid % 50 == 0:
                print(f"  #{fid}  {len(jpg) // 1024} KB", flush=True)
            fid += 1
            if time.monotonic() - last_dns > 30:                  # 관제 PC IP 가 바뀌어도 따라가게
                ip, last_dns = resolve(a.to), time.monotonic()
            t = max(t + 1.0 / a.fps, time.monotonic() - 1.0 / a.fps)   # 늦어지면 밀린 만큼 몰아 보내지 않음
            time.sleep(max(0.0, t - time.monotonic()))
    finally:
        close()
        sock.close()
        if trace_file:
            trace_file.close()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
