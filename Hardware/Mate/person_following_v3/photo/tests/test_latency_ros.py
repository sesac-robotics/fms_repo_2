#!/usr/bin/env python3
"""격리된 ROS에서 영상 번호가 FM 명령과 로봇 지연 기록까지 이어지는지 확인한다."""
import csv
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
from types import SimpleNamespace

if (os.getenv('RMW_IMPLEMENTATION') != 'rmw_cyclonedds_cpp' or
        os.getenv('ROS_DOMAIN_ID') != '217' or os.getenv('ROS_LOCALHOST_ONLY') != '1'):
    raise SystemExit('격리된 CycloneDDS 도메인 217과 localhost 설정이 필요합니다')
repo = Path(__file__).resolve().parents[5]
photo = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(repo / 'Servers' / 'FM'), str(photo)]
# 실제 HTTP 대신 정해진 인식 결과를 사용한다.
sys.modules['httpx'] = SimpleNamespace(Client=lambda **kw: SimpleNamespace(close=lambda: None))
from ai_client import AiClient
from camera import Cameras
from cam_udp import send_jpeg
from manager import Manager
from ros_driver import RosDriver
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from farmmate_msgs.msg import FollowCommand

rclpy.init(args=[])
node = Node('latency_test_source')
qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
command_pub = node.create_publisher(FollowCommand, '/mate238/follow_cmd', qos)
trace_pub = node.create_publisher(String, '/mate238/follow_trace', qos)
with tempfile.TemporaryDirectory() as directory:
    camera_log = Path(directory) / 'camera.csv'
    result = Path(directory) / 'result.csv'
    cams = Cameras()
    sock = SimpleNamespace(sendto=lambda packet, addr: cams.feed(packet))
    send_jpeg(sock, ('localhost', 5000), 238, 42, b'jpeg-test')
    camera_log.write_text('frame_id,sent_monotonic_ns\n42,%d\n' % time.monotonic_ns())
    proc = subprocess.Popen([sys.executable, str(photo / 'trace_follow.py'), '--robot', '238',
                             '--camera-log', str(camera_log), '--output', str(result), '--seconds', '5'],
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        deadline = time.monotonic() + 3.
        while time.monotonic() < deadline and (command_pub.get_subscription_count() < 1 or trace_pub.get_subscription_count() < 1):
            rclpy.spin_once(node, timeout_sec=.05)
        assert command_pub.get_subscription_count() and trace_pub.get_subscription_count(), '기록기 연결 실패'
        bot = SimpleNamespace(id=238, mf=command_pub, follow_trace=trace_pub)
        driver = SimpleNamespace(follow=lambda rid, action, reason, person, theta, dist, fid:
                                 RosDriver._follow(node, bot, None, action, reason, person, theta, dist, fid))
        robot = SimpleNamespace(id=238, state='FOLLOWING', ai_no=1, misses=0, last_seen=None, lost_at=None,
                                task=SimpleNamespace(wait_reason=None, person_id='card'))
        manager = Manager.__new__(Manager)
        manager.lock, manager.robots, manager.driver = threading.RLock(), {238: robot}, driver
        client = AiClient('http://127.0.0.1', cams)
        client._post = lambda *args: {'found': True, 'theta_deg': 10., 'distance_m': .5}
        os.environ.pop('FM_FOLLOW_TRACE', None)
        normal = []
        client._ask(238, 0, '/follow/track', {}, lambda *args, **kwargs: normal.append((args, kwargs)))
        assert normal and normal[0][1] == {}, '측정이 꺼졌을 때 기존 호출 형식이 바뀜'
        client.sent.clear()
        os.environ['FM_FOLLOW_TRACE'] = '1'
        client._ask(238, 1, '/follow/track', {}, manager.track_result)
        client.pool.shutdown()
        output, _ = proc.communicate(timeout=8)
        with result.open(newline='') as file:
            rows = list(csv.DictReader(file))
        assert proc.returncode == 0 and len(rows) == 1 and rows[0]['frame_id'] == '42', (output, rows)
        assert float(rows[0]['latency_ms']) >= 0, rows
        print('통과: UDP 프레임 번호 → FM AI 결과 → follow_cmd → 핑키 지연 기록')
    finally:
        if proc.poll() is None:
            proc.terminate()
            proc.wait(timeout=5)
node.destroy_node()
rclpy.shutdown()
