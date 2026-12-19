#!/usr/bin/env python3
"""핑키 단조시계로 프레임 전송부터 해당 follow_cmd 수신까지 측정한다."""
import argparse
import csv
import json
import math
import statistics
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from farmmate_msgs.msg import FollowCommand


def main():
    parser = argparse.ArgumentParser(description='영상 프레임별 추종 명령 지연 측정')
    parser.add_argument('--robot', type=int, required=True)
    parser.add_argument('--camera-log', required=True, help='cam_udp.py --trace-file 경로')
    parser.add_argument('--output', required=True, help='결과 CSV (새 파일)')
    parser.add_argument('--seconds', type=float, default=30.)
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error('--seconds는 양수여야 합니다')
    output = open(args.output, 'x', newline='')
    rclpy.init(args=[])
    node = Node('follow_latency_recorder')
    qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)
    commands, traces = {}, {}

    def on_command(message):
        if message.robot_id == args.robot:
            key = (message.stamp.sec, message.stamp.nanosec)
            commands[key] = (time.monotonic_ns(), message.action, message.reason)

    def on_trace(message):
        try:
            value = json.loads(message.data)
            key = (int(value['sec']), int(value['nanosec']))
            frame_id = int(value['frame_id'])
            if 0 <= frame_id <= 0xffffffff:
                traces[key] = frame_id
        except (KeyError, TypeError, ValueError, json.JSONDecodeError):
            return

    node.create_subscription(FollowCommand, f'/mate{args.robot}/follow_cmd', on_command, qos)
    node.create_subscription(String, f'/mate{args.robot}/follow_trace', on_trace, qos)
    print(f'{args.seconds:g}초 동안 영상과 추종 명령의 지연을 기록합니다.', flush=True)
    end = time.monotonic() + args.seconds
    try:
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=min(.1, max(0., end - time.monotonic())))
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        try:
            with open(args.camera_log, newline='') as file:
                sent = {}
                for row in csv.DictReader(file):
                    try:
                        sent[int(row['frame_id'])] = int(row['sent_monotonic_ns'])
                    except (KeyError, TypeError, ValueError):
                        continue  # 카메라 프로세스가 마지막 줄을 쓰는 중일 수 있다.
            writer = csv.writer(output)
            writer.writerow(('frame_id', 'command_sec', 'command_nanosec', 'sent_ns', 'received_ns', 'latency_ms', 'action', 'reason'))
            delays = []
            for key in sorted(commands, key=lambda k: commands[k][0]):
                recv, action, reason = commands[key]
                fid = traces.get(key)
                start = sent.get(fid)
                if start is None or recv < start:
                    continue
                delay = (recv - start) / 1e6
                delays.append(delay)
                writer.writerow((fid, *key, start, recv, round(delay, 3), action, reason))
            print(f'카메라 로그 전체 {len(sent)}장, 측정 중 명령 수신 {len(commands)}건, 프레임 연결 성공 {len(delays)}건')
            print('사진 전송 후 명령으로 선택되지 않은 프레임은 통신 누락으로 단정할 수 없습니다.')
            if delays:
                ordered = sorted(delays)
                print(f'지연 중앙값 {statistics.median(delays):.1f}ms, 평균 {statistics.mean(delays):.1f}ms, '
                      f'95% {ordered[math.ceil(.95 * len(ordered)) - 1]:.1f}ms, 최대 {max(delays):.1f}ms')
            else:
                print('연결된 기록이 없습니다. FM에서 FM_FOLLOW_TRACE=1을 켰는지 확인하세요.')
            print(f'결과: {args.output}')
        finally:
            output.close()


if __name__ == '__main__':
    main()
