#!/usr/bin/env python3
"""
FM 없이 혼자 시험 — 관제(FM) 대신 move_cmd 를 보내고 move_status 를 기다림 (2026-12-11)

move_node(farmmate_mission launch) 가 떠 있어야 함. FM 서버와 동시에 쓰지 말 것 (cmd_no 가 섞임).
좌표 · yaw 는 FM 그래프(robot_graph_mate2.json)에서 채움 (yaw = 다음 노드 쪽, FM 과 같게).

  python3 fm_sim.py --ns mate4 home C1           # 초기 위치: 충전 칸 C1 (칸 노드 → base 4.0cm 보정, 밖을 보는 방향)
  python3 fm_sim.py --ns mate4 trip C1 1-1       # FM 처럼: DOCK_OUT C1 → MOVE 2개씩 → DOCK_IN [W1, 1-1]
  python3 fm_sim.py --ns mate4 trip 1-1 C1 --step   # 명령마다 Enter 를 눌러야 보냄
  python3 fm_sim.py --ns mate4 move N1 R4        # 명령 하나씩
  python3 fm_sim.py --ns mate4 in W1 1-1         # DOCK_IN (마지막 = 칸)
  python3 fm_sim.py --ns mate4 out C1            # DOCK_OUT (칸 → 접근 노드)
  python3 fm_sim.py --ns mate4 stop
  python3 fm_sim.py trip C1 1-1 --dry            # ROS 없이 보낼 명령만 출력

실패(FAILED)하면 FM 처럼 2초 뒤 같은 명령을 다시 보냄 (--retry 번, 기본 1). 그래도 실패하면 멈춤.
"""
import argparse
import heapq
import json
import math
import os
import sys
import time

MOVE, DOCK_IN, DOCK_OUT, STOP = 1, 2, 3, 4
TYPE_NAME = {MOVE: 'MOVE', DOCK_IN: 'DOCK_IN', DOCK_OUT: 'DOCK_OUT', STOP: 'STOP'}
STATE_NAME = {1: 'ACCEPTED', 2: 'PASSED', 3: 'ARRIVED', 4: 'DONE', 5: 'FAILED'}
BODY_TO_BASE = 0.040          # 칸 노드 → 꽂혀 있을 때 base (12-14 실측, move_core charger_back 과 같게. 예전 0.065)
HERE = os.path.dirname(os.path.abspath(__file__))


class Graph:
    def __init__(self, path):
        with open(path, encoding='utf-8') as f:
            g = json.load(f)
        self.nodes = {str(k): (float(v[0]), float(v[1])) for k, v in g['nodes'].items()}
        self.slots = {str(k): dict(v) for k, v in (g.get('slots') or {}).items()}
        self.chargers = set((g.get('kinds') or {}).get('charger') or [])
        self.adj = {k: set() for k in self.nodes}
        for e in g['edges']:
            a, b = str(e[0]), str(e[1])
            if a in self.adj and b in self.adj:
                self.adj[a].add(b)
                self.adj[b].add(a)

    def xy(self, name):
        if name in self.slots:
            return float(self.slots[name]['x']), float(self.slots[name]['y'])
        if name in self.nodes:
            return self.nodes[name]
        raise ValueError(f'그래프에 없는 이름: {name}')

    def approach(self, slot):
        return str(self.slots[slot]['approach'])

    def path(self, a, b):
        """노드 a → b 최단 경로 (거리). 없으면 ValueError"""
        dist, prev, q = {a: 0.0}, {}, [(0.0, a)]
        while q:
            d, u = heapq.heappop(q)
            if u == b:
                break
            if d > dist[u]:
                continue
            for v in self.adj[u]:
                nd = d + math.dist(self.nodes[u], self.nodes[v])
                if nd < dist.get(v, 1e9):
                    dist[v], prev[v] = nd, u
                    heapq.heappush(q, (nd, v))
        if b not in dist:
            raise ValueError(f'{a} → {b} 길 없음')
        out = [b]
        while out[-1] != a:
            out.append(prev[out[-1]])
        return out[::-1]

    def home_pose(self, slot):
        """충전 칸 → (x, y, yaw) base 기준. 칸 노드 = 몸 가운데, 방향 = 접근 노드 쪽(90° 단위)"""
        cx, cy = self.xy(slot)
        ax, ay = self.nodes[self.approach(slot)]
        out = round(math.atan2(ay - cy, ax - cx) / (math.pi / 2)) * (math.pi / 2)
        return cx + BODY_TO_BASE * math.cos(out), cy + BODY_TO_BASE * math.sin(out), out


def make_cmd(g, typ, names, full_path=None, slot=''):
    """명령 dict. yaw = full_path 에서 다음 이름 쪽 (마지막은 앞에서 온 방향)"""
    fp = list(full_path or names)
    xs, ys, yaws = [], [], []
    for n in names:
        x, y = g.xy(n)
        i = fp.index(n)
        if i + 1 < len(fp):
            nx, ny = g.xy(fp[i + 1])
            yaw = math.atan2(ny - y, nx - x)
        elif i > 0:
            px, py = g.xy(fp[i - 1])
            yaw = math.atan2(y - py, x - px)
        else:
            yaw = 0.0
        xs.append(x)
        ys.append(y)
        yaws.append(yaw)
    return dict(type=typ, nodes=list(names), x=xs, y=ys, yaw=yaws, slot_id=slot)


def plan_trip(g, start, goal):
    """FM 처럼: 칸에서 시작하면 DOCK_OUT, 노드 2개씩 MOVE, 칸이 목적지면 마지막을 DOCK_IN [접근 노드, 칸]"""
    cmds = []
    if start in g.slots:
        cur = g.approach(start)
        cmds.append(make_cmd(g, DOCK_OUT, [cur], [start, cur], slot=start))
    elif start in g.nodes:
        cur = start
    else:
        raise ValueError(f'출발 {start} 이 그래프에 없음')
    if goal in g.slots:
        target = g.approach(goal)
    elif goal in g.nodes:
        target = goal
    else:
        raise ValueError(f'목적지 {goal} 이 그래프에 없음')
    p = g.path(cur, target)
    full = p + ([goal] if goal in g.slots else [])
    rest = p[1:]
    if goal in g.slots:
        last = rest[-1:] if rest else [cur]
        moves = rest[:-1]
    else:
        last, moves = None, rest
    for i in range(0, len(moves), 2):
        cmds.append(make_cmd(g, MOVE, moves[i:i + 2], full))
    if goal in g.slots:
        cmds.append(make_cmd(g, DOCK_IN, last + [goal], full, slot=goal))
    return cmds


def describe(c):
    pts = ', '.join(f'{n}({x:.2f},{y:.2f},{math.degrees(w):.0f}°)' for n, x, y, w in zip(c['nodes'], c['x'], c['y'], c['yaw']))
    return f'{TYPE_NAME[c["type"]]} [{pts}]' + (f' slot={c["slot_id"]}' if c['slot_id'] else '')


def main():
    ap = argparse.ArgumentParser(description='FM 없이 move_cmd 보내기')
    ap.add_argument('what', choices=['home', 'trip', 'move', 'in', 'out', 'stop'])
    ap.add_argument('names', nargs='*')
    ap.add_argument('--ns', default='mate4')
    ap.add_argument('--robot-id', type=int, default=0, help='기본: 이름표의 숫자')
    ap.add_argument('--graph', default=os.path.join(HERE, 'robot_graph_mate2.json'))
    ap.add_argument('--step', action='store_true', help='명령마다 Enter 기다림')
    ap.add_argument('--retry', type=int, default=1, help='FAILED 때 다시 보낼 횟수 (FM 은 2초 뒤 다시 보냄)')
    ap.add_argument('--timeout', type=float, default=180.0, help='명령 하나 기다리는 최대 시간 (s)')
    ap.add_argument('--yaw', type=float, default=None, help='home 을 일반 노드로 할 때 방향 (도)')
    ap.add_argument('--dry', action='store_true', help='ROS 없이 명령만 출력')
    a = ap.parse_args()
    g = Graph(a.graph)
    rid = a.robot_id or int(''.join(ch for ch in a.ns if ch.isdigit()) or 0)

    if a.what == 'home':
        if len(a.names) != 1:
            sys.exit('home 은 칸(또는 노드) 이름 하나')
        n = a.names[0]
        if n in g.slots:
            x, y, yaw = g.home_pose(n)
        else:
            if a.yaw is None:
                sys.exit(f'{n} 은 칸이 아님 → --yaw 도 주세요')
            (x, y), yaw = g.xy(n), math.radians(a.yaw)
        print(f'초기 위치 {n}: base ({x:.3f}, {y:.3f}) yaw {math.degrees(yaw):.0f}°')
        if not a.dry:
            send_home(a.ns, x, y, yaw)
        return

    if a.what == 'trip':
        if len(a.names) != 2:
            sys.exit('trip 은 출발 · 목적지 두 개 (예: trip C1 1-1)')
        cmds = plan_trip(g, *a.names)
    elif a.what == 'move':
        if not a.names:
            sys.exit('move 노드…')
        cmds = [make_cmd(g, MOVE, a.names)]
    elif a.what == 'in':
        if len(a.names) < 2:
            sys.exit('in 접근노드… 칸 (예: in W1 1-1)')
        cmds = [make_cmd(g, DOCK_IN, a.names, slot=a.names[-1])]
    elif a.what == 'out':
        if len(a.names) != 1 or a.names[0] not in g.slots:
            sys.exit('out 칸 (예: out C1)')
        s = a.names[0]
        cmds = [make_cmd(g, DOCK_OUT, [g.approach(s)], [s, g.approach(s)], slot=s)]
    else:
        cmds = [dict(type=STOP, nodes=[], x=[], y=[], yaw=[], slot_id='')]

    for i, c in enumerate(cmds, 1):
        print(f'  {i}. {describe(c)}')
    if a.dry:
        return
    run_ros(a, rid, cmds)


def send_home(ns, x, y, yaw):
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    rclpy.init()
    node = rclpy.create_node('fm_sim_home')
    pub = node.create_publisher(PoseWithCovarianceStamped, f'/{ns}/initialpose', 10)
    m = PoseWithCovarianceStamped()
    m.header.frame_id = 'map'
    m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
    m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    for i in (0, 7, 35):
        m.pose.covariance[i] = 0.01
    # 12-15 mate2: 1.5초 안에 AMCL 과 연결이 안 돼 '보냄' 인데 AMCL 은 못 받음 (Please set the initial pose 계속)
    #   → AMCL 구독이 붙을 때까지 최대 10초 기다린 뒤 0.5초 간격 3번
    t0 = time.time()
    while pub.get_subscription_count() == 0 and time.time() - t0 < 10.0:
        rclpy.spin_once(node, timeout_sec=0.2)
    if pub.get_subscription_count() == 0:
        print(f'/{ns}/initialpose 를 받는 노드(AMCL)가 10초 동안 안 보임 — Nav2 가 떠 있는지, 도메인이 같은지 확인')
    for _ in range(3):
        m.header.stamp = node.get_clock().now().to_msg()
        pub.publish(m)
        rclpy.spin_once(node, timeout_sec=0.5)
    print(f'보냄 (AMCL 연결 {pub.get_subscription_count()}개, {time.time() - t0:.1f}s). '
          'RViz 에서 라이다 점이 벽에 겹치는지 보세요 (어긋나면 pose_set.py --ns ... --nudge)')
    node.destroy_node()
    rclpy.shutdown()


def run_ros(a, rid, cmds):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from farmmate_msgs.msg import MoveCommand, MoveStatus
    rclpy.init()
    node = rclpy.create_node('fm_sim')
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
    pub = node.create_publisher(MoveCommand, f'/{a.ns}/move_cmd', qos)
    got = []
    node.create_subscription(MoveStatus, f'/{a.ns}/move_status', got.append, qos)
    t0 = time.time()
    while pub.get_subscription_count() == 0:
        rclpy.spin_once(node, timeout_sec=0.2)
        if time.time() - t0 > 5.0:
            print(f'/{a.ns}/move_cmd 를 받는 노드가 없음 — move_node(launch) 가 떠 있나요?')
            break
    no = int(time.time()) % 1000000 * 10          # 앞 시험과 번호가 겹치지 않게
    try:
        for i, c in enumerate(cmds, 1):
            if a.step:
                input(f'\n[{i}/{len(cmds)}] {describe(c)}  — Enter 로 보냄 (Ctrl+C 그만)')
            for attempt in range(a.retry + 1):
                no += 1
                m = MoveCommand()
                m.robot_id, m.cmd_no, m.type = rid, no, c['type']
                m.nodes, m.slot_id = c['nodes'], c['slot_id']
                m.x, m.y, m.yaw = [float(v) for v in c['x']], [float(v) for v in c['y']], [float(v) for v in c['yaw']]
                m.stamp = node.get_clock().now().to_msg()
                got.clear()
                pub.publish(m)
                print(f'\n→ #{no} {describe(c)}')
                if c['type'] == STOP:
                    return
                res = wait(node, rclpy, got, no, c['type'], a.timeout)
                if res == 'ok':
                    break
                if attempt < a.retry:
                    print('  2초 뒤 다시 보냄 (FM 처럼)')
                    time.sleep(2.0)
            else:
                print(f'\n멈춤: {i}번째 명령 실패. 기록: ~/mission_log/move_events.csv')
                return
        print('\n끝: 모든 명령 성공')
    except KeyboardInterrupt:
        m = MoveCommand()
        m.robot_id, m.cmd_no, m.type = rid, no + 1, STOP
        pub.publish(m)
        print('\nCtrl+C → STOP 보냄')
        rclpy.spin_once(node, timeout_sec=0.3)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def wait(node, rclpy, got, no, typ, timeout):
    """반환: 'ok' / 'fail' / 'timeout'"""
    t0 = time.time()
    seen = 0
    while time.time() - t0 < timeout:
        rclpy.spin_once(node, timeout_sec=0.1)
        while seen < len(got):
            s = got[seen]
            seen += 1
            if s.cmd_no != no:
                continue
            st = STATE_NAME.get(s.state, s.state)
            print(f'  ← {time.time() - t0:5.1f}s {st} {s.node} {s.message}')
            if st == 'FAILED':
                return 'fail'
            if (typ == MOVE and st == 'ARRIVED') or (typ != MOVE and st == 'DONE'):
                return 'ok'
    print(f'  {timeout:.0f}s 안에 끝 보고 없음')
    return 'timeout'


if __name__ == '__main__':
    main()
