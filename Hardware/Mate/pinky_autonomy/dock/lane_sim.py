"""dock.py 상태기계를 ROS 없이 돌려 보기 (12-11, 비켜서기 LANE 시험용)

실패 스캔(…_failscan.csv)을 벽으로 삼고, 로봇을 그 자리에 둔 채 dock.py 의 step() 을 그대로 돌림.
칸 인식(detect)은 흉내 냄: 칸 입구 가운데 E (처음 몸 좌표) 와 칸 안쪽 방향 n 을 주면 dist·lat·yaw 를 계산해 넣음.
    python3 lane_sim.py bdock_trace/run_03_failscan.csv            # 12-11 2-3: 예전 FAIL / 새 DONE
    python3 lane_sim.py <스캔> --E -0.02 -0.138                      # 칸 입구 가운데 (라이다 몸 좌표 m, x = 바구니 쪽)
"""
import math, sys, types, time, csv, os, tempfile
import numpy as np
# ---- 가짜 ROS 모듈 ----
def mod(name, **kw):
    m = types.ModuleType(name); m.__dict__.update(kw); sys.modules[name] = m; return m
class _Node:
    def __init__(self, *a, **k): pass
    def create_publisher(self, *a, **k): return types.SimpleNamespace(publish=lambda m: None)
    def create_subscription(self, *a, **k): return None
class _Msg:
    def __init__(self, **k): self.__dict__.update(k); self.linear = types.SimpleNamespace(x=0.0); self.angular = types.SimpleNamespace(z=0.0)
mod('rclpy', init=lambda **k: None); mod('rclpy.node', Node=_Node); mod('rclpy.time', Time=object)
mod('tf2_msgs'); mod('tf2_msgs.msg', TFMessage=_Msg); mod('tf2_ros', Buffer=object)
mod('rclpy.qos', QoSProfile=lambda **k: None, ReliabilityPolicy=types.SimpleNamespace(BEST_EFFORT=0, RELIABLE=1),
    DurabilityPolicy=types.SimpleNamespace(), qos_profile_sensor_data=None)
mod('rclpy.signals', SignalHandlerOptions=types.SimpleNamespace(NO=0))
mod('geometry_msgs'); mod('geometry_msgs.msg', Twist=_Msg)
mod('std_msgs'); mod('std_msgs.msg', Bool=_Msg, String=_Msg)
mod('nav_msgs'); mod('nav_msgs.msg', Odometry=_Msg)
mod('sensor_msgs'); mod('sensor_msgs.msg', LaserScan=_Msg)
if 'cv2' not in sys.modules:
    try: import cv2  # noqa
    except Exception: mod('cv2')
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import dock as D
import lane_plan as lp

def load(p, yaw_bias=2.9, lat_bias=-0.7):
    rows = list(csv.reader(open(p)))[1:]
    a = np.radians([float(r[1]) for r in rows]); r = np.array([float(r[2]) for r in rows])
    ok = np.isfinite(r) & (r > 0.05)
    a = a[ok] - math.radians(yaw_bias); r = r[ok]
    return np.c_[r * np.cos(a), r * np.sin(a) - lat_bias / 100.0]

def run(scan_csv, extra_argv=(), E=(-0.02, -0.138), shift_world=(0.0, 0.0), label='', mirror=(1, 1), quiet=False, then_out=False):
    mir = np.array(mirror, dtype=float)
    W = load(scan_csv) * mir + np.array(shift_world)          # 벽 점 (처음 몸 좌표). shift_world 로 칸을 옮겨 여러 경우
    tg, args = D.build_args(['--target', 'bay', '--corridor', '35', '--ns', 'mate4', *extra_argv])
    os.chdir(tempfile.mkdtemp())
    dk = D.Dock(args, tg)
    g = lp.Geo(rot_off=dk.rot_off, front_len=dk.front_len, rear_len=dk.rear_len)
    E = np.array(E) * mir + np.array(shift_world)
    n = np.array([0.0, -1.0 * mir[1]]); tvec = np.array([-n[1], n[0]])
    th_bay = math.atan2(n[1], n[0])
    cx, cy, th = -dk.rot_off, 0.0, 0.0
    now = 1000.0
    minclr, states, trace = 9, [], []
    def sense():
        lid = np.array([cx, cy]) + dk.rot_off * np.array([math.cos(th), math.sin(th)])
        # 스캔: 벽 점을 지금 라이다 좌표로 → 원래 라이다 각도(yaw_bias 더함, lat_bias 되돌림)로 0.5° 칸
        c, s = math.cos(th), math.sin(th)
        d_ = W - lid
        bx = c * d_[:, 0] + s * d_[:, 1]; by = -s * d_[:, 0] + c * d_[:, 1]
        by_raw = by + args.lat_bias / 100.0
        ang = np.arctan2(by_raw, bx) + math.radians(args.yaw_bias); rr = np.hypot(bx, by_raw)
        inc = math.radians(0.5); amin = -math.pi
        rng = np.full(720, np.inf)
        idx = ((ang - amin) / inc).astype(int) % 720
        np.minimum.at(rng, idx, rr)
        dk.scan = (list(rng), amin, inc)
        dvec = E - lid
        d = float(dvec @ n); l = float(dvec @ tvec); y = D.wrap(th_bay - th)
        ap_ = (c * dvec[0] + s * dvec[1], -s * dvec[0] + c * dvec[1])
        dk.res = types.SimpleNamespace(apex=ap_, corner_src='L', dist=d, lateral=l, yaw_err=y)
        dk.est = dk.meas = (d, l, y); dk.t_seen = dk.t_meas = now
        dk.odom = (cx, cy); dk.odom_hist.append((now, cx, cy))
    sense(); dk.t_seen = time.time()
    dk.start()
    res_in = None
    for k in range(6000):
        now = time.time()
        sense()
        dk.step(now)
        if not states or states[-1] != dk.state:
            states.append(dk.state)
        if dk.state in ('DONE', 'FAIL'):
            if then_out and res_in is None and dk.state == 'DONE':
                # 이어서 칸에서 나오기 (12-11)
                res_in = (dk.msg, list(states))
                states.append('|나오기|')
                dk.out_req, dk.out_prefer = True, None
                sense(); dk.start()
                continue
            break
        lin, ang = dk.cmd
        dt = 0.1
        cx -= lin * dt * math.cos(th); cy -= lin * dt * math.sin(th); th += ang * dt
        clr = lp.fp_clear(W[:, 0], W[:, 1], cx, cy, th, g)
        minclr = min(minclr, clr)
        trace.append((dk.state, cx, cy, math.degrees(th), clr))
        time.sleep(0.0)
    print(f'{label}: {" → ".join(states)} | {dk.msg} | 최소 여유 {minclr * 100:.1f}cm | 끝 몸 ({cx*100:+.1f},{cy*100:+.1f})cm {math.degrees(th):+.0f}°')
    return dk, trace

def show(trace, every=5):
    last = None
    for i, (st, x, y, t, c) in enumerate(trace):
        if st != last or i % every == 0:
            print(f'   {i:4d} {st:8s} ({x*100:+6.1f},{y*100:+6.1f}) {t:+6.1f}° 여유 {c*100:5.1f}')
        last = st


if __name__ == '__main__':
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument('scan')
    ap.add_argument('--E', type=float, nargs=2, default=(-0.02, -0.138))
    a = ap.parse_args()
    scan = os.path.abspath(a.scan)
    for argv, tag in (((), '새 (비켜서기 켬)'), (('--lane-max', '0'), '예전 (--lane-max 0)')):
        _, tr = run(scan, argv, E=tuple(a.E), label=tag)
