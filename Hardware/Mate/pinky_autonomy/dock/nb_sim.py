"""옆 칸 로봇 상자 시험 (12-15). run_11_lanescan (mate2 1-3, 1-2 에 mate1) 을 벽으로, mate1 실제 몸(상자)은 스캔에 안 보이게
   '실제 충돌 판정용'으로만 더함. dock.py step() 그대로."""
import math, sys, os, types, time, tempfile, csv
import numpy as np
sys.argv_save = sys.argv; sys.argv = sys.argv[:1]
import lane_sim as LS           # 가짜 ROS + dock 불러오기
D, lp = LS.D, LS.lp
import yaml
BAYS = {k: (float(v['entry'][0]), float(v['entry'][1]), float(v['open_yaw']))
        for k, v in yaml.safe_load(open('bays_mate2.yaml'))['bays'].items()}

def raw_to_body(P, yaw_bias=2.9, lat_bias=-0.7):
    a = -math.radians(yaw_bias); c, s = math.cos(a), math.sin(a)
    return np.c_[c * P[:, 0] - s * P[:, 1], s * P[:, 0] + c * P[:, 1] - lat_bias / 100.0]

def box(e, n_out, half=0.056, t_in=-0.10, t_out=0.118):
    """칸 입구 e, 열린 방향 n_out 인 칸에 선 로봇 몸 테두리 (raw 라이다 좌표)"""
    u = np.array([-n_out[1], n_out[0]])
    pts = []
    for t in np.linspace(t_in, t_out, 40):
        for s_ in (-half, half): pts.append(e + t * n_out + s_ * u)
    for s_ in np.linspace(-half, half, 25):
        for t in (t_in, t_out): pts.append(e + t * n_out + s_ * u)
    return np.array(pts)

def run(scan_csv, E, n, truth_extra, extra_argv=(), label='', bay='1-3', start_xy=(0.0, 0.0), th0=0.0):
    W = LS.load(scan_csv)                                    # 보이는 벽 (몸 좌표)
    T = np.vstack([W, raw_to_body(truth_extra)]) if truth_extra is not None else W   # 실제 (충돌 판정)
    tg, args = D.build_args(['--target', 'bay', '--corridor', '35', '--ns', 'mate2', *extra_argv])
    os.chdir(tempfile.mkdtemp())
    dk = D.Dock(args, tg)
    NB = types.SimpleNamespace(bays=BAYS, bay_id=bay, robot=None, err='', hint=lambda *a, **k: None)
    g = lp.Geo(rot_off=dk.rot_off, front_len=dk.front_len, rear_len=dk.rear_len)
    E = np.array(E); n = np.array(n, float); tvec = np.array([-n[1], n[0]])
    th_bay = math.atan2(n[1], n[0])
    th = th0
    cx, cy = -dk.rot_off * math.cos(th0) + start_xy[0], -dk.rot_off * math.sin(th0) + start_xy[1]
    minclr, states = 9, []
    def sense(now):
        lid = np.array([cx, cy]) + dk.rot_off * np.array([math.cos(th), math.sin(th)])
        c, s = math.cos(th), math.sin(th)
        d_ = W - lid
        bx = c * d_[:, 0] + s * d_[:, 1]; by = -s * d_[:, 0] + c * d_[:, 1]
        by_raw = by + args.lat_bias / 100.0
        ang = np.arctan2(by_raw, bx) + math.radians(args.yaw_bias); rr = np.hypot(bx, by_raw)
        inc = math.radians(0.5); amin = -math.pi
        rng = np.full(720, np.inf); idx = ((ang - amin) / inc).astype(int) % 720
        np.minimum.at(rng, idx, rr)
        dk.scan = (list(rng), amin, inc)
        dvec = E - lid
        d = float(dvec @ n); l = float(dvec @ tvec); y = D.wrap(th_bay - th)
        # 인식 결과 (인식 좌표 = raw + offset): 몸 좌표 → raw (yaw_bias 더하고 lat_bias 되돌림)
        ap_b = np.array([c * dvec[0] + s * dvec[1], -s * dvec[0] + c * dvec[1]])
        yb = math.radians(args.yaw_bias)
        apr = np.array([math.cos(yb) * ap_b[0] - math.sin(yb) * (ap_b[1] + args.lat_bias / 100.0) * -1 * -1,
                        0.0])
        apy = ap_b[1] + args.lat_bias / 100.0
        apr = np.array([math.cos(yb) * ap_b[0] - math.sin(yb) * apy, math.sin(yb) * ap_b[0] + math.cos(yb) * apy])
        yaw_raw = D.wrap(math.atan2(-(-1) * 0, 1))  # 자리
        # 칸 안쪽 방향 (몸 좌표) = 칸 n 을 몸 방향으로: n_b = R(-th) n ; raw = R(yb) n_b ; yaw_err = atan2(into)
        nb_b = np.array([c * n[0] + s * n[1], -s * n[0] + c * n[1]])
        into_raw = np.array([math.cos(yb) * nb_b[0] - math.sin(yb) * nb_b[1], math.sin(yb) * nb_b[0] + math.cos(yb) * nb_b[1]])
        res = types.SimpleNamespace(apex=tuple(apr), corner_src='L', dist=d, lateral=l,
                                    yaw_err=math.atan2(into_raw[1], into_raw[0]))
        dk.res = res
        if dk.bay is not None: dk.nb_update(res)
        dk.est = dk.meas = (d, l, y); dk.t_seen = dk.t_meas = now
        dk.odom = (cx, cy); dk.odom_hist.append((now, cx, cy))
    clock = [1000.0]
    D.time = types.SimpleNamespace(time=lambda: clock[0], perf_counter=time.perf_counter, strftime=time.strftime, sleep=time.sleep)
    now = clock[0]
    sense(now); dk.start(); dk.bay = NB
    for k in range(6000):
        clock[0] += 0.1; now = clock[0]
        sense(now); dk.step(now)
        if not states or states[-1] != dk.state: states.append(dk.state)
        if dk.state in ('DONE', 'FAIL'): break
        lin, ang = dk.cmd
        dt = 0.1
        cx -= lin * dt * math.cos(th); cy -= lin * dt * math.sin(th); th += ang * dt
        clr = lp.fp_clear(T[:, 0], T[:, 1], cx, cy, th, g)
        minclr = min(minclr, clr)
    print(f'{label}: {" → ".join(states)} | {dk.msg} | 실제 최소 여유 {minclr * 100:.1f}cm | 옆 칸 {dict(dk.nb_occ)}')
    return dk, minclr

def En(d, l, ydeg):
    y = math.radians(ydeg); n = np.array([math.cos(y), math.sin(y)]); t = np.array([-n[1], n[0]])
    return tuple(d * n + l * t), tuple(n)

if __name__ == '__main__':
    sc = '/mnt/user-data/uploads/pinky_remote_2/mission_log/bdock_trace/run_11_lanescan.csv'
    E, n = En(0.2002, 0.0223, 89.85)
    m1 = box(np.array([0.124, 0.200]), np.array([0.0, -1.0]))    # mate1 (1-2) 실제 몸, raw 좌표
    print('== 12-15 run 11 (mate2 1-3, 1-2 에 mate1, 위에서 옴)')
    for argv, tag in (((), '새'), (('--nb-out', '0', '--rot-stall-s', '0'), '예전')):
        run(sc, E, n, m1, argv, label=tag)
    print('== 같은 자리, 아래에서 옴 (로봇 반대 방향 = 꼬리가 1-4 쪽)')
    for argv, tag in (((), '새'), (('--nb-out', '0', '--rot-stall-s', '0'), '예전')):
        run(sc, E, n, m1, argv, label=tag, th0=math.pi)
    for k in (-0.04, 0.0, 0.04):
        run(sc, E, n, m1, (), label=f'새, 아래에서 · 통로 따라 {k*100:+.0f}cm', th0=math.pi, start_xy=(k, 0.0))
    print('== 회귀: mate5 12-11 2-2 (옆 로봇 없음), 예전 결과 = 비켜서기 → DONE')
    for f, (d, l, y) in (('run_02_lanescan.csv', (0.1485, -0.0225, -89.75)), ('run_07_lanescan.csv', (0.1388, -0.0223, -90.28))):
        E2, n2 = En(d, l, y)
        p = '/mnt/user-data/uploads/pinky_remote_5/mission_log/bdock_trace/' + f
        for argv, tag in (((), '새'), (('--nb-out', '0', '--rot-stall-s', '0'), '예전')):
            run(p, E2, n2, None, argv, label=f'{f} {tag}', bay='2-2')
