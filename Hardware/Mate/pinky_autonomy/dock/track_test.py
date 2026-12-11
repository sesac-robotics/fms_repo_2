"""dock.py 추적 지키기 시험: _on_scan 에 가짜 인식 결과를 넣어 '튐' 프레임을 버리는지"""
import types, math, os, tempfile, time
import lane_sim as S  # noqa: F401  (가짜 rclpy 준비)
import dock as D
tg, args = D.build_args(['--target', 'bay', '--corridor', '35'])
os.chdir(tempfile.mkdtemp())
dk = D.Dock(args, tg)
seq = []
def fake_detect(rng, amin, inc, vp, prev_apex=None, search='rear', **kw):
    a = seq.pop(0)
    if a is None:
        return None, []
    return types.SimpleNamespace(apex=a, dist=abs(a[1]), lateral=a[0], yaw_err=-math.pi/2, corner_src='L'), []
dk.tg = types.SimpleNamespace(**{k: getattr(tg, k) for k in ('track', 'name', 'key', 'prefix', 'final_max', 'gate_fail', 'vp') if hasattr(tg, k)})
dk.tg.detect = fake_detect; dk.tg.track = True; dk.tg.name = tg.name; dk.tg.key = tg.key; dk.tg.final_max = tg.final_max; dk.tg.gate_fail = tg.gate_fail
msg = types.SimpleNamespace(ranges=[1.0] * 720, angle_min=-math.pi, angle_increment=math.radians(0.5), header=types.SimpleNamespace(frame_id='l'))
dk.step = lambda now: None                 # 상태기계는 따로 시험함 — 여기선 인식 받아들이기만
dk.odom = (0.0, 0.0)
# 정지 상태에서 칸 잡기 → 시작
seq.append((0.0, -0.15)); dk._on_scan(msg)
dk.state = 'SLIDE'; dk.track = dk.res.apex; dk.run_info = None
ok = []
for a, expect in [((0.005, -0.15), True), ((0.01, -0.15), True), ((0.155, -0.10), False), ((0.15, -0.10), False),
                  ((0.02, -0.15), True), ((0.145, -0.15), False), (None, False), ((0.025, -0.15), True)]:
    seq.append(a)
    before = dk.est
    dk.cmd = (0.0, 0.0)
    dk._on_scan(msg)
    took = dk.est is not before and a is not None and abs(dk.res.apex[0] - a[0]) < 1e-9
    ok.append(took == expect)
    print(f'인식 {a} → {"받음" if took else "버림"} (기대 {"받음" if expect else "버림"})  track {tuple(round(v,3) for v in dk.track) if dk.track else None}')
print('버린 수', dk.n_rej, '→', '모두 맞음' if all(ok) else '틀림')
# 지도 칸 위치 검사
dk.bay = types.SimpleNamespace(hint=lambda f, o: (0.0, -0.15, 0.0, 1.0), robot=(0, 0, 0), bay_id='2-2')
dk.track = (0.05, -0.15)
for a, expect in [((0.055, -0.15), True), ((0.10, -0.15), False)]:
    dk.track = (a[0] - 0.005, a[1])
    seq.append(a); before = dk.est; dk._on_scan(msg)
    took = dk.est is not before and abs(dk.res.apex[0] - a[0]) < 1e-9
    print(f'지도 칸에서 {a[0]*100:.1f}cm → {"받음" if took else "버림"} (기대 {"받음" if expect else "버림"})')
print(dk.n_rej)
