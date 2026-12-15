"""Rotation between two cycles from the SDK range profile and whether the failure band follows the
environment or the sensor. Read-only.  python -B rot_compare.py CYCLE_A CYCLE_B
"""
from pathlib import Path
import sys, json
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
from raw_compare import read_bin, theta, robot_az, settled
def prof(cyc, mode="DenseBoost"):
    nd = np.concatenate([n for _, _, n in settled(read_bin(f"{cyc}/sdk-{mode}.bin"))[0]])
    b = np.clip(np.floor(robot_az(theta(nd)) + 180).astype(int), 0, 359); d = nd["d"] / 4000.0
    rng = np.array([np.median(d[(b == k) & (d > 0)]) if ((b == k) & (d > 0)).any() else np.nan for k in range(360)])
    fail = np.array([(d[b == k] == 0).mean() for k in range(360)])
    return rng, fail
(ra, fa), (rb, fb) = prof(sys.argv[1]), prof(sys.argv[2])
best = []
for s in range(360):
    x, y = ra, np.roll(rb, -s); m = np.isfinite(x) & np.isfinite(y)
    best.append(np.corrcoef(np.log(x[m]), np.log(y[m]))[0, 1])
s = int(np.argmax(best))
fb_env = np.roll(fb, -s)
out = dict(rotation_deg=s if s <= 180 else s - 360, range_corr=round(best[s], 3),
           fail_corr_environment_frame=round(float(np.corrcoef(fa, fb_env)[0, 1]), 3),
           fail_corr_sensor_frame=round(float(np.corrcoef(fa, fb)[0, 1]), 3))
w = np.arange(360) - 179.5
top = np.argsort(-fa)[:8]
out["a_worst_bins"] = [(float(w[k]), round(float(fa[k]), 2), round(float(fb_env[k]), 2)) for k in sorted(top)]
print(json.dumps(out))
