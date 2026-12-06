"""Failure vs incidence along one flat surface seen in a raw SDK cycle (line fit on valid samples). Read-only.

python -B incidence.py CYCLE_DIR AZ_LO AZ_HI FIT_LO FIT_HI   (robot azimuth degrees, 2-degree bins)
"""
from pathlib import Path
import sys, json
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
from raw_compare import read_bin, theta, robot_az, settled
cyc, lo, hi = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
fit_lo, fit_hi = float(sys.argv[4]), float(sys.argv[5])
out = {}
for mode in ("DenseBoost", "Standard"):
    revs = settled(read_bin(f"{cyc}/sdk-{mode}.bin"))[0]
    nd = np.concatenate([n for _, _, n in revs])
    az = robot_az(theta(nd)); d = nd["d"] / 4000.0
    ok = d > 0
    # line fit on valid samples in the fit window
    m = ok & (az >= fit_lo) & (az <= fit_hi)
    x, y = d[m] * np.cos(np.radians(az[m])), d[m] * np.sin(np.radians(az[m]))
    c = np.c_[x, y].mean(0); _, _, vt = np.linalg.svd(np.c_[x, y] - c); n = vt[-1]
    dist = abs(c @ n)
    n = n if c @ n > 0 else -n
    rows = []
    for a in np.arange(lo, hi, 2.0):
        s = (az >= a) & (az < a + 2)
        ray = np.array([np.cos(np.radians(a + 1)), np.sin(np.radians(a + 1))])
        cosi = ray @ n
        inc = np.degrees(np.arccos(np.clip(cosi, -1, 1))) if cosi > 0 else None
        exp_r = dist / cosi if cosi > 0 else None
        vv = d[s & ok]
        on = np.abs(vv - exp_r) < 0.05 if exp_r else np.zeros(len(vv), bool)
        rows.append(dict(az=a + 1, incidence=None if inc is None else round(float(inc), 1), expected_m=None if exp_r is None else round(float(exp_r), 3),
                         samples=int(s.sum()), dist0=round(float((~ok[s]).mean()), 3), on_wall=round(float(on.sum() / max(s.sum(), 1)), 3)))
    out[mode] = dict(wall_distance_m=round(float(dist), 3), normal_deg=round(float(np.degrees(np.arctan2(n[1], n[0]))), 1),
                     fit_rms_mm=round(float(np.sqrt(np.mean(((np.c_[x, y] - c) @ n) ** 2))) * 1000, 1), rows=rows)
print(json.dumps(out))
