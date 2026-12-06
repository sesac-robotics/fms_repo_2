"""Offline comparison of corridor half-width candidates on the same recorded scans (comparison only: the
deployed corridor_half_width_m stays 0.20 m and nothing here feeds a controller).

For each candidate half-width w the forward obstacle distance is the nearest return with x > 0, |y| <= w, and
two coverage rules gate it with the unchanged stop/resume hysteresis (1.0 / 1.1 m):
  A_w  deployed 6-degree rule (independent of w) with the w obstacle distance
  E_w  occlusion-aware path rule on the rectangle 0..1.1 m x +-w (thresholds 0.10 m / body 0.03 m unchanged)
The physical reference is the body sweep |y| <= --sweep-half-m (model 0.055 m wheel half-width + 0.01 m
padding until the body is measured). A stop is attributed to the sweep when a return lies in it within the
stop distance, otherwise to the margin band (sweep < |y| <= w) or to coverage.

Synthetic objects (returning or dark) are placed at lateral centres and distances on recorded scans whose
corridor (w = 0.20) is clear to --clear-m; an object collides when its lateral extent overlaps the sweep.
Aisles are two grazing walls (no return above 68 deg incidence, measured limit) at +-h.

python -B corridor_compare.py OUT.json LABEL=RAW_DIR [...] [--cycles DIR ...] [--synthetic-every 300]
"""
import argparse, json, sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from coverage_shadow import SAFETY, box, grazing_wall, load, make   # noqa: E402
from coverage_compare import runs, sdk_rows                         # noqa: E402
from person_following.sensor_fusion.path_safety import path_geometry, path_occlusion_observation   # noqa: E402

WIDTHS = (0.100, 0.115, 0.125, 0.150, 0.175, 0.200)
STOP, RESUME = SAFETY["forward_stop_distance_m"], SAFETY["forward_resume_distance_m"]
BODY = 0.055


def returns_xy(scan):
    base = scan.base_from_scan
    a = scan.angle_min + np.arange(len(scan.ranges))*scan.angle_increment
    rays = np.column_stack((np.cos(a), np.sin(a), np.zeros(len(a)))) @ base[:3, :3].T
    r = np.asarray(scan.ranges, dtype=float)
    good = np.isfinite(r) & (r >= scan.range_min) & (r <= scan.range_max)
    p = rays[good]*r[good, None] + base[:3, 3]
    return p[:, 0], p[:, 1]


def evaluate(scan, sweep):
    if scan.base_from_scan is None:
        return None
    _, old, _, (_, _, _, _, supply, _) = path_geometry(scan, SAFETY)
    x, y = returns_xy(scan)
    ahead = x > 0
    out = dict(old=bool(old), sweep_hit=bool(np.any(ahead & (x <= STOP) & (np.abs(y) <= sweep))), w={})
    for w in WIDTHS:
        inside = ahead & (np.abs(y) <= w)
        front = float(x[inside].min()) if inside.any() else None
        o = path_occlusion_observation(scan, w, RESUME, body_half_width_m=min(BODY, w))
        out["w"][w] = dict(front=front, path=bool(supply and o["max_unobserved_m"] <= 0.10
                                                   and o["body_max_unobserved_m"] <= 0.03))
    return out


def sequence(evals, w, rule):
    blocked, out = True, []
    for e in evals:
        if e is None:
            blocked = True; out.append(False); continue
        d = e["w"][w]
        cov = e["old"] if rule == "A" else d["path"]
        if not cov or (d["front"] is not None and d["front"] <= STOP):
            blocked = True
        elif d["front"] is None or d["front"] >= RESUME:
            blocked = False
        out.append(not blocked)
    return np.array(out)


def summarize(evals, stamps):
    ok = [e for e in evals if e is not None]
    res = dict(scans=len(evals), tf_scans=len(ok), seconds=round((stamps[-1] - stamps[0])/1e9, 1),
               sweep_obstacle=round(float(np.mean([e["sweep_hit"] for e in ok])), 4), widths={})
    for w in WIDTHS:
        stop = np.array([e["w"][w]["front"] is not None and e["w"][w]["front"] <= STOP for e in ok])
        sweep = np.array([e["sweep_hit"] for e in ok])
        r = dict(obstacle_stop=round(float(stop.mean()), 4), margin_only_stop=round(float((stop & ~sweep).mean()), 4),
                 path_pass=round(float(np.mean([e["w"][w]["path"] for e in ok])), 4))
        for rule in ("A", "E"):
            f = sequence(evals, w, rule)
            r[rule] = dict(follow=round(float(f.mean()), 4), longest_follow_s=runs(f, stamps),
                           transitions=int(np.sum(f[1:] != f[:-1])))
        res["widths"][str(w)] = r
    return res


def synthetic(row):
    out = {}
    for kind in ("visible", "dark"):
        for width in (0.03, 0.08):
            for yc in (0.0, 0.04, 0.08, 0.10, 0.12, 0.15, 0.18, 0.22, 0.28):
                for x in (0.6, 0.9):
                    out[(kind, width, yc, x)] = box(row, x, x + 0.05, yc - width/2, yc + width/2, kind == "dark")
    for h in (0.11, 0.125, 0.15, 0.20, 0.25, 0.33, 0.365):
        out[("aisle", 2*h, h, None)] = grazing_wall(row, -h, -0.5, 3.0, ranges=grazing_wall(row, h, -0.5, 3.0))
    return out


def main():
    p = argparse.ArgumentParser()
    p.add_argument("out"); p.add_argument("sets", nargs="*")
    p.add_argument("--cycles", nargs="*", default=[])
    p.add_argument("--synthetic-every", type=int, default=300)
    p.add_argument("--clear-m", type=float, default=1.6)
    p.add_argument("--sweep-half-m", type=float, default=BODY + 0.01)
    p.add_argument("--every", type=int, default=1, help="use every n-th recorded scan (same for all widths)")
    a = p.parse_args()
    groups = [(s.split("=", 1)[0], load([s.split("=", 1)[1]])) for s in a.sets]
    groups += [(Path(c).name + ":ros", load([str(Path(c) / "ros")])) for c in a.cycles]
    groups += [(Path(c).name + ":sdk", sdk_rows(c)) for c in a.cycles]
    report = dict(settings=dict(widths=WIDTHS, stop_m=STOP, resume_m=RESUME, sweep_half_m=a.sweep_half_m,
                                every=a.every, thresholds="0.10 m / body 0.03 m"), sets={})
    table = {}
    for label, rows in groups:
        rows = rows[::a.every]
        evals = [evaluate(make(r), a.sweep_half_m) for r in rows]
        stamps = np.array([r["stamp_ns"] for r in rows])
        report["sets"][label] = summarize(evals, stamps)
        bases = [r for r, e in zip(rows, evals) if e is not None and
                 (e["w"][0.2]["front"] is None or e["w"][0.2]["front"] >= a.clear_m)][::max(1, a.synthetic_every // a.every)]
        report["sets"][label]["synthetic_bases"] = len(bases)
        for r in bases:
            for (kind, width, yc, x), ranges in synthetic(r).items():
                e = evaluate(make(r, ranges), a.sweep_half_m)
                if e is None:
                    continue
                if kind == "aisle":
                    truth = "collide" if yc - 0.0 <= a.sweep_half_m else "aisle"
                else:
                    truth = "collide" if abs(yc) - width/2 <= a.sweep_half_m else "clear"
                key = f"{kind}|{width}|{yc}|{x}"
                t = table.setdefault(key, dict(kind=kind, width=width, y=yc, x=x, truth=truth, cases=0,
                                               **{f"{rule}{w}": 0 for w in WIDTHS for rule in ("A", "E")}))
                t["cases"] += 1
                for w in WIDTHS:
                    d = e["w"][w]
                    release = d["front"] is None or d["front"] > STOP
                    t[f"A{w}"] += bool(release and e["old"])
                    t[f"E{w}"] += bool(release and d["path"])
        print(label, len(rows), "scans", flush=True)
    report["synthetic_release_counts"] = table
    Path(a.out).write_text(json.dumps(report, indent=1))


if __name__ == "__main__":
    main()
