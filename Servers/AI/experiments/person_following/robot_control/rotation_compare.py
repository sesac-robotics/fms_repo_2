"""Offline cause analysis of the Shadow R rotation candidate on recorded raw scans (analysis only: nothing here
feeds a controller and no safety value changes).

Per scan, the existing rotation rule (controller.receive_scan) is split into its four conditions:
  gap       largest 360-degree gap between good beams <= max_forward_gap_deg (6)
  range     range_max >= radius + LiDAR offset
  below_min no finite return below range_min
  clear     nearest return (base_link origin) > radius
and the largest gap is located (base azimuth, size, whether its edge beams are near). The Shadow RO candidate
(swept circles observed, widest unobserved arc <= 0.03 m) replaces only the gap condition and is evaluated next
to it. With a robot log joined by local_scan_stamp_ns, every lateral-target sample (|bearing| > deadband) is
classified by what stops a turn:
  forward_gate  the E controller stopped before the rotation branch (coverage, obstacle, hysteresis, upstream)
  rotation      E reached the rotation branch (rotation_disabled / hold): R turns only if the scan is clear
Samples whose scan has any return within --near-m of base_link (objects placed next to the parked robot, such
as the charging setup of 2026-12-05/06) are also counted separately so they can be excluded from evaluation.

python -B rotation_compare.py OUT.json LABEL=RAW_DIR[,LOG.jsonl] [...] [--radii 0.10 0.12 0.15]
"""
import argparse, json, sys
from collections import Counter
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from coverage_shadow import SAFETY, load, make   # noqa: E402
from person_following.sensor_fusion.path_safety import path_geometry, rotation_observation   # noqa: E402
from person_following.robot_control.controller import PATH_CANDIDATE   # noqa: E402

GAP = SAFETY["max_forward_gap_deg"]
DEADBAND = SAFETY["bearing_deadband_deg"]
ROTATION_BRANCH = ("rotation_disabled", "hold")


def conditions(scan, radii):
    if scan.base_from_scan is None:
        return None
    _, _, _, (az, good, ranges, clearance, _, _) = path_geometry(scan, SAFETY)
    out = dict(below_min=bool(np.any(np.isfinite(ranges) & (ranges < scan.range_min))))
    if not good.any():
        return dict(out, gap=360., gap_at=None, nearest=None, nearest_at=None, range={str(r): False for r in radii},
                    arc={str(r): 2 * np.pi * r for r in radii})
    order = np.argsort(az[good])
    b = az[good][order]
    d = np.diff(np.r_[b, b[0] + 360])
    k = int(d.argmax())
    rng = ranges[good][order]
    offset = float(np.linalg.norm(scan.base_from_scan[:2, 3]))
    i = int(np.argmin(clearance))                       # clearance is per good return, base_link origin
    return dict(out, gap=float(d[k]), gap_at=float(((b[k] + d[k] / 2 + 180) % 360) - 180),
                gap_edges_m=[float(rng[k]), float(rng[(k + 1) % len(rng)])],
                nearest=float(clearance[i]), nearest_at=float(az[good][i]),   # beam azimuth of that return
                range={str(r): bool(scan.range_max >= r + offset) for r in radii},
                arc={str(r): rotation_observation(scan, r)["max_unobserved_arc_m"] for r in radii})


def observed(c, r, rule):
    """angular: the existing 360-degree 6-degree gap rule; occlusion: the swept circles (beam observation up to
    each return) leave at most the body-band limit unobserved, as the Shadow RO candidate."""
    if rule == "occlusion":
        return c["arc"][str(r)] <= PATH_CANDIDATE["body_max_unobserved_m"]
    return c["gap"] <= GAP


def clear(c, r, rule="angular"):
    observed_ = c and observed(c, r, rule)
    return bool(observed_ and c["range"][str(r)] and not c["below_min"]
                and c["nearest"] is not None and c["nearest"] > r)


def first_failure(c, r, rule="angular"):
    if c is None:
        return "no_transform"
    for name, bad in (("unobserved" if rule == "occlusion" else "gap", not observed(c, r, rule)),
                      ("range", not c["range"][str(r)]), ("below_min", c["below_min"]),
                      ("near", c["nearest"] is None or c["nearest"] <= r)):
        if bad:
            return name
    return None


def bins(values, edges):
    h, _ = np.histogram([v for v in values if v is not None], edges)
    return {f"{edges[i]:g}..{edges[i + 1]:g}": int(n) for i, n in enumerate(h)}


def scan_summary(cs, radii):
    ok = [c for c in cs if c is not None]
    gaps = np.array([c["gap"] for c in ok])
    res = dict(scans=len(cs), tf_scans=len(ok),
               gap_pass=round(float(np.mean(gaps <= GAP)), 4),
               gap_p50_p95=[round(float(np.percentile(gaps, q)), 1) for q in (50, 95)],
               below_min=round(float(np.mean([c["below_min"] for c in ok])), 4),
               nearest_p05_p50=[round(float(np.percentile([c["nearest"] for c in ok if c["nearest"]], q)), 3)
                                for q in (5, 50)],
               gap_location_deg=bins([c["gap_at"] for c in ok if c["gap"] > GAP], np.arange(-180, 181, 30)),
               gap_size_deg=bins([c["gap"] for c in ok if c["gap"] > GAP], [6, 8, 10, 15, 20, 30, 60, 360]),
               nearest_location_deg=bins([c["nearest_at"] for c in ok], np.arange(-180, 181, 30)),
               radius={})
    for r in radii:
        arc = np.array([c["arc"][str(r)] for c in ok])
        res["radius"][str(r)] = dict(clear=round(float(np.mean([clear(c, r) for c in ok])), 4),
                                     first_failure=dict(Counter(first_failure(c, r) for c in ok)),
                                     near_fail=round(float(np.mean([c["nearest"] is None or c["nearest"] <= r
                                                                    for c in ok])), 4),
                                     unobserved_arc_m_p50_p95=[round(float(np.percentile(arc, q)), 4) for q in (50, 95)],
                                     clear_occlusion=round(float(np.mean([clear(c, r, "occlusion") for c in ok])), 4),
                                     first_failure_occlusion=dict(Counter(first_failure(c, r, "occlusion") for c in ok)))
    return res


def log_summary(log, by_stamp, radii, near_m):
    lateral, reasons = [], Counter()
    for line in open(log):
        rec = json.loads(line)
        sh, b = rec.get("shadow"), rec.get("bearing_deg")
        if not sh or b is None or rec.get("target_state") != "TRACKING" or abs(b) <= DEADBAND:
            continue
        e = sh["candidates"]["E"][0]
        c = by_stamp.get(rec.get("local_scan_stamp_ns"))
        lateral.append((abs(b), e, c, "R" in sh["candidates"] and sh["candidates"]["R"][0]))
        reasons[e] += 1
    out = dict(lateral_samples=len(lateral), scan_joined=sum(c is not None for _, _, c, _ in lateral),
               e_reasons=dict(reasons.most_common()))
    for lo, hi in ((DEADBAND, 10.), (10., 90.)):
        part = [x for x in lateral if lo < x[0] <= hi]
        branch = [x for x in part if x[1] in ROTATION_BRANCH]
        row = dict(samples=len(part), forward_gate=dict(Counter(x[1] for x in part if x[1] not in ROTATION_BRANCH)),
                   rotation_branch=len(branch), radius={})
        for r in radii:
            joined = [x for x in branch if x[2] is not None]
            clean = [x for x in joined if x[2]["nearest"] is None or x[2]["nearest"] > near_m]
            row["radius"][str(r)] = dict(joined=len(joined), joined_clean=len(clean), **{
                f"{rule}_would_turn_clean": sum(clear(x[2], r, rule) for x in clean) for rule in ("angular", "occlusion")}, **{
                f"{rule}_would_turn": sum(clear(x[2], r, rule) for x in joined) for rule in ("angular", "occlusion")},
                **{f"{rule}_blocked_by": dict(Counter(first_failure(x[2], r, rule) for x in joined
                                                      if not clear(x[2], r, rule))) for rule in ("angular", "occlusion")})
        out[f"bearing_{lo:g}_{hi:g}"] = row
    live_r = Counter(x[3] for x in lateral if x[3] is not False)
    if live_r:
        out["logged_R_reasons"] = dict(live_r.most_common())
    return out


def main():
    p = argparse.ArgumentParser()
    p.add_argument("out"); p.add_argument("sets", nargs="+")
    p.add_argument("--radii", nargs="*", type=float, default=[0.10, 0.12, 0.15])
    p.add_argument("--every", type=int, default=1)
    p.add_argument("--near-m", type=float, default=0.15, help="returns this close mark a cluttered parked scene")
    a = p.parse_args()
    report = dict(settings=dict(gap_deg=GAP, deadband_deg=DEADBAND, radii=a.radii, every=a.every), sets={})
    for spec in a.sets:
        label, paths = spec.split("=", 1)
        raw, *log = paths.split(",")
        rows = load([raw])
        cs = {r["stamp_ns"]: conditions(make(r), a.radii) for r in rows}
        res = scan_summary([cs[r["stamp_ns"]] for r in rows[::a.every]], a.radii)
        sub = [cs[r["stamp_ns"]] for r in rows[::a.every]]
        res["clean"] = scan_summary([c for c in sub if c is None or c["nearest"] is None or c["nearest"] > a.near_m],
                                    a.radii) if any(c and c["nearest"] and c["nearest"] <= a.near_m for c in sub) else "same"
        if log:
            res["log"] = log_summary(log[0], cs, a.radii, a.near_m)
        report["sets"][label] = res
        print(label, len(rows), "scans", flush=True)
    Path(a.out).write_text(json.dumps(report, indent=1))


if __name__ == "__main__":
    main()
