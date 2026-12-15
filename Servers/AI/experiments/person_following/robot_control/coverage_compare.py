"""Offline comparison of four LiDAR coverage rules on the same scans. Nothing here feeds a controller.

  A   deployed 6-degree rule (path_geometry coverage)
  B0  path-aware rule over the whole path rectangle (coverage_shadow new_body)
  B   path-aware rule cut at the nearest return in the corridor, as the shadow controllers C/E evaluate it
  C   occlusion-aware path rule candidate: each beam's own shadow behind a return inside the rectangle is
      excluded, unknown space anywhere in the rectangle still counts (path_occlusion_observation)
All use the unchanged thresholds (0.10 m, body 0.03 m) and the unchanged obstacle stop: blocked when coverage
fails or the nearest corridor return is <= 1.0 m, released only at >= 1.1 m (controller hysteresis).
FOLLOW below means "LiDAR does not block forward motion"; vision, odometry and the operator are not modelled.

Recorded sets: LABEL=RAW_DIR (scans-NNN.npz). SDK cycles (lidar_audit): --cycles DIR..., whose DenseBoost
capture is converted exactly as sllidar_ros2 does (raw_compare.emulate) with the cycle's recorded TF. Synthetic
cases: coverage_shadow.synthetic on every --synthetic-every-th scan whose corridor is clear (nearest corridor
return >= --clear-m, so an inserted object is not hidden behind a real one), ground truth from hazard().

python -B coverage_compare.py OUT.json LABEL=RAW_DIR [...] [--cycles CYCLE_DIR ...] [--synthetic-every 600]
"""
import argparse, json, sys
from collections import Counter
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "lidar_audit"))
from coverage_shadow import SAFETY, evaluate, hazard, load, make, synthetic   # noqa: E402

RULES = {"A": "old", "B0": "new_body", "B": "clip_body", "C": "occl_body"}
STOP, RESUME = SAFETY["forward_stop_distance_m"], SAFETY["forward_resume_distance_m"]


def sdk_rows(cycle):
    import raw_compare as rc
    ros = rc.load_ros(Path(cycle) / "ros")
    revs = rc.settled(rc.read_bin(Path(cycle) / "sdk-DenseBoost.bin"))[0]
    lim = ros["lim"]
    return [dict(source=Path(cycle).name + ":sdk", stamp_ns=int(wall), angle_min=ros["angle_min"],
                 angle_increment=ros["inc"], range_min=lim["range_min"], range_max=lim["range_max"],
                 scan_time=lim["scan_time"], time_increment=0.0, ranges=rc.emulate(nd)[0], base=ros["base"])
            for wall, _, nd in revs]


def sequence(evals, stamps, rule):
    """Controller hysteresis over a scan sequence. rule None: obstacle stop only (coverage always passes)."""
    blocked, out = True, []
    for e in evals:
        cov = e["tf"] and (True if rule is None else e[RULES[rule]])
        front = e.get("front_m")
        if not cov or (front is not None and front <= STOP):
            blocked = True
        elif front is None or front >= RESUME:
            blocked = False
        out.append(not blocked)
    return np.array(out)


def runs(follow, stamps, max_gap_s=0.5):
    longest = cur = 0.
    for i in range(1, len(follow)):
        dt = (stamps[i] - stamps[i - 1]) / 1e9
        cur = cur + dt if follow[i] and follow[i - 1] and dt <= max_gap_s else 0.
        longest = max(longest, cur)
    return round(longest, 1)


def summarize(evals, stamps):
    n = len(evals)
    base = sequence(evals, stamps, None)
    out = dict(scans=n, seconds=round((stamps[-1] - stamps[0]) / 1e9, 1),
               obstacle_stop=round(float(np.mean([bool(e.get("obstacle")) for e in evals])), 4),
               obstacle_only_follow=round(float(base.mean()), 4), rules={})
    for rule, key in RULES.items():
        f = sequence(evals, stamps, rule)
        clear = [e for e in evals if e["tf"] and not e.get("obstacle")]
        out["rules"][rule] = dict(
            coverage_pass=round(float(np.mean([e[key] for e in evals])), 4),
            coverage_pass_no_obstacle=round(float(np.mean([e[key] for e in clear])), 4) if clear else None,
            coverage_only_stop=round(float(np.mean(base & ~f)), 4),
            follow=round(float(f.mean()), 4), longest_follow_s=runs(f, stamps),
            transitions=int(np.sum(f[1:] != f[:-1])))
    # Scans where a rule lets LiDAR release forward motion and another does not, by obstacle situation.
    fs = {r: sequence(evals, stamps, r) for r in RULES}
    def where(mask):
        c = Counter()
        for e, m in zip(evals, mask):
            if m:
                fr = e.get("front_m")
                c["front<=1.0" if fr is not None and fr <= STOP else "front 1.0-1.1" if fr is not None and fr < RESUME
                  else "front>=1.1 or none"] += 1
        return dict(c)
    out["newly_follow"] = {f"{a}_not_{b}": where(fs[a] & ~fs[b]) for a, b in
                           (("C", "A"), ("C", "B0"), ("B", "C"), ("C", "B"), ("B0", "A"))}
    out["occl_unobserved_m_p95"] = round(float(np.percentile([e.get("occl_unobserved_m", 0) for e in evals if e["tf"]], 95)), 3)
    return out


def main():
    p = argparse.ArgumentParser()
    p.add_argument("out"); p.add_argument("sets", nargs="*")
    p.add_argument("--cycles", nargs="*", default=[]); p.add_argument("--synthetic-every", type=int, default=600)
    p.add_argument("--clear-m", type=float, default=1.6)
    a = p.parse_args()
    groups = [(s.split("=", 1)[0], load([s.split("=", 1)[1]])) for s in a.sets]
    groups += [(Path(c).name + ":ros", load([str(Path(c) / "ros")])) for c in a.cycles]
    groups += [(Path(c).name + ":sdk", sdk_rows(c)) for c in a.cycles]
    report, synth = dict(settings=dict(rules=RULES, stop_m=STOP, resume_m=RESUME), sets={}), []
    for label, rows in groups:
        evals = [evaluate(make(r), [0.10]) for r in rows]
        stamps = np.array([r["stamp_ns"] for r in rows])
        report["sets"][label] = summarize(evals, stamps)
        bases = [r for r, e in zip(rows, evals) if e["tf"] and (e["front_m"] is None or e["front_m"] >= a.clear_m)]
        report["sets"][label]["synthetic_bases"] = len(bases[::a.synthetic_every])
        for r in bases[::a.synthetic_every]:
            for name, ranges in synthetic(r).items():
                if name == "recorded":
                    continue
                e = evaluate(make(r, ranges), [0.10])
                fr = e.get("front_m")
                release = e["tf"] and (fr is None or fr > STOP)   # obstacle stop would not hold a moving robot
                synth.append(dict(set=label, scenario=name, hazard=hazard(name), front_m=fr,
                                  **{rule: bool(release and e[key]) for rule, key in RULES.items()},
                                  occl_unobserved_m=e.get("occl_unobserved_m"), clip_unobserved_m=e.get("clip_unobserved_m"),
                                  unobserved_m=e.get("unobserved_m")))
        print(label, len(rows), "scans", flush=True)
    table = {}
    for s in synth:
        t = table.setdefault(s["scenario"], dict(hazard=s["hazard"], cases=0, **{r: 0 for r in RULES}))
        t["cases"] += 1
        for r in RULES:
            t[r] += s[r]
    report["synthetic_follow_cases"] = table
    report["synthetic_unsafe_follow"] = {r: sum(t[r] for t in table.values() if t["hazard"] == "dark") for r in RULES}
    Path(a.out).write_text(json.dumps(report, indent=1))
    print(json.dumps(dict(sets={k: {r: v["rules"][r]["coverage_pass"] for r in RULES} for k, v in report["sets"].items()},
                          unsafe=report["synthetic_unsafe_follow"])))


if __name__ == "__main__":
    main()
