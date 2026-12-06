"""Compare raw SDK captures (DenseBoost, Standard) with the ROS LaserScan of the same scene. Read-only, offline.

Input: one cycle directory from lidar_cycle.sh: ros/scans-*.npz (existing driver), sdk-DenseBoost.bin,
sdk-Standard.bin (sdk_capture: every sample of every revolution, dist 0 included).

For each mode:
  * rate: samples/s, samples per revolution, revolution frequency, grab duration
  * dist == 0 share, overall and per 1-degree robot-azimuth bin; quality distribution (Standard only carries
    the sensor's quality; the SDK sets DenseBoost quality to 47<<2 whenever dist != 0)
  * driver emulation, exactly as sllidar_ros2 1.0.1: ascend order, angle_compensate (multiple 2, 720 slots,
    floor(2*angle) and +1, later sample overwrites, reversed, dist 0 -> +Inf) and angle_compensate off
    (first..last valid sample spread evenly; the label error against the measured angle is reported)
  * surface bins: 1-degree robot-azimuth bins where the pooled modes return in >= 50% of revolutions, or a
    given --sector; failure rate inside them, separately from open directions
  * range noise per bin (std over revolutions), mode-to-mode median range difference, line-fit residual in
    the sector (for a flat wall)
  * widest invalid gap per emulated scan and old (6 deg) / new (c0.10+body0.03) coverage pass rate using the
    unchanged coverage_shadow evaluation and the recorded base_link<-scan transform
Robot azimuth of a raw sample = -theta_raw (sensor clockwise angle; rplidar_link yaw pi, message angle
pi - theta_raw), checked against the ROS scan.

python -B raw_compare.py CYCLE_DIR OUT_DIR [--sector LO HI] [--label NAME]
"""
import argparse, glob, json, struct, sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robot_control"))
from coverage_shadow import evaluate                              # noqa: E402  unchanged rule evaluation
from person_following.sensor_fusion.scan import Scan              # noqa: E402

NODE = np.dtype([("a", "<u2"), ("d", "<u4"), ("q", "u1"), ("f", "u1")])


def read_bin(path):
    b = Path(path).read_bytes()
    revs, i = [], 0
    while i + 24 <= len(b):
        if b[i:i + 4] != b"REV1":
            raise ValueError(f"bad record at {i} in {path}")
        wall, grab, count = struct.unpack_from("<qqI", b, i + 4)
        nodes = np.frombuffer(b, NODE, count, i + 24)
        revs.append((wall, grab, nodes))
        i += 24 + 8 * count
    return revs


def settled(revs):
    """Drop the motor spin-up after the scan starts: revolutions until the sample count first reaches 97% of
    the median of the second half (the motor overshoots after a start, giving fewer samples per revolution)."""
    counts = np.array([len(nd) for _, _, nd in revs])
    ref = np.median(counts[len(counts) // 2:])
    k = int(np.argmax(counts >= 0.97 * ref))
    return revs[k:], k


def theta(nodes):
    return nodes["a"].astype(float) * 90.0 / 16384.0


def robot_az(theta_raw):
    return (-theta_raw + 180.0) % 360.0 - 180.0


def emulate(nodes, compensate=True):
    """sllidar_ros2 1.0.1 publish path. Returns (ranges[720], label_error_deg or None)."""
    ang = theta(nodes).copy()
    d = nodes["d"].astype(np.int64)
    n = len(nodes)
    inc = 360.0 / n
    valid = np.flatnonzero(d != 0)
    if not len(valid):
        return np.full(720, np.inf), None
    # SDK ascendScanData: synthesize angles for dist 0 samples, then sort by angle (stable order assumed).
    first, last = valid[0], valid[-1]
    for i in range(first - 1, -1, -1):
        ang[i] = max(ang[i + 1] - inc, 0.0)
    for i in range(last + 1, n):
        ang[i] = ang[i - 1] + inc - (360.0 if ang[i - 1] + inc > 360.0 else 0.0)
    front = ang[0]
    for i in range(1, n):
        if d[i] == 0:
            ang[i] = front + i * inc - (360.0 if front + i * inc > 360.0 else 0.0)
    order = np.argsort(ang, kind="stable")
    ang, d = ang[order], d[order]
    if compensate:
        slots = np.zeros(720, np.int64)
        for a, v in zip(ang, d):
            if v == 0:
                continue
            k = int(a * 2)
            for j in (0, 1):
                slots[min(k + j, 719)] = v
        r = np.where(slots == 0, np.inf, slots / 4000.0)[::-1]
        return r, None
    nz = np.flatnonzero(d != 0)
    s, e = nz[0], nz[-1]
    sub_a, sub_d = ang[s:e + 1], d[s:e + 1]
    labelled = np.linspace(sub_a[0], sub_a[-1], len(sub_a))
    err = labelled - sub_a
    return np.where(sub_d == 0, np.inf, sub_d / 4000.0), err


def nanmed(x, axis=None):
    with np.errstate(all="ignore"):
        import warnings
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", RuntimeWarning)
            return np.nanmedian(x, axis=axis)


def load_ros(path):
    zs = [np.load(f) for f in sorted(glob.glob(str(Path(path) / "scans-*.npz")))]
    if not zs:
        return None
    r = np.concatenate([z["ranges"] for z in zs]).astype(float)
    base = np.concatenate([z["base_from_scan"] for z in zs])
    ok = np.isfinite(base).all(axis=(1, 2))
    lim = {k: float(zs[0][k][0]) for k in ("range_min", "range_max", "scan_time")}
    return dict(ranges=r, base=base[ok][0] if ok.any() else None, angle_min=float(zs[0]["angle_min"][0]), lim=lim,
                inc=float(zs[0]["angle_increment"][0]), stamps=np.concatenate([z["stamp_ns"] for z in zs]))


def slot_az(base, angle_min, inc):
    a = angle_min + np.arange(720) * inc
    ray = np.column_stack((np.cos(a), np.sin(a))) @ base[:2, :2].T
    return np.degrees(np.arctan2(ray[:, 1], ray[:, 0]))


def bins_of(az):
    return np.clip(np.floor(az + 180).astype(int), 0, 359)


def per_bin(values, b, valid_mask=None):
    out = np.full(360, np.nan)
    for k in range(360):
        m = b == k
        if m.any():
            out[k] = values[m].mean()
    return out


LIM = dict(range_min=0.05, range_max=40.0, scan_time=0.1)


def coverage_rates(ranges_list, base, angle_min, inc, stamp):
    # The path rule counts space hidden behind a stopping obstacle as unobserved; the obstacle check stops
    # those scans anyway, so pass rates are also given over the scans without an obstacle inside the stop distance.
    old = new = n = obst = old_c = new_c = 0
    for r in ranges_list:
        scan = Scan(stamp, "rplidar_link", angle_min, inc, LIM["range_min"], LIM["range_max"], LIM["scan_time"], 0.0,
                    tuple(r), stamp, 0.,
                    base_from_scan=base)
        e = evaluate(scan, [0.10])
        old += e["old"]; new += e["new_body"]; n += 1
        if e["obstacle"]:
            obst += 1
        else:
            old_c += e["old"]; new_c += e["new_body"]
    clear = n - obst
    return dict(old_6deg=round(old / n, 4), new_c010_body003=round(new / n, 4), scans=n, obstacle_stop_share=round(obst / n, 4),
                no_obstacle=dict(scans=clear, old_6deg=round(old_c / clear, 4) if clear else None,
                                 new_c010_body003=round(new_c / clear, 4) if clear else None))


def widest(ranges_list, inc_deg):
    w = []
    for r in ranges_list:
        bad = ~(np.isfinite(r) & (r >= LIM["range_min"]))
        m = np.r_[False, bad, False].astype(np.int8)
        dd = np.diff(m)
        L = np.flatnonzero(dd == -1) - np.flatnonzero(dd == 1)
        w.append(L.max() * inc_deg if len(L) else 0.)
    return dict(p50=round(float(np.median(w)), 2), p95=round(float(np.percentile(w, 95)), 2), max=round(float(np.max(w)), 2))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cycle"); ap.add_argument("out")
    ap.add_argument("--sector", type=float, nargs=2); ap.add_argument("--label")
    a = ap.parse_args()
    cyc, out = Path(a.cycle), Path(a.out); out.mkdir(parents=True, exist_ok=True)
    label = a.label or cyc.name
    ros = load_ros(cyc / "ros")
    base = ros["base"] if ros else np.array([[-1., 0, 0, -0.017], [0, -1, 0, 0], [0, 0, 1, 0.097], [0, 0, 0, 1]])
    angle_min, inc = (ros["angle_min"], ros["inc"]) if ros else (-np.pi, 2 * np.pi / 719)
    if ros:
        LIM.update(ros["lim"])
    emu_fail, emu_med = {}, {}
    az720 = slot_az(base, angle_min, inc)
    b720 = bins_of(az720)
    report = dict(label=label, modes={})
    fail_bins, valid_pool, range_bins = {}, [], {}
    modes = {}
    for mode in ("DenseBoost", "Standard"):
        p = cyc / f"sdk-{mode}.bin"
        if p.exists():
            revs = read_bin(p)
            modes[mode], spin = settled(revs)
            report.setdefault("spin_up_revolutions_dropped", {})[mode] = spin
    for mode, revs in modes.items():
        walls = np.array([w for w, _, _ in revs]); counts = np.array([len(nd) for _, _, nd in revs])
        span = (walls[-1] - walls[0]) / 1e9
        allnodes = np.concatenate([nd for _, _, nd in revs])
        th = theta(allnodes); azs = robot_az(th); bs = bins_of(azs)
        zero = allnodes["d"] == 0
        fb = per_bin(zero.astype(float), bs)
        fail_bins[mode] = fb
        rng = np.where(zero, np.nan, allnodes["d"] / 4000.0)
        q = allnodes["q"] >> 2
        comp = [emulate(nd, True)[0] for _, _, nd in revs]
        ca = np.array(comp)
        emu_fail[mode] = per_bin((~(np.isfinite(ca) & (ca >= LIM["range_min"]))).mean(0), b720)
        emu_med[mode] = nanmed(np.where(np.isfinite(ca), ca, np.nan), axis=0)
        nocomp = [emulate(nd, False) for _, _, nd in revs]
        errs = np.concatenate([e for _, e in nocomp if e is not None])
        # Range noise per surface bin: std over revolutions of the per-revolution bin median.
        per_rev_bin = np.full((len(revs), 360), np.nan)
        for i, (_, _, nd) in enumerate(revs):
            t = robot_az(theta(nd)); bb = bins_of(t); dd = nd["d"].astype(float) / 4000.0
            ok = nd["d"] != 0
            for k in np.unique(bb[ok]):
                per_rev_bin[i, k] = np.median(dd[ok & (bb == k)])
        range_bins[mode] = per_rev_bin
        valid_pool.append(1 - fb)
        report["modes"][mode] = dict(
            revolutions=len(revs), rev_hz=round((len(revs) - 1) / span, 3),
            samples_per_s=round(counts[1:].sum() / span, 1),
            samples_per_rev=dict(p50=int(np.median(counts)), p05=int(np.percentile(counts, 5)), p95=int(np.percentile(counts, 95))),
            grab_ms_p50=round(float(np.median([g for _, g, _ in revs]) / 1e6), 1),
            dist0_share=round(float(zero.mean()), 4),
            quality_valid=dict(values=sorted(set(q[~zero].tolist()))[:12], p05=int(np.percentile(q[~zero], 5)),
                               p50=int(np.median(q[~zero])), p95=int(np.percentile(q[~zero], 95))),
            quality_on_dist0=sorted(set(q[zero].tolist()))[:8],
            emulated_scan_inf=round(float(np.mean([~np.isfinite(r) for r in comp])), 4),
            widest_gap_emulated_deg=widest(comp, np.degrees(inc)),
            coverage_emulated=coverage_rates(comp, base, angle_min, inc, int(walls[0])),
            compensate_off=dict(beams_p50=int(np.median([len(r) for r, _ in nocomp])),
                                label_error_deg=dict(p50=round(float(np.median(np.abs(errs))), 3),
                                                     p95=round(float(np.percentile(np.abs(errs), 95)), 3),
                                                     max=round(float(np.abs(errs).max()), 3))),
            range_m_valid_p50=round(float(nanmed(rng)), 3))
    if ros is not None:
        rr = ros["ranges"]
        inv = ~(np.isfinite(rr) & (rr >= LIM["range_min"]))
        fail_bins["ROS"] = per_bin(inv.mean(0), b720)
        dt = np.diff(ros["stamps"]) / 1e6
        ros_med = nanmed(np.where(np.isfinite(rr), rr, np.nan), axis=0)
        if "DenseBoost" in emu_fail:
            m = np.isfinite(ros_med) & np.isfinite(emu_med["DenseBoost"])
            report["emulation_check_vs_ros"] = dict(
                fail_curve_corr=round(float(np.corrcoef(np.nan_to_num(fail_bins["ROS"]), np.nan_to_num(emu_fail["DenseBoost"]))[0, 1]), 3),
                slot_median_range_diff_mm_p50=round(float(np.median(np.abs(ros_med[m] - emu_med["DenseBoost"][m]))) * 1000, 1),
                ros_invalid=round(float(inv.mean()), 4),
                emulated_invalid=round(float(np.nanmean(emu_fail["DenseBoost"])), 4))
        report["ros"] = dict(scans=len(rr), rate_hz=round(1000 / np.median(dt), 2), inf=round(float((~np.isfinite(rr)).mean()), 4),
                             widest_gap_deg=widest(list(rr), np.degrees(inc)),
                             coverage=coverage_rates(list(rr), base, angle_min, inc, int(ros["stamps"][0])))
    pooled = np.nanmean(np.vstack(valid_pool), axis=0) if valid_pool else None
    if a.sector:
        lo, hi = a.sector
        centers = np.arange(360) - 179.5
        surface = (centers >= lo) & (centers <= hi)
    else:
        surface = pooled >= 0.5
    report["surface_bins"] = int(surface.sum())
    report["surface_rule"] = f"sector {a.sector}" if a.sector else "pooled valid >= 50%"
    for k, fb in fail_bins.items():
        sec = fb[surface]; opn = fb[~surface]
        tgt = report["ros"] if k == "ROS" else report["modes"][k]
        tgt["fail_in_surface_bins"] = round(float(np.nanmean(sec)), 4) if surface.any() else None
        tgt["fail_in_open_bins"] = round(float(np.nanmean(opn)), 4) if (~surface).any() else None
        tgt["worst_surface_bins"] = [(float(c), round(float(v), 3)) for c, v in
                                     sorted(zip(np.arange(360)[surface] - 179.5, sec), key=lambda x: -np.nan_to_num(x[1]))[:6]]
    for mode, prb in range_bins.items():
        std = np.nanstd(prb[:, surface], axis=0)
        report["modes"][mode]["range_noise_std_mm"] = dict(p50=round(float(nanmed(std)) * 1000, 1),
                                                           p95=round(float(np.nanpercentile(std, 95)) * 1000, 1))
    if len(range_bins) == 2:
        db, st = (nanmed(range_bins[m], axis=0) for m in ("DenseBoost", "Standard"))
        diff = (db - st)[surface]
        report["mode_range_diff_mm"] = dict(median=round(float(nanmed(diff)) * 1000, 1),
                                            p95_abs=round(float(np.nanpercentile(np.abs(diff), 95)) * 1000, 1))
    if a.sector:
        for mode, prb in range_bins.items():
            med = nanmed(prb, axis=0)
            c = np.radians(np.arange(360) - 179.5)
            m = surface & np.isfinite(med)
            if m.sum() >= 5:
                x, y = med[m] * np.cos(c[m]), med[m] * np.sin(c[m])
                A = np.column_stack((x, y, np.ones_like(x)))
                _, _, vt = np.linalg.svd(A - np.r_[x.mean(), y.mean(), 1][None, :] * [1, 1, 0])
                nrm = vt[-1][:2] / np.linalg.norm(vt[-1][:2])
                res = (np.column_stack((x, y)) - [x.mean(), y.mean()]) @ nrm
                report["modes"][mode]["line_fit"] = dict(residual_rms_mm=round(float(np.sqrt(np.mean(res ** 2))) * 1000, 1),
                                                         distance_m=round(float(abs(np.r_[x.mean(), y.mean()] @ nrm)), 3))
    (out / f"{label}.json").write_text(json.dumps(report, ensure_ascii=False, indent=1))
    centers = np.arange(360) - 179.5
    fig, axs = plt.subplots(2, 1, figsize=(12, 8), sharex=True)
    for k, fb in fail_bins.items():
        axs[0].plot(centers, fb * 100, lw=1, label=k)
    axs[0].set_ylabel("failure % (dist 0 / invalid)"); axs[0].legend()
    if a.sector:
        axs[0].axvspan(a.sector[0], a.sector[1], color="grey", alpha=0.15)
    for mode, prb in range_bins.items():
        axs[1].plot(centers, nanmed(prb, axis=0), lw=1, label=mode)
    axs[1].set_ylabel("median range m"); axs[1].set_xlabel("robot azimuth deg (0 forward, + left)"); axs[1].legend()
    fig.suptitle(f"{label}: per-azimuth failure (SDK raw dist 0 vs ROS invalid) and range")
    fig.tight_layout(); fig.savefig(out / f"{label}.png", dpi=110); plt.close(fig)
    print(json.dumps(report, ensure_ascii=False))


if __name__ == "__main__":
    main()
