"""Read-only audit of recorded RPLIDAR LaserScans (scans-NNN.npz from the raw scan recorder).

Separates sensor-side omissions (+Inf slots inside a delivered scan) from delivery failures (missing scans,
stamp gaps), and reports where in the sensor's own frame the omissions are.

Driver facts used (sllidar_ros2 1.0.1, angle_compensate=true, 5 kHz, 10 Hz):
  * angle_compensate_multiple = int(points_per_circle/360 + 1) = 2 -> 720 slots, each raw sample with
    dist != 0 is written into slots floor(2*angle) and floor(2*angle)+1. Samples with dist == 0 are skipped.
  * A slot that no valid sample reached stays zero and is published as +Inf. Valid samples ~0.72 deg apart
    covering 1.0 deg each leave no hole, so an +Inf run means the sensor reported dist == 0 there.
  * Published order is reversed: message slot k holds compensated index 719-k; raw sensor angle
    theta_raw ~ (719-k)/2 deg (clockwise, sensor 0 deg mark); message angle = pi - theta_raw.
Robot azimuth uses the recorded base_link<-scan transform (counter-clockwise, 0 = robot forward).

python -B scan_audit.py OUT_DIR NAME=RAW_DIR [NAME=RAW_DIR ...] [--segments SEG.json] [--wedge 15 22]
SEG.json: {"NAME": [["label", "HH:MM:SS", "HH:MM:SS"], ...]} in KST (UTC+9).
"""
import argparse, glob, json
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

KST = 9 * 3600


def load(path):
    cols = {k: [] for k in ("stamp_ns", "receive_wall_ns", "ranges", "intensities", "base_from_scan", "angle_min",
                            "angle_increment", "range_min", "range_max", "scan_time", "time_increment")}
    for f in sorted(glob.glob(str(Path(path) / "scans-*.npz"))):
        z = np.load(f)
        for k in cols:
            cols[k].append(z[k])
    return {k: np.concatenate(v) for k, v in cols.items()}


def kst_s(stamp_ns):
    return (stamp_ns // 10**9 + KST) % 86400


def hms(s):
    h, m, sec = (int(x) for x in s.split(":"))
    return h * 3600 + m * 60 + sec


def runs(mask):
    """(start, length) of True runs in a 1-D boolean array (circular runs are not joined)."""
    m = np.r_[False, mask, False].astype(np.int8)
    d = np.diff(m)
    s, e = np.flatnonzero(d == 1), np.flatnonzero(d == -1)
    return s, e - s


def analyse(name, d, wedge, segs):
    n, slots = d["ranges"].shape
    r, inten = d["ranges"].astype(float), d["intensities"].astype(float)
    order = np.argsort(d["stamp_ns"])
    for k in d:
        d[k] = d[k][order]
    r, inten = r[order], inten[order]
    inf = ~np.isfinite(r)
    short = np.isfinite(r) & (r < d["range_min"][:, None])
    far = np.isfinite(r) & (r > d["range_max"][:, None])
    valid = ~(inf | short | far)
    msg_deg = np.degrees(d["angle_min"][0] + np.arange(slots) * d["angle_increment"][0])
    tf_ok = np.isfinite(d["base_from_scan"]).all(axis=(1, 2))
    base = d["base_from_scan"][tf_ok][0]      # static mount; scans without a TF row are still sensor data
    tf_same = bool(np.allclose(d["base_from_scan"][tf_ok], base, atol=1e-6)) if tf_ok.any() else None
    a = np.radians(msg_deg)
    ray = np.column_stack((np.cos(a), np.sin(a))) @ base[:2, :2].T
    az = np.degrees(np.arctan2(ray[:, 1], ray[:, 0]))
    raw_deg = (719 - np.arange(slots)) / 2.0
    w = (az > wedge[0]) & (az < wedge[1])

    # Delivery: missing or repeated scans.
    stamps = d["stamp_ns"]
    dt = np.diff(stamps) / 1e6
    dup_stamp = int((dt == 0).sum())
    same_ranges = int(sum(np.array_equal(r[i], r[i + 1]) and np.array_equal(inten[i], inten[i + 1])
                          for i in range(n - 1)))
    delivery = dict(scans=n, slots=int(slots), seconds=round((stamps[-1] - stamps[0]) / 1e9, 1),
                    rate_hz=round((n - 1) / ((stamps[-1] - stamps[0]) / 1e9), 3),
                    period_ms=dict(p50=round(float(np.median(dt)), 1), p99=round(float(np.percentile(dt, 99)), 1),
                                   max=round(float(dt.max()), 1)),
                    gaps_over_150ms=int((dt > 150).sum()), missing_scans_est=int(np.round(dt[dt > 150] / 100 - 1).sum()),
                    duplicate_stamps=dup_stamp, identical_consecutive_scans=same_ranges,
                    receive_delay_ms=dict(p50=round(float(np.median((d["receive_wall_ns"] - stamps) / 1e6)), 1),
                                          p99=round(float(np.percentile((d["receive_wall_ns"] - stamps) / 1e6, 99)), 1)),
                    scan_time_s=dict(p50=round(float(np.median(d["scan_time"])), 4), min=round(float(d["scan_time"].min()), 4),
                                     max=round(float(d["scan_time"].max()), 4)),
                    time_increment_us=round(float(np.median(d["time_increment"])) * 1e6, 2),
                    angle_increment_deg=round(float(np.degrees(d["angle_increment"][0])), 5),
                    range_min=float(d["range_min"][0]), range_max=float(d["range_max"][0]), tf_constant=tf_same,
                    tf_missing=int((~tf_ok).sum()))

    # Raw samples: valid samples are written twice; identical consecutive finite (range, intensity) pairs are
    # one sample. Count of distinct runs among finite slots ~ number of valid raw samples in the scan.
    fin = np.isfinite(r)
    same_next = fin[:, 1:] & fin[:, :-1] & (r[:, 1:] == r[:, :-1]) & (inten[:, 1:] == inten[:, :-1])
    distinct = fin.sum(1) - same_next.sum(1)
    pair = np.zeros(n)
    for i in range(n):
        s, L = runs(fin[i] & np.r_[same_next[i], False] | fin[i] & np.r_[False, same_next[i]])
        pair[i] = L.sum() / max(1, fin[i].sum())
    samples = dict(valid_samples_per_scan=dict(p50=int(np.median(distinct)), p05=int(np.percentile(distinct, 5)),
                                               p95=int(np.percentile(distinct, 95))),
                   expected_samples_per_rev=500, finite_slots_in_duplicate_runs=round(float(pair.mean()), 3),
                   invalid_sample_share_est=round(float(1 - np.median(distinct) / 500), 3))

    # Per-scan widest invalid run (not joined across the +-180 boundary of the message array).
    widest, starts, ends = np.zeros(n), [], []
    for i in range(n):
        s, L = runs(~valid[i])
        if len(L):
            j = int(L.argmax())
            widest[i] = L[j] * delivery["angle_increment_deg"]
            if L[j] >= 4:
                starts.append(az[s[j]]); ends.append(az[min(s[j] + L[j] - 1, slots - 1)])

    # Temporal persistence of omissions in the wedge: consecutive scans with >= half the wedge invalid.
    wedge_invalid = (~valid[:, w]).mean(1)
    episodes = runs(wedge_invalid >= 0.5)[1] * delivery["period_ms"]["p50"] / 1000

    t = kst_s(stamps)
    seg_out = []
    for label, lo, hi in segs:
        m = (t >= hms(lo)) & (t < hms(hi))
        if not m.any():
            continue
        wf = valid[m][:, w]
        rr = np.where(valid[m][:, w], r[m][:, w], np.nan)
        neigh = ((az > wedge[0] - 8) & (az < wedge[0])) | ((az > wedge[1]) & (az < wedge[1] + 8))
        rn = np.where(valid[m][:, neigh], r[m][:, neigh], np.nan)
        seg_out.append(dict(label=label, scans=int(m.sum()), valid_all=round(float(valid[m].mean()), 4),
                            wedge_valid=round(float(wf.mean()), 4),
                            wedge_range_median_m=None if np.isnan(rr).all() else round(float(np.nanmedian(rr)), 3),
                            wedge_intensity_median=None if not wf.any() else round(float(np.median(inten[m][:, w][wf])), 1),
                            neighbour_range_median_m=None if np.isnan(rn).all() else round(float(np.nanmedian(rn)), 3),
                            neighbour_intensity_median=round(float(np.median(inten[m][:, neigh][valid[m][:, neigh]])), 1)
                            if valid[m][:, neigh].any() else None))

    # Per-azimuth statistics, 1-degree bins in the robot frame.
    bins = np.arange(-180, 181, 1)
    idx = np.clip(np.digitize(az, bins) - 1, 0, 359)
    vr = np.array([valid[:, idx == b].mean() if (idx == b).any() else np.nan for b in range(360)])
    ir = np.array([inf[:, idx == b].mean() if (idx == b).any() else np.nan for b in range(360)])
    imed = np.array([np.median(inten[:, idx == b][valid[:, idx == b]]) if valid[:, idx == b].any() else np.nan
                     for b in range(360)])
    rmed = np.array([np.median(r[:, idx == b][valid[:, idx == b]]) if valid[:, idx == b].any() else np.nan
                     for b in range(360)])
    centers = bins[:-1] + 0.5
    lowest = np.argsort(np.nan_to_num(vr, nan=2))[:12]
    summary = dict(name=name, delivery=delivery, raw_samples=samples,
                   invalid_kinds=dict(inf=round(float(inf.mean()), 4), below_range_min=round(float(short.mean()), 5),
                                      above_range_max=round(float(far.mean()), 5)),
                   intensity_on_inf_slots=sorted(set(np.unique(inten[inf]).astype(int).tolist()))[:10],
                   intensity_range_valid=[int(inten[valid].min()), int(inten[valid].max())] if valid.any() else None,
                   wedge=dict(base_deg=wedge, message_slots=[int(np.flatnonzero(w).min()), int(np.flatnonzero(w).max())],
                              raw_sensor_deg=[float(raw_deg[w].min()), float(raw_deg[w].max())],
                              valid=round(float(valid[:, w].mean()), 4), inf=round(float(inf[:, w].mean()), 4),
                              episodes_s=dict(count=int(len(episodes)), p50=round(float(np.median(episodes)), 2) if len(episodes) else None,
                                              max=round(float(episodes.max()), 2) if len(episodes) else None)),
                   lowest_valid_bins=[dict(az_deg=float(centers[b]), valid=round(float(vr[b]), 3),
                                           range_median=None if np.isnan(rmed[b]) else round(float(rmed[b]), 2),
                                           intensity_median=None if np.isnan(imed[b]) else float(imed[b])) for b in lowest],
                   widest_gap_deg=dict(p50=round(float(np.median(widest)), 2), p95=round(float(np.percentile(widest, 95)), 2),
                                       max=round(float(widest.max()), 2)),
                   segments=seg_out)
    return summary, dict(centers=centers, vr=vr, ir=ir, imed=imed, rmed=rmed, valid=valid, az=az, t=t, widest=widest,
                         starts=np.array(starts), ends=np.array(ends), episodes=episodes, inten=inten, wedge_invalid=wedge_invalid)


def plots(out, name, s, p, wedge):
    shade = lambda ax: ax.axvspan(wedge[0], wedge[1], color="tab:red", alpha=0.12, label=f"{wedge[0]}..{wedge[1]} deg")
    fig, axs = plt.subplots(4, 1, figsize=(12, 13), sharex=True)
    axs[0].plot(p["centers"], p["vr"] * 100, lw=1); axs[0].set_ylabel("valid %"); shade(axs[0]); axs[0].legend(loc="lower left")
    axs[1].plot(p["centers"], p["ir"] * 100, lw=1, color="tab:orange"); axs[1].set_ylabel("+Inf %"); shade(axs[1])
    axs[2].plot(p["centers"], p["imed"], lw=1, color="tab:green"); axs[2].set_ylabel("median intensity (valid)"); shade(axs[2])
    axs[3].plot(p["centers"], p["rmed"], lw=1, color="tab:purple"); axs[3].set_ylabel("median range m (valid)"); shade(axs[3])
    axs[3].set_xlabel("robot azimuth deg (0 = forward, + = left)")
    fig.suptitle(f"{name}: per-azimuth validity, +Inf, intensity, range ({s['delivery']['scans']} scans)")
    fig.tight_layout(); fig.savefig(out / f"{name}_per_azimuth.png", dpi=110); plt.close(fig)

    t = p["t"]; sec = (t - t.min()).astype(int)
    T = sec.max() + 1
    order = np.argsort(p["az"])
    grid = np.full((T, len(order)), np.nan)
    inv = (~p["valid"])[:, order].astype(float)
    sums = np.zeros((T, len(order))); cnt = np.zeros(T)
    np.add.at(sums, sec, inv); np.add.at(cnt, sec, 1)
    grid = sums / np.maximum(cnt, 1)[:, None]
    fig, ax = plt.subplots(figsize=(12, 7))
    im = ax.imshow(grid.T, aspect="auto", origin="lower", cmap="magma", vmin=0, vmax=1,
                   extent=[0, T, p["az"][order][0], p["az"][order][-1]])
    ax.axhspan(wedge[0], wedge[1], fill=False, ec="cyan", lw=0.8)
    lo = int(t.min()); ax.set_xlabel(f"seconds from {lo // 3600:02d}:{lo // 60 % 60:02d}:{lo % 60:02d} KST")
    ax.set_ylabel("robot azimuth deg"); fig.colorbar(im, label="invalid fraction (1 s)")
    ax.set_title(f"{name}: invalid beams over time and angle")
    fig.tight_layout(); fig.savefig(out / f"{name}_invalid_heatmap.png", dpi=110); plt.close(fig)

    fig, axs = plt.subplots(2, 2, figsize=(12, 8))
    axs[0, 0].hist(p["widest"], bins=60); axs[0, 0].set_xlabel("widest invalid run per scan (deg)"); axs[0, 0].set_yscale("log")
    axs[0, 1].hist(p["starts"], bins=np.arange(-180, 181, 2), alpha=0.6, label="start")
    axs[0, 1].hist(p["ends"], bins=np.arange(-180, 181, 2), alpha=0.6, label="end"); axs[0, 1].legend()
    axs[0, 1].set_xlabel("widest-gap start/end azimuth (gaps >= 2 deg)")
    axs[1, 0].hist(p["episodes"], bins=50); axs[1, 0].set_xlabel(f"wedge omission episode duration (s, >=50% of {wedge} invalid)")
    axs[1, 0].set_yscale("log")
    w = (p["az"] > wedge[0]) & (p["az"] < wedge[1])
    vals = p["inten"][:, w][p["valid"][:, w]]
    allv = p["inten"][p["valid"]]
    axs[1, 1].hist(allv, bins=np.arange(0, 64), density=True, alpha=0.5, label="all valid")
    axs[1, 1].hist(vals, bins=np.arange(0, 64), density=True, alpha=0.5, label="wedge valid"); axs[1, 1].legend()
    axs[1, 1].set_xlabel("intensity (quality >> 2)")
    fig.suptitle(f"{name}: gap widths, positions, durations, intensity")
    fig.tight_layout(); fig.savefig(out / f"{name}_gaps.png", dpi=110); plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out"); ap.add_argument("sets", nargs="+")
    ap.add_argument("--segments"); ap.add_argument("--wedge", type=float, nargs=2, default=[15., 22.])
    a = ap.parse_args()
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    segs = json.load(open(a.segments)) if a.segments else {}
    report, loaded = [], {}
    for item in a.sets:
        name, path = item.split("=", 1)
        d = load(path)
        loaded[name] = d["stamp_ns"].copy()
        s, p = analyse(name, d, a.wedge, segs.get(name, []))
        plots(out, name, s, p, a.wedge)
        report.append(s)
        print(json.dumps(s, ensure_ascii=False)[:3000])
    names = list(loaded)
    overlap = {f"{x}&{y}": int(np.intersect1d(loaded[x], loaded[y]).size)
               for i, x in enumerate(names) for y in names[i + 1:]}
    (out / "summary.json").write_text(json.dumps(dict(sets=report, stamp_overlap=overlap), ensure_ascii=False, indent=1))
    print("stamp overlap", overlap)


if __name__ == "__main__":
    main()
