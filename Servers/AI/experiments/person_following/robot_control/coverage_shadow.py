"""Offline shadow comparison of the deployed 6-degree coverage rule and the path-aware candidate.

Nothing here feeds a controller. Input: raw scan chunks (scans-NNN.npz from the read-only recorder: ranges,
angles, limits, stamps, base_link<-scan TF). For every recorded scan and for synthetic edits of selected
recorded scans it reports, side by side:
  old: path_geometry coverage (supply and largest forward-half-plane gap <= max_forward_gap_deg)
  new: supply and the widest unobserved lateral span in the forward path rectangle <= --max-unobserved-m
  new_body: new (first limit) and the widest unobserved span inside the body band <= --body-max-unobserved-m
  clip_body: new_body over the rectangle cut at the nearest return in the corridor, as the shadow controllers
             evaluate it (controller.path_coverage)
  occl_body: new_body with each beam's own shadow behind a return inside the rectangle excluded
             (path_occlusion_observation); unknown space anywhere in the rectangle still counts
plus the unchanged obstacle check (front <= stop distance), so a STOP is never attributed to coverage when
the obstacle check would stop anyway. A missing TF row (NaN) is reported as TF unavailable for both.

python -B coverage_shadow.py OUT.json RAW_DIR [RAW_DIR ...] [--max-unobserved-m 0.10 0.05 0.03]
       [--body-max-unobserved-m 0.03]
"""
import argparse, glob, json
from pathlib import Path

import numpy as np

from person_following.sensor_fusion.path_safety import (path_geometry, path_observation, path_occlusion_observation,
                                                        rotation_observation)
from person_following.sensor_fusion.scan import Scan
from person_following.settings import PACKAGE, read_yaml

SAFETY = read_yaml(PACKAGE / "control.yaml")["spatial"]["vision_safety"]
# Pinky Pro product envelope 110 (W) x 120 (L) x 142 (H) mm. The base_link origin relative to the body and
# any protrusions are not surveyed; Nav2 on mate1 uses a 0.12 m square footprint centred on base_link.
BODY_HALF_WIDTH_M = 0.055
ROTATION_RADIUS_M = float(np.hypot(0.055, 0.060))


def load(dirs):
    rows = []
    for d in dirs:
        for f in sorted(glob.glob(str(Path(d) / "scans-*.npz"))):
            z = np.load(f)
            for i in range(len(z["stamp_ns"])):
                rows.append(dict(source=Path(d).name, stamp_ns=int(z["stamp_ns"][i]), angle_min=float(z["angle_min"][i]),
                                 angle_increment=float(z["angle_increment"][i]), range_min=float(z["range_min"][i]),
                                 range_max=float(z["range_max"][i]), scan_time=float(z["scan_time"][i]),
                                 time_increment=float(z["time_increment"][i]), ranges=z["ranges"][i].astype(float),
                                 base=z["base_from_scan"][i]))
    return rows


def make(row, ranges=None):
    base = row["base"] if np.isfinite(row["base"]).all() else None
    r = row["ranges"] if ranges is None else ranges
    return Scan(row["stamp_ns"], "rplidar_link", row["angle_min"], row["angle_increment"], row["range_min"],
                row["range_max"], row["scan_time"], row["time_increment"], tuple(r), row["stamp_ns"], 0.,
                base_from_scan=base)


def evaluate(scan, limits, body_limit=0.03):
    if scan.base_from_scan is None:
        return dict(tf=False, old=False, new={str(w): False for w in limits}, new_body=False, clip_body=False,
                    occl_body=False, obstacle=None)
    (front, _, _), coverage, _, (_, _, _, _, supply, gap) = path_geometry(scan, SAFETY)
    obs = path_observation(scan, SAFETY["corridor_half_width_m"], SAFETY["forward_resume_distance_m"],
                           body_half_width_m=BODY_HALF_WIDTH_M)
    rot = rotation_observation(scan, ROTATION_RADIUS_M)
    length = SAFETY["forward_resume_distance_m"]
    clip = path_observation(scan, SAFETY["corridor_half_width_m"], length if front is None else min(front, length),
                            body_half_width_m=BODY_HALF_WIDTH_M)
    occl = path_occlusion_observation(scan, SAFETY["corridor_half_width_m"], length, body_half_width_m=BODY_HALF_WIDTH_M)
    passes = lambda o: bool(supply and o["max_unobserved_m"] <= limits[0] and o["body_max_unobserved_m"] <= body_limit)
    return dict(clip_body=passes(clip), clip_unobserved_m=round(clip["max_unobserved_m"], 4),
                clip_body_unobserved_m=round(clip["body_max_unobserved_m"], 4),
                occl_body=passes(occl), occl_unobserved_m=round(occl["max_unobserved_m"], 4),
                occl_body_unobserved_m=round(occl["body_max_unobserved_m"], 4), occl_at_x_m=occl["at_x_m"],
                occl_cells=occl["cells"], tf=True, supply=supply, gap_deg=round(gap, 2), old=bool(coverage),
                new={str(w): bool(supply and obs["max_unobserved_m"] <= w) for w in limits},
                new_body=bool(supply and obs["max_unobserved_m"] <= limits[0]
                              and obs["body_max_unobserved_m"] <= body_limit),
                unobserved_m=round(obs["max_unobserved_m"], 4), at_x_m=obs["at_x_m"],
                body_unobserved_m=round(obs["body_max_unobserved_m"], 4),
                rotation_unobserved_arc_m=round(rot["max_unobserved_arc_m"], 4),
                front_m=None if front is None else round(front, 3),
                obstacle=front is not None and front <= SAFETY["forward_stop_distance_m"])


def base_rays(row):
    a = row["angle_min"] + np.arange(len(row["ranges"]))*row["angle_increment"]
    rays = np.column_stack((np.cos(a), np.sin(a))) @ row["base"][:2, :2].T
    return rays, row["base"][:2, 3]


def box(row, x0, x1, y0, y1, dark):
    """Insert an axis-aligned box in base_link: each ray entering it returns there (or inf when dark)."""
    rays, o = base_rays(row)
    r = row["ranges"].copy()
    with np.errstate(divide="ignore", invalid="ignore"):
        tx = np.sort(np.stack([(x0-o[0])/rays[:, 0], (x1-o[0])/rays[:, 0]]), axis=0)
        ty = np.sort(np.stack([(y0-o[1])/rays[:, 1], (y1-o[1])/rays[:, 1]]), axis=0)
    enter = np.fmax(tx[0], ty[0])
    leave = np.fmin(tx[1], ty[1])
    hit = (enter <= leave) & (leave > 0) & ~(np.isfinite(r) & (r < enter))
    r[hit] = np.inf if dark else np.maximum(enter[hit], row["range_min"])
    return r


def grazing_wall(row, y_wall, x0, x1, max_incidence_deg=68.0, ranges=None):
    """Insert a wall along y = y_wall (x0..x1) in base_link that returns only where the beam meets it at no
    more than max_incidence_deg from its normal (measured mate1 limit: 0% loss up to about 65 deg, nearly
    no return above 70 deg); steeper beams that reach it return nothing."""
    rays, o = base_rays(row)
    r = (row["ranges"] if ranges is None else ranges).copy()
    with np.errstate(divide="ignore", invalid="ignore"):
        t = (y_wall - o[1])/rays[:, 1]
    x = o[0] + t*rays[:, 0]
    hit = (t > 0) & (x >= x0) & (x <= x1) & ~(np.isfinite(r) & (r < t))
    steep = np.degrees(np.arccos(np.clip(np.abs(rays[:, 1]), 0, 1))) > max_incidence_deg
    r[hit] = np.where(steep[hit], np.inf, np.maximum(t[hit], row["range_min"]))
    return r


# Ground truth of each synthetic case: "none" (nothing in the corridor up to the resume distance), "visible"
# (a returning obstacle in the corridor, the obstacle stop is responsible) or "dark" (an obstacle in the
# corridor that returns nothing, only coverage can stop for it).
def hazard(name):
    if name.startswith(("dark_", "sensor_", "parallel_sheet_in_corridor", "partial_occluder_plus_dark")):
        return "dark"
    if name.startswith(("front_box", "narrow_pole", "side_box_inside", "front_wall_0.95", "front_wall_1.003",
                        "front_wall_1.05", "partial_occluder_band", "near_far", "parallel_wall_in_corridor")):
        return "visible"
    return "none"


def synthetic(row):
    """Edits of one recorded scan. Distances are along base_link x; widths are lateral."""
    out = {"recorded": row["ranges"]}
    out["front_box_0.6m"] = box(row, 0.6, 0.8, -0.15, 0.15, False)
    out["narrow_pole_0.03m_at_0.6m"] = box(row, 0.6, 0.63, -0.015, 0.015, False)
    out["side_box_inside_corridor_y0.15"] = box(row, 0.5, 0.7, 0.12, 0.18, False)
    out["side_box_outside_corridor_y0.30"] = box(row, 0.5, 0.7, 0.25, 0.35, False)
    for width in (0.03, 0.05, 0.08, 0.10, 0.15):
        for x in (0.3, 0.6, 1.0):
            out[f"dark_{width:.2f}m_at_{x:.1f}m"] = box(row, x, x + 0.05, -width/2, width/2, True)
            out[f"dark_edge_{width:.2f}m_at_{x:.1f}m"] = box(row, x, x + 0.05, 0.20 - width, 0.20, True)
    # Measured sensor characteristics (doc 24): grazing walls lose returns above about 68 deg incidence.
    out["parallel_wall_left_y0.44"] = grazing_wall(row, 0.44, -0.5, 3.0)
    out["parallel_wall_left_y0.25"] = grazing_wall(row, 0.25, -0.5, 3.0)
    out["parallel_walls_both_y0.25"] = grazing_wall(row, -0.25, -0.5, 3.0, ranges=grazing_wall(row, 0.25, -0.5, 3.0))
    # A wall parallel to travel inside the corridor: with its end face (returns) and as a thin edge-on sheet.
    out["parallel_wall_in_corridor_y0.15_end_0.6m"] = grazing_wall(row, 0.15, 0.62, 3.0,
                                                                    ranges=box(row, 0.60, 0.62, 0.14, 0.16, False))
    out["parallel_sheet_in_corridor_y0.15_from_0.6m"] = grazing_wall(row, 0.15, 0.60, 3.0)
    # Frontal walls: inside the stop distance, inside the stop-resume band, beyond the resume distance.
    for x in (0.95, 1.003, 1.05, 1.5):
        out[f"front_wall_{x}m"] = box(row, x, x + 0.05, -1.0, 1.0, False)
    # Partial occluder in the stop-resume band, alone and with a dark object beside it further on.
    occluder = box(row, 1.03, 1.08, 0.05, 0.25, False)
    out["partial_occluder_band_left_1.03m"] = occluder
    row2 = dict(row, ranges=occluder)
    out["partial_occluder_plus_dark_center_1.06m"] = box(row2, 1.06, 1.10, -0.15, 0.0, True)
    # Near and far objects together: a near box outside the corridor and a far box in it (in the band).
    near = box(row, 0.30, 0.40, 0.25, 0.35, False)
    out["near_far_out0.3m_in1.05m"] = box(dict(row, ranges=near), 1.05, 1.10, -0.05, 0.05, False)
    out["near_outside_only_0.3m"] = near
    out["sensor_all_inf"] = np.full_like(row["ranges"], np.inf)
    return out


def main():
    p = argparse.ArgumentParser()
    p.add_argument("out"); p.add_argument("raw", nargs="+")
    p.add_argument("--max-unobserved-m", type=float, nargs="+", default=[0.10, 0.05, 0.03])
    p.add_argument("--body-max-unobserved-m", type=float, default=0.03)
    p.add_argument("--synthetic-every", type=int, default=600)
    a = p.parse_args()
    rows = load(a.raw)
    per_scan = [dict(source=r["source"], stamp_ns=r["stamp_ns"],
                     **evaluate(make(r), a.max_unobserved_m, a.body_max_unobserved_m))
                for r in rows]
    synth = []
    for r in rows[::a.synthetic_every]:
        if not np.isfinite(r["base"]).all():
            continue
        for name, ranges in synthetic(r).items():
            synth.append(dict(source=r["source"], stamp_ns=r["stamp_ns"], scenario=name,
                              **evaluate(make(r, ranges), a.max_unobserved_m, a.body_max_unobserved_m)))
    Path(a.out).write_text(json.dumps(dict(settings=dict(SAFETY, body_half_width_m=BODY_HALF_WIDTH_M,
                                                         rotation_radius_m=ROTATION_RADIUS_M,
                                                         max_unobserved_m=a.max_unobserved_m,
                                                         body_max_unobserved_m=a.body_max_unobserved_m),
                                           scans=per_scan, synthetic=synth)))
    print(len(per_scan), "scans,", len(synth), "synthetic cases ->", a.out)


if __name__ == "__main__":
    main()
