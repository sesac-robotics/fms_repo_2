"""LaserScan path geometry in base_link for Phase 10 and the robot controller."""
import numpy as np


def path_geometry(scan, settings):
    base = scan.base_from_scan
    a = scan.angle_min + np.arange(len(scan.ranges))*scan.angle_increment
    rays = np.column_stack((np.cos(a),np.sin(a),np.zeros(len(a)))) @ base[:3,:3].T
    az = np.degrees(np.arctan2(rays[:,1],rays[:,0]))
    ranges = np.asarray(scan.ranges)
    good = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
    points = rays[good]*ranges[good,None]
    points += base[:3,3]
    x,y = points[:,:2].T
    angle = np.degrees(np.arctan2(y,x))
    # This is an envelope in base_link, including front corners. No physical
    # self returns are masked until the robot envelope is surveyed.
    width = settings["corridor_half_width_m"]
    path = (x>0)&(np.abs(y)<=width)
    clearance = np.hypot(x,y)
    side = [(angle>30)&(angle<=90),(angle< -30)&(angle>= -90)]
    distances = [float(x[path].min()) if path.any() else None,
                 *(float(clearance[mask].min()) if mask.any() else None for mask in side)]
    sector = np.abs(az)<=90.
    beams = np.sort(az[good & sector])
    gap = float(np.diff(np.r_[-90.,beams,90.]).max())
    # Supply: the scan can report the resume distance and has no impossible returns. Observation: the
    # largest forward-half-plane gap between good beams is within the angular limit. Coverage needs both.
    supply = bool(scan.range_max >= settings["forward_resume_distance_m"] and
                  not np.any(sector & np.isfinite(ranges) & (ranges < scan.range_min)))
    coverage = supply and gap <= settings["max_forward_gap_deg"]
    marked = points[path & (x <= settings["forward_resume_distance_m"]),:2]
    return distances, coverage, marked.tolist(), (az, good, ranges, clearance, supply, gap)


def path_observation(scan, half_width_m, length_m, *, body_half_width_m=None, step_m=0.02):
    """Shadow candidate only (no controller uses it): how much of the forward path rectangle is unobserved.

    The rectangle is 0 <= x <= length_m, |y| <= half_width_m in base_link. A ray observes the line from the
    LiDAR origin up to its return; +inf, NaN and out-of-limit returns observe nothing (never free space), and
    space behind a return stays unobserved. In each x slice the widest lateral span that no ray reached,
    including the spans next to the rectangle edges, is the unobserved width. Returns the maximum over the
    slices and its x, also restricted to |y| <= body_half_width_m when given.
    """
    base = scan.base_from_scan
    a = scan.angle_min + np.arange(len(scan.ranges))*scan.angle_increment
    rays = np.column_stack((np.cos(a),np.sin(a),np.zeros(len(a)))) @ base[:3,:3].T
    ox, oy = base[0,3], base[1,3]
    ranges = np.asarray(scan.ranges, dtype=float)
    good = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max) & (rays[:,0] > 1e-9)
    cx, cy, r = rays[good,0], rays[good,1], ranges[good]
    widths = {"path": (half_width_m, 0., None)}
    if body_half_width_m is not None:
        widths["body"] = (body_half_width_m, 0., None)
    for x in np.arange(0., length_m + 1e-9, step_m):
        t = (x-ox)/cx
        y = oy + t*cy
        reached = (t >= 0) & (t <= r)
        for name, (w, worst, at) in widths.items():
            seen = np.sort(y[reached & (np.abs(y) <= w)])
            gap = float(np.diff(np.r_[-w, seen, w]).max())
            if gap > worst:
                widths[name] = (w, gap, float(x))
    out = dict(max_unobserved_m=widths["path"][1], at_x_m=widths["path"][2])
    if "body" in widths:
        out.update(body_max_unobserved_m=widths["body"][1], body_at_x_m=widths["body"][2])
    return out


PATH_SPACE = ("free", "occupied", "occluded", "unknown")


def path_occlusion_observation(scan, half_width_m, length_m, *, body_half_width_m=None, step_m=0.02):
    """Shadow candidate only (no controller uses it): path_observation with each beam's own shadow.

    The rectangle 0 <= x <= length_m, |y| <= half_width_m is sampled in x slices; each slice is split into
    step_m lateral cells. Per beam:
      observed free  the beam's line from the LiDAR origin up to its return (exclusive of the return cell),
      occupied       the cell holding a valid return,
      occluded       the beam's line behind a valid return that lies inside the rectangle. Only that beam's
                     shadow: a near return on one side never hides cells other beams pass through,
      unknown        everything no beam observed: +inf, NaN, out-of-limit returns, and space behind returns
                     outside the rectangle.
    Occluded space is never free. It is excluded from the unobserved width only because it lies behind a
    return in the corridor, which bounds forward travel through the unchanged obstacle stop; it is reported
    separately. The unobserved width per slice is the widest lateral span reached by neither an observing
    nor an occluded beam crossing, as in path_observation. max_unobserved_with_occluded_m repeats the
    path_observation measure on the same rectangle for comparison.
    """
    base = scan.base_from_scan
    a = scan.angle_min + np.arange(len(scan.ranges))*scan.angle_increment
    rays = np.column_stack((np.cos(a),np.sin(a),np.zeros(len(a)))) @ base[:3,:3].T
    ox, oy = base[0,3], base[1,3]
    ranges = np.asarray(scan.ranges, dtype=float)
    good = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max) & (rays[:,0] > 1e-9)
    cx, cy, r = rays[good,0], rays[good,1], ranges[good]
    hx, hy = ox + r*cx, oy + r*cy
    in_rect = (hx >= 0) & (hx <= length_m) & (np.abs(hy) <= half_width_m)
    bands = {"path": half_width_m}
    if body_half_width_m is not None:
        bands["body"] = body_half_width_m
    worst = {k: [0., None, 0.] for k in bands}            # unobserved, at x, unobserved incl. occluded
    edges = np.arange(-half_width_m, half_width_m + 1e-9, step_m)
    ncell = len(edges) - 1
    index = lambda v: set(np.clip(np.digitize(v, edges) - 1, 0, ncell - 1).tolist())
    counts = dict.fromkeys(PATH_SPACE, 0)
    for x in np.arange(0., length_m + 1e-9, step_m):
        t = (x-ox)/cx
        y = oy + t*cy
        reached = (t >= 0) & (t <= r)
        shadow = (t > r) & in_rect
        hit = in_rect & (np.abs(hx - x) <= step_m/2)
        for name, w in bands.items():
            inside = np.abs(y) <= w
            gap = float(np.diff(np.r_[-w, np.sort(y[(reached | shadow) & inside]), w]).max())
            gap_b = float(np.diff(np.r_[-w, np.sort(y[reached & inside]), w]).max())
            if gap > worst[name][0]:
                worst[name][:2] = gap, float(x)
            worst[name][2] = max(worst[name][2], gap_b)
        rect = np.abs(y) <= half_width_m
        occupied = index(hy[hit])
        free = index(y[reached & ~hit & rect]) - occupied
        occluded = index(y[shadow & rect]) - free - occupied
        counts["occupied"] += len(occupied); counts["free"] += len(free); counts["occluded"] += len(occluded)
        counts["unknown"] += ncell - len(occupied | free | occluded)
    out = dict(max_unobserved_m=worst["path"][0], at_x_m=worst["path"][1],
               max_unobserved_with_occluded_m=worst["path"][2], cells=counts,
               returns_outside_path=int((~in_rect).sum()))
    if "body" in worst:
        out.update(body_max_unobserved_m=worst["body"][0], body_at_x_m=worst["body"][1],
                   body_max_unobserved_with_occluded_m=worst["body"][2])
    return out


def rotation_observation(scan, radius_m, *, step_m=0.01):
    """Shadow candidate only: the longest unobserved arc on circles up to radius_m around base_link, which
    a rotation in place sweeps. Same observation rule as path_observation."""
    base = scan.base_from_scan
    a = scan.angle_min + np.arange(len(scan.ranges))*scan.angle_increment
    rays = np.column_stack((np.cos(a),np.sin(a),np.zeros(len(a)))) @ base[:3,:3].T
    o = base[:2,3]
    ranges = np.asarray(scan.ranges, dtype=float)
    good = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
    d, r = rays[good,:2], ranges[good]
    worst, at = 0., None
    for rho in np.arange(step_m, radius_m + 1e-9, step_m):
        # Ray o + t d meets |p| = rho at the roots of t^2 + 2 t (o.d) + |o|^2 - rho^2 = 0 (both roots
        # lie ahead when the LiDAR origin is outside the circle).
        b = d @ o
        disc = b*b - (o @ o - rho*rho)
        root = np.sqrt(np.maximum(disc, 0.))
        t = np.r_[-b - root, -b + root]
        reached = np.r_[disc >= 0, disc >= 0] & (t >= 0) & (t <= np.r_[r, r])
        p = o + t[reached,None]*np.r_[d, d][reached]
        theta = np.sort(np.arctan2(p[:,1], p[:,0]))
        arc = (float(np.diff(np.r_[theta, theta[0] + 2*np.pi]).max()) if theta.size else 2*np.pi)*rho
        if arc > worst:
            worst, at = arc, float(rho)
    return dict(max_unobserved_arc_m=worst, at_radius_m=at)
