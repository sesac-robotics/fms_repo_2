"""FMS 그래프 경로 · 자유 좌표 호출 · 바구니형 후진 복귀/탈출 · 그래프 대기 계획기."""
from __future__ import annotations

from dataclasses import dataclass, field
import math
from navgraph import HEADING_LIMIT_RAD, STRAIGHT_RAD, WIDE_NODE_CM, NavGraph
from rpp_replay import (
    DEFAULT_BASIC_CFG,
    DEFAULT_CARRIER_CFG,
    OccupancyMap1cm,
    ReplayResult,
    pad_footprint,
    replay_rpp,
)

CALL_SNAP_M = 0.30
CALL_MIN_TRAVEL_M = 0.10
CALL_TAIL_MIN_M = 0.10
TURN_RUNUP_M = 0.18
MERGE_OFFSET_M = 0.002
CORNER_MATCH_RAD = 0.2
CALL_POCKET_MARGIN_M = 0.025
START_LIMIT_M = 0.12
ESCAPE_BACK_M = 0.30
STRAIGHT_BACK_MAX_M = 0.80
STRAIGHT_BACK_SIDE_M = 0.06
ESCAPE_MIN_BACK_M = 0.22
ESCAPE_MAX_M = 4.00
ESCAPE_MAX_NODES = 5
MIN_BASKET_FILLET_R = 0.068
MAX_BASKET_CORNER_RAD = math.radians(115.0)
MAX_BASKET_STEP_DYAW = math.radians(18.0)


class CallPlanError(ValueError):
    """호출 경로 생성 거부 예외."""


@dataclass
class MotionLeg:
    kind: str                                           # forward | reverse_park | retrace | escape
    reverse: bool
    nodes: list[str]
    points: list[tuple[float, float]]
    poses: list[tuple[float, float, float]]             # (x, y, body_yaw)
    length_m: float
    replay: ReplayResult | None = None


@dataclass
class CallPlan:
    robot_id: int
    profile: str
    requested_xy: tuple[float, float]
    planned_xy: tuple[float, float]
    planned_yaw: float
    stop_mode: str                                      # CALL_ARRIVED | GRAPH_WAIT | NODE_GOAL
    graph_wait_reason: str | None
    click_distance_m: float
    no_move_needed: bool
    graph_nodes: list[str]
    anchor_node: str
    anchor_edge: tuple[str, str]
    legs: list[MotionLeg] = field(default_factory=list)
    entry_points: list[tuple[float, float]] | None = None


def sample_line(p0: tuple[float, float], p1: tuple[float, float], step: float = 0.02) -> list[tuple[float, float]]:
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    dist = math.hypot(dx, dy)
    n = max(1, int(round(dist / step)))
    return [(p0[0] + dx * i / n, p0[1] + dy * i / n) for i in range(n + 1)]


def shape_corners(
    g: NavGraph,
    profile: str,
    raw_pts: list[tuple[float, float]],
    radius: float,
) -> tuple[list[tuple[float, float]], list[float]]:
    """그래프 코너를 검증된 정점 위치와 반경(turn_geometry)으로 바꾼다. 전진 경로에만 쓴다.
    시작 자세나 간선 위 투영점처럼 노드가 아닌 이웃은 진행 방향이 같은 간선으로 본다."""
    pts, radii = list(raw_pts), [radius] * len(raw_pts)
    for (a, b, c), (r, push_in, push_out) in g.turn_geometry.get(profile, {}).items():
        node = (g.nodes[b].x, g.nodes[b].y)
        h_in, h_out = g.edge_heading(a, b), g.edge_heading(b, c)
        for i in range(1, len(raw_pts) - 1):
            if math.dist(raw_pts[i], node) > 1e-4:
                continue
            (x0, y0), (x1, y1), (x2, y2) = raw_pts[i - 1:i + 2]
            if (abs(math.remainder(math.atan2(y1 - y0, x1 - x0) - h_in, math.tau)) > CORNER_MATCH_RAD
                    or abs(math.remainder(math.atan2(y2 - y1, x2 - x1) - h_out, math.tau)) > CORNER_MATCH_RAD):
                continue
            pts[i] = (node[0] + push_in * math.cos(h_in) + push_out * math.cos(h_out),
                      node[1] + push_in * math.sin(h_in) + push_out * math.sin(h_out))
            radii[i] = r
    return pts, radii


def fillet_points_with_stats(
    raw_pts: list[tuple[float, float]],
    radius: float = 0.18,
    step: float = 0.02,
    radii: list[float] | None = None,
) -> tuple[list[tuple[float, float]], float, float, float]:
    """직선 + 코너 접선 원호(2cm 간격)를 생성하고 (points, min_r_eff, max_turn_rad, max_step_dyaw)를 반환한다."""
    dedup, keep_r = [raw_pts[0]], [radius]
    for k, p in enumerate(raw_pts[1:], 1):
        if math.hypot(p[0] - dedup[-1][0], p[1] - dedup[-1][1]) > 1e-4:
            dedup.append(p)
            keep_r.append(radii[k] if radii else radius)
    if len(dedup) < 2:
        return dedup, math.inf, 0.0, 0.0
    # 동일 직선 위의 중간 분할 노드(예: H_G - MATE2_PC - MATE2_PARK)가 앞뒤 코너의 직선 여유 길이(l1, l2)를 잘라먹지 않도록 병합
    # 단, 두 끝을 이은 직선에서 2mm 넘게 벗어난 노드는 남긴다 (지우면 긴 간선의 방향이 틀어진다)
    pts, corner_r = [dedup[0]], [radius]
    for i in range(1, len(dedup) - 1):
        p0, p1, p2 = pts[-1], dedup[i], dedup[i + 1]
        h1 = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
        h2 = math.atan2(p2[1] - p1[1], p2[0] - p1[0])
        off_line = math.dist(p0, p1) * abs(math.sin(h1 - math.atan2(p2[1] - p0[1], p2[0] - p0[0])))
        if abs(math.remainder(h2 - h1, math.tau)) >= 0.05 or off_line > MERGE_OFFSET_M:
            pts.append(p1)
            corner_r.append(keep_r[i])
    pts.append(dedup[-1])

    corners: dict[int, tuple[tuple[float, float], tuple[float, float], list[tuple[float, float]]]] = {}
    min_r_eff = math.inf
    max_turn = 0.0
    for i in range(1, len(pts) - 1):
        p_prev, p_cur, p_next = pts[i - 1], pts[i], pts[i + 1]
        vx1, vy1 = p_cur[0] - p_prev[0], p_cur[1] - p_prev[1]
        vx2, vy2 = p_next[0] - p_cur[0], p_next[1] - p_cur[1]
        l1, l2 = math.hypot(vx1, vy1), math.hypot(vx2, vy2)
        if l1 < 1e-4 or l2 < 1e-4:
            continue
        ux1, uy1 = vx1 / l1, vy1 / l1
        ux2, uy2 = vx2 / l2, vy2 / l2
        dot = max(-1.0, min(1.0, ux1 * ux2 + uy1 * uy2))
        cross = ux1 * uy2 - uy1 * ux2
        theta = math.atan2(cross, dot)
        abs_th = abs(theta)
        max_turn = max(max_turn, abs_th)
        if abs_th < 0.15:
            continue
        if abs_th > 2.95:
            min_r_eff = 0.0
            continue
        tan_half = math.tan(abs_th / 2.0)
        d = min(corner_r[i] * tan_half, 0.45 * l1, 0.45 * l2)
        r_eff = d / tan_half
        min_r_eff = min(min_r_eff, r_eff)
        if r_eff < 0.02:
            continue
        t1 = (p_cur[0] - d * ux1, p_cur[1] - d * uy1)
        t2 = (p_cur[0] + d * ux2, p_cur[1] + d * uy2)
        nx, ny = (-uy1, ux1) if theta > 0 else (uy1, -ux1)
        cx, cy = t1[0] + r_eff * nx, t1[1] + r_eff * ny
        a1 = math.atan2(t1[1] - cy, t1[0] - cx)
        n_arc = max(2, int(round(r_eff * abs_th / step)))
        arc_pts = [
            (cx + r_eff * math.cos(a1 + theta * k / n_arc), cy + r_eff * math.sin(a1 + theta * k / n_arc))
            for k in range(n_arc + 1)
        ]
        corners[i] = (t1, t2, arc_pts)

    out: list[tuple[float, float]] = []
    cur = pts[0]
    for i in range(1, len(pts)):
        if i in corners:
            t1, t2, arc = corners[i]
            out.extend(sample_line(cur, t1, step))
            out.extend(arc)
            cur = t2
        else:
            out.extend(sample_line(cur, pts[i], step))
            cur = pts[i]

    clean = [out[0]]
    for p in out[1:]:
        if math.hypot(p[0] - clean[-1][0], p[1] - clean[-1][1]) >= 0.005:
            clean.append(p)
    if clean[-1] != pts[-1]:
        if math.hypot(pts[-1][0] - clean[-1][0], pts[-1][1] - clean[-1][1]) < 0.005 and len(clean) >= 2:
            clean[-1] = pts[-1]
        else:
            clean.append(pts[-1])

    max_dyaw = 0.0
    if len(clean) >= 3:
        headings = [math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in zip(clean, clean[1:])]
        for h1, h2 in zip(headings, headings[1:]):
            max_dyaw = max(max_dyaw, abs(math.remainder(h2 - h1, math.tau)))
    return clean, min_r_eff, max_turn, max_dyaw


def poses_from_points(points: list[tuple[float, float]], *, reverse: bool = False) -> list[tuple[float, float, float]]:
    out: list[tuple[float, float, float]] = []
    n = len(points)
    for i, (x, y) in enumerate(points):
        if i < n - 1:
            yaw = math.atan2(points[i + 1][1] - y, points[i + 1][0] - x)
        elif n >= 2:
            yaw = math.atan2(y - points[i - 1][1], x - points[i - 1][0])
        else:
            yaw = 0.0
        if reverse:
            yaw = math.remainder(yaw + math.pi, math.tau)
        out.append((float(x), float(y), float(yaw)))
    return out


def single_goal_approach(points: list[tuple[float, float]], radius: float) -> bool:
    if len(points) < 2:
        return False
    goal = points[-1]
    if math.dist(points[0], goal) <= radius:
        return False
    outside = False
    for a, b in zip(reversed(points[:-1]), reversed(points[1:])):
        if not outside:
            outside = math.dist(a, goal) > radius
            continue
        dx, dy = b[0] - a[0], b[1] - a[1]
        d2 = dx * dx + dy * dy
        t = 0.0 if d2 == 0 else max(0.0, min(1.0, ((goal[0] - a[0]) * dx + (goal[1] - a[1]) * dy) / d2))
        if math.dist((a[0] + t * dx, a[1] + t * dy), goal) <= radius:
            return False
    return True


def default_cfg_for_profile(profile: str, robot_id: int | None = None, graph_data: dict | None = None) -> dict:
    cfg = dict(DEFAULT_CARRIER_CFG if profile == "CARRIER_210" else DEFAULT_BASIC_CFG)
    if graph_data:
        pcfg = graph_data.get("profiles", {}).get(profile, {})
        if robot_id == 4:
            cfg.update(pcfg.get("nav_cfg_mate4", {}))
        fp_key = "footprint_mate4" if (robot_id == 4 and "footprint_mate4" in pcfg) else "footprint"
        if fp_key in pcfg:
            cfg["footprint"] = [tuple(map(float, p)) for p in pcfg[fp_key]]
    return cfg


def snap_to_graph(
    g: NavGraph,
    profile: str,
    target: tuple[float, float],
    occ_map: OccupancyMap1cm | None = None,
) -> tuple[float, str, str, float, tuple[float, float]]:
    """목표 좌표에서 벽을 통과하지 않고 닿는 가장 가까운 활성 간선 위 투영점을 찾는다."""
    found: list[tuple[float, str, str, float, tuple[float, float]]] = []
    for a, nbrs in g.adj.items():
        ax, ay = g.nodes[a].x, g.nodes[a].y
        for b in nbrs:
            if not g.edge_allowed(a, b, profile):
                continue
            bx, by = g.nodes[b].x, g.nodes[b].y
            dx, dy = bx - ax, by - ay
            l2 = dx * dx + dy * dy
            if l2 == 0:
                continue
            t = min(1.0, max(0.0, ((target[0] - ax) * dx + (target[1] - ay) * dy) / l2))
            pt = (ax + t * dx, ay + t * dy)
            found.append((math.dist(target, pt), a, b, t, pt))
    if not found:
        raise CallPlanError("그래프에 사용할 수 있는 활성 간선이 없습니다.")
    for item in sorted(found, key=lambda x: x[0]):
        if item[0] > CALL_SNAP_M + 0.20:
            break
        if occ_map is None or occ_map.line_is_free(target, item[4]):
            return item
    _, a, b, t, pt = min(found, key=lambda x: x[0])
    return (math.inf, a, b, t, pt)


def basket_retrace_from_pose(
    entry_points: list[tuple[float, float]],
    current_pose: tuple[float, float, float],
    occ_map: OccupancyMap1cm | None,
    cfg: dict,
    *,
    yaw_tol_override: float | None = None,
) -> MotionLeg | None:
    """저장된 진입 경로 위에서 현재 자세와 일치하는 지점을 찾아 역방향 후진 복귀 구간을 만들고 제어기 재생으로 검증한다."""
    if len(entry_points) < 2:
        return None
    pos = (current_pose[0], current_pose[1])
    heading = current_pose[2]
    xy_tol = float(cfg["xy_tol"])
    yaw_tol = yaw_tol_override if yaw_tol_override is not None else max(float(cfg["yaw_tol"]), STRAIGHT_RAD)
    fwd_poses = poses_from_points(entry_points, reverse=False)
    matches = [
        (math.dist(pos, (px, py)), i)
        for i, (px, py, pyaw) in enumerate(fwd_poses)
        if abs(math.remainder(heading - pyaw, math.tau)) <= yaw_tol
    ]
    if not matches:
        return None
    gap, idx = min(matches, key=lambda m: m[0])
    if gap > max(xy_tol, 0.06) or idx == 0:
        return None

    rev_pts = list(reversed(entry_points[:idx + 1]))
    if gap > 0.002 and len(rev_pts) >= 2:
        first = rev_pts[1]
        bearing = math.atan2(pos[1] - first[1], pos[0] - first[0])
        if abs(math.remainder(bearing - heading, math.tau)) > HEADING_LIMIT_RAD:
            return None
        conn = sample_line(pos, first, 0.01)
        rev_pts = conn[:-1] + rev_pts[1:]

    if len(rev_pts) < 2 or not single_goal_approach(rev_pts, max(0.10, xy_tol)):
        return None
    rev_poses = poses_from_points(rev_pts, reverse=True)
    if gap > 0.002:
        # 출발 직후 몸체 방향 연속성 보장
        rev_poses[0] = (pos[0], pos[1], heading)

    padding = float(cfg.get("footprint_padding", 0.005))
    if occ_map is not None:
        try:
            occ_map.check_static_poses(rev_poses, cfg["footprint"], padding=padding)
        except ValueError:
            return None

    rep = replay_rpp(rev_poses, start_pose=current_pose, cfg=cfg, occ_map=occ_map, reverse_mode=True)
    if not rep.ok or rep.sign_flips > 0:
        return None
    length = sum(math.dist(a, b) for a, b in zip(rev_pts, rev_pts[1:]))
    return MotionLeg("retrace", True, [], rev_pts, rev_poses, length, rep)


def verify_basket_entry_retrace(
    g: NavGraph,
    profile: str,
    fwd_points: list[tuple[float, float]],
    arrival_pose: tuple[float, float, float],
    occ_map: OccupancyMap1cm | None,
    cfg: dict,
) -> list[tuple[float, float]] | None:
    """클릭 지점에 진입하기 전, RPP 예상 정차 자세에서 그래프 직선 방향까지 후진 복귀가 가능한지 사전 검증한다."""
    fwd_poses = poses_from_points(fwd_points, reverse=False)
    xy_tol = float(cfg["xy_tol"])
    dist_acc = 0.0
    aligned_acc = 0.0
    for idx in range(len(fwd_points) - 2, -1, -1):
        pt = fwd_points[idx]
        step = math.dist(pt, fwd_points[idx + 1])
        dist_acc += step
        if dist_acc > ESCAPE_MAX_M:
            break
        if dist_acc <= max(0.10, 2.0 * xy_tol) + xy_tol:
            continue
        gap, a, b, _, _ = snap_to_graph(g, profile, pt, occ_map)
        if gap > START_LIMIT_M / 2.0:
            aligned_acc = 0.0
            continue
        edge_yaw = g.edge_heading(a, b)
        pose_yaw = fwd_poses[idx][2]
        if abs(math.remainder(pose_yaw - edge_yaw, math.pi)) > STRAIGHT_RAD:
            aligned_acc = 0.0
            continue
        aligned_acc += step
        if aligned_acc < TURN_RUNUP_M:
            continue
        sub_pts = fwd_points[idx:]
        leg = basket_retrace_from_pose(sub_pts, arrival_pose, occ_map, cfg, yaw_tol_override=max(STRAIGHT_RAD, float(cfg["yaw_tol"])))
        if leg is not None:
            return sub_pts
    return None


def call_pocket_retreat_basic(
    g: NavGraph,
    profile: str,
    current_pose: tuple[float, float, float],
    occ_map: OccupancyMap1cm | None,
    cfg: dict,
) -> MotionLeg | None:
    """일반형(BASIC)이 회전 공간 없는 오목한 호출 지점에서 진입 직선을 그대로 후진해 그래프로 나오는 구간."""
    pos = (current_pose[0], current_pose[1])
    heading = current_pose[2]
    xy_tol = float(cfg["xy_tol"])
    gap, _, _, _, snap = snap_to_graph(g, profile, pos, occ_map)
    limit = CALL_SNAP_M + min(max(0.0, xy_tol), START_LIMIT_M)
    if gap > limit:
        return None
    dx, dy = -math.cos(heading), -math.sin(heading)
    along = (snap[0] - pos[0]) * dx + (snap[1] - pos[1]) * dy
    lateral = abs((snap[0] - pos[0]) * dy - (snap[1] - pos[1]) * dx)
    if not (0.02 <= along <= limit) or lateral > min(xy_tol, START_LIMIT_M):
        return None
    finish = (pos[0] + along * dx, pos[1] + along * dy)
    if occ_map is not None:
        if not occ_map.line_is_free(pos, finish):
            return None
        if not occ_map.rotation_is_clear(finish[0], finish[1], cfg["footprint"], padding=float(cfg.get("footprint_padding", 0.005))):
            return None
    pts = sample_line(pos, finish, 0.01)
    poses = [(px, py, heading) for px, py in pts]
    if occ_map is not None:
        try:
            occ_map.check_static_poses(poses, cfg["footprint"], padding=float(cfg.get("footprint_padding", 0.005)))
        except ValueError:
            return None
    return MotionLeg("retrace", True, [], pts, poses, along, None)


def can_reverse(cfg: dict) -> bool:
    """전진 제어기가 후진을 금지해도 후진 전용 제어기가 있으면 후진할 수 있다."""
    return bool(cfg.get("rev", cfg).get("reverse", True))


def _basket_path_quality_ok(
    g: NavGraph,
    profile: str,
    raw_pts: list[tuple[float, float]],
    start_heading: float,
    min_runup: float = TURN_RUNUP_M,
) -> tuple[bool, list[tuple[float, float]]]:
    """바구니형 경로가 급회전(10:45 143°/2cm, 10:46 30°/2.3cm) 없이 추종 가능한 곡률인지 검사한다."""
    shaped, radii = shape_corners(g, profile, raw_pts, 0.18)
    pts, min_r, max_turn, max_dyaw = fillet_points_with_stats(shaped, radius=0.18, step=0.02, radii=radii)
    if len(pts) < 2:
        return False, pts
    if max_turn > MAX_BASKET_CORNER_RAD:
        return False, pts
    if min_r < MIN_BASKET_FILLET_R or max_dyaw > MAX_BASKET_STEP_DYAW:
        return False, pts
    dep_yaw = math.atan2(pts[1][1] - pts[0][1], pts[1][0] - pts[0][0])
    if abs(math.remainder(dep_yaw - start_heading, math.tau)) > HEADING_LIMIT_RAD:
        return False, pts

    # 출발 직후 첫 20° 초과 꺾임까지의 직진 거리(runup) 확인
    dedup = [raw_pts[0]]
    for q in raw_pts[1:]:
        if math.dist(q, dedup[-1]) > 1e-3:
            dedup.append(q)
    run = 0.0
    prev_h = start_heading
    for q0, q1 in zip(dedup, dedup[1:]):
        seg = math.dist(q0, q1)
        if seg < 0.03:
            run += seg
            continue
        h = math.atan2(q1[1] - q0[1], q1[0] - q0[0])
        if abs(math.remainder(h - prev_h, math.tau)) > STRAIGHT_RAD and run > 0.03:
            if run < min_runup:
                return False, pts
            break
        run += seg
        prev_h = h
    return True, pts


def _build_forward_candidates(
    g: NavGraph,
    profile: str,
    start_pose: tuple[float, float, float],
    target: tuple[float, float],
    occ_map: OccupancyMap1cm | None,
    cfg: dict,
    *,
    min_runup: float = TURN_RUNUP_M,
) -> tuple[tuple[float, str, str, float, tuple[float, float]], list[dict]]:
    """현재 자세에서 target(및 그래프 위 snap 대체점)으로 가는 전진 후보 경로들을 거리순으로 생성한다."""
    pos = (start_pose[0], start_pose[1])
    heading = start_pose[2]
    can_rotate = bool(cfg["rotate"]) and not bool(cfg["reverse"])
    xy_tol = float(cfg["xy_tol"])

    snap_info = snap_to_graph(g, profile, target, occ_map)
    snap_gap, ta, tb, tt, snap = snap_info
    if math.isinf(snap_gap):
        raise CallPlanError(f"호출 지점에서 벽을 지나지 않고 닿는 연결선이 {CALL_SNAP_M * 100:.0f}cm 안에 없습니다.")
    if snap_gap > CALL_SNAP_M:
        raise CallPlanError(
            f"호출 지점이 그래프 연결선에서 {snap_gap * 100:.0f}cm 떨어져 있습니다 (허용 {CALL_SNAP_M * 100:.0f}cm)."
        )

    starts: list[tuple[float, str, str, float, float, float]] = []
    for a, nbrs in g.adj.items():
        ax, ay = g.nodes[a].x, g.nodes[a].y
        for b, w in nbrs.items():
            if not g.edge_allowed(a, b, profile):
                continue
            bx, by = g.nodes[b].x, g.nodes[b].y
            dx, dy = bx - ax, by - ay
            length = math.hypot(dx, dy)
            if length == 0:
                continue
            f = min(1.0, max(0.0, ((pos[0] - ax) * dx + (pos[1] - ay) * dy) / (length * length)))
            gap = math.dist(pos, (ax + f * dx, ay + f * dy))
            starts.append((gap, a, b, f, length, w))
    if not starts:
        raise CallPlanError("출발에 사용할 활성 그래프 간선이 없습니다.")

    min_gap = min(s[0] for s in starts)
    rejoin_limit = CALL_SNAP_M + min(max(0.0, xy_tol), START_LIMIT_M)
    allow_off_rejoin = can_rotate
    if min_gap > (rejoin_limit if allow_off_rejoin else START_LIMIT_M):
        return snap_info, []

    joins = []
    for gap, a, b, f, length, w in starts:
        if gap > (rejoin_limit if (allow_off_rejoin and min_gap > START_LIMIT_M) else min_gap + 0.03):
            continue
        ax, ay = g.nodes[a].x, g.nodes[a].y
        bx, by = g.nodes[b].x, g.nodes[b].y
        join_at = min(1.0, f + 2.0 * gap / length)
        fracs = (join_at, f) if (allow_off_rejoin and min_gap > START_LIMIT_M and join_at != f) else (join_at,)
        for frac in fracs:
            join = (ax + frac * (bx - ax), ay + frac * (by - ay))
            if min_gap > START_LIMIT_M and (math.dist(pos, join) > rejoin_limit or (occ_map and not occ_map.line_is_free(pos, join))):
                continue
            joins.append((gap, a, b, f, w, frac, join))

    candidates: list[dict] = []
    for gap, a, b, f, w, join_at, join in joins:
        edge_dir = g.edge_heading(a, b)
        if not can_rotate and abs(math.remainder(edge_dir - heading, math.tau)) > HEADING_LIMIT_RAD:
            continue
        route_opts: list[tuple[float, list[str]]] = []
        if {a, b} == {ta, tb}:
            tf = tt if (a, b) == (ta, tb) else 1.0 - tt
            if tf >= join_at - 1e-6:
                route_opts.append((w * max(0.0, tf - f), []))
        for entry in (ta, tb):
            sub = (
                g.astar(b, entry, profile=profile)
                if can_rotate
                else g.astar(b, entry, profile=profile, prev_node=a if b != entry else None)
            )
            if not sub:
                continue
            if not can_rotate:
                full_nodes = [a] + sub
                other = tb if entry == ta else ta
                if len(full_nodes) >= 2 and full_nodes[-2] != other:
                    if not g.turn_allowed(full_nodes[-2], entry, other, profile):
                        continue
            ef = tt if entry == ta else 1.0 - tt
            edge_w = g.adj[ta].get(tb, g.adj[tb].get(ta, 0.0))
            route_opts.append((w * (1.0 - f) + g.path_length(sub) + edge_w * ef, sub))

        for cost, ids in route_opts:
            mid_coords = [(g.nodes[n].x, g.nodes[n].y) for n in ids]
            base_chain = [pos]
            if math.dist(pos, join) >= 0.04:
                base_chain.append(join)
            for mc in mid_coords:
                if math.dist(base_chain[-1], mc) >= 0.04:
                    base_chain.append(mc)
            if math.dist(base_chain[-1], snap) >= 0.015:
                raw_snapped = [*base_chain, snap]
            else:
                raw_snapped = [*base_chain[:-1], snap] if len(base_chain) >= 2 else [pos, snap]
            raw_direct = [*raw_snapped, target] if snap_gap > 0.015 else raw_snapped

            if not can_rotate:
                ok_snap, pts_snap = _basket_path_quality_ok(g, profile, raw_snapped, heading, min_runup=min_runup)
                if not ok_snap:
                    continue
                ok_dir, pts_dir = (_basket_path_quality_ok(g, profile, raw_direct, heading, min_runup=min_runup) if snap_gap > 0.01 else (True, pts_snap))
            else:
                pts_snap, _, _, _ = fillet_points_with_stats(raw_snapped, radius=0.18, step=0.02)
                ok_dir = True
                pts_dir, _, _, _ = (fillet_points_with_stats(raw_direct, radius=0.18, step=0.02) if snap_gap > 0.01 else (pts_snap, 0, 0, 0))
                if len(pts_snap) < 2:
                    continue

            traversed = [a] + (ids if ids else [b])
            for end_n in (ta, tb):
                if end_n not in traversed[-2:]:
                    traversed.append(end_n)
            candidates.append({
                "cost": cost + (math.dist(pos, join) if min_gap > START_LIMIT_M else 0.0),
                "start_edge": (a, b),
                "start_gap": gap,
                "ids": traversed,
                "snap_points": pts_snap,
                "direct_points": pts_dir if ok_dir else None,
                "direct_quality_ok": ok_dir,
            })

    candidates.sort(key=lambda c: c["cost"])
    return snap_info, candidates


def plan_straight_back(
    start_pose: tuple[float, float, float],
    target: tuple[float, float],
    occ_map: OccupancyMap1cm | None,
    cfg: dict,
) -> MotionLeg | None:
    """목적지가 같은 직선 위 바로 뒤에 있으면 거기까지 곧게 후진하는 구간. 검증을 통과하지 못하면 None."""
    pos, heading = start_pose[:2], start_pose[2]
    dx, dy = target[0] - pos[0], target[1] - pos[1]
    back = -(dx * math.cos(heading) + dy * math.sin(heading))
    side = abs(-dx * math.sin(heading) + dy * math.cos(heading))
    if not float(cfg["xy_tol"]) < back <= STRAIGHT_BACK_MAX_M or side > STRAIGHT_BACK_SIDE_M:
        return None
    pts = sample_line(pos, target, 0.02)
    poses = poses_from_points(pts, reverse=True)
    if occ_map is not None:
        try:
            occ_map.check_static_poses(poses, cfg["footprint"], padding=float(cfg.get("footprint_padding", 0.005)))
        except ValueError:
            return None
    rep = replay_rpp(poses, start_pose=start_pose, cfg=cfg, occ_map=occ_map, reverse_mode=True)
    if not rep.ok or rep.sign_flips > 0:
        return None
    return MotionLeg("escape", True, [], pts, poses, back, rep)


def _plan_reverse_escape(
    g: NavGraph,
    profile: str,
    start_pose: tuple[float, float, float],
    target: tuple[float, float],
    occ_map: OccupancyMap1cm | None,
    cfg: dict,
    *,
    blocked_nodes: set[str] | None = None,
) -> tuple[MotionLeg, tuple[float, str, str, float, tuple[float, float]], list[dict]] | None:
    """바구니형이 현재 방향에서 전진 경로가 없을 때, 급회전 없이(r_eff >= 6.8cm, RPP 부호 반전 0) 후진 탈출 후 전진 후보를 찾는다."""
    blocked = blocked_nodes or set()
    pos = (start_pose[0], start_pose[1])
    heading = start_pose[2]
    motion = math.remainder(heading + math.pi, math.tau)
    padding = float(cfg.get("footprint_padding", 0.005))

    starts: list[tuple[float, str, str, float, float]] = []
    for a, nbrs in g.adj.items():
        ax, ay = g.nodes[a].x, g.nodes[a].y
        for b in nbrs:
            if not g.edge_allowed(a, b, profile):
                continue
            bx, by = g.nodes[b].x, g.nodes[b].y
            dx, dy = bx - ax, by - ay
            length = math.hypot(dx, dy)
            if length == 0:
                continue
            f = min(1.0, max(0.0, ((pos[0] - ax) * dx + (pos[1] - ay) * dy) / (length * length)))
            gap = math.dist(pos, (ax + f * dx, ay + f * dy))
            starts.append((gap, a, b, f, length))
    if not starts:
        return None
    min_gap = min(s[0] for s in starts)
    if min_gap > CALL_SNAP_M + 0.04:
        return None

    options: list[tuple[float, MotionLeg, tuple, list[dict]]] = []

    # (A) 현재 간선을 따라 곧게 후진 (교차점 앞 runup 확보)
    for back in (0.25, 0.35, 0.50):
        stop_xy = (pos[0] - back * math.cos(heading), pos[1] - back * math.sin(heading))
        near = min(
            math.dist(
                stop_xy,
                (
                    g.nodes[a].x + min(1.0, max(0.0, ((stop_xy[0] - g.nodes[a].x) * (g.nodes[b].x - g.nodes[a].x) + (stop_xy[1] - g.nodes[a].y) * (g.nodes[b].y - g.nodes[a].y)) / max(1e-9, l * l))) * (g.nodes[b].x - g.nodes[a].x),
                    g.nodes[a].y + min(1.0, max(0.0, ((stop_xy[0] - g.nodes[a].x) * (g.nodes[b].x - g.nodes[a].x) + (stop_xy[1] - g.nodes[a].y) * (g.nodes[b].y - g.nodes[a].y)) / max(1e-9, l * l))) * (g.nodes[b].y - g.nodes[a].y),
                ),
            )
            for _, a, b, _, l in starts
        )
        if near > 0.03:
            continue
        pts = sample_line(pos, stop_xy, 0.02)
        poses = poses_from_points(pts, reverse=True)
        if occ_map is not None:
            try:
                occ_map.check_static_poses(poses, cfg["footprint"], padding=padding)
            except ValueError:
                continue
        rep = replay_rpp(poses, start_pose=start_pose, cfg=cfg, occ_map=occ_map, reverse_mode=True)
        if not rep.ok or rep.sign_flips > 0:
            continue
        snap_info, fwd_cands = _build_forward_candidates(
            g, profile, rep.final_pose, target, occ_map, cfg, min_runup=max(0.08, TURN_RUNUP_M - float(cfg["xy_tol"]) - 0.01)
        )
        valid_r = max(0.10, float(cfg["xy_tol"]))
        fwd_cands = [
            fc for fc in fwd_cands
            if single_goal_approach(fc["snap_points"], valid_r)
            or (fc["direct_points"] is not None and single_goal_approach(fc["direct_points"], valid_r))
        ]
        if fwd_cands:
            leg = MotionLeg("escape", True, [], pts, poses, back, rep)
            options.append((2.0 * back + fwd_cands[0]["cost"], leg, snap_info, fwd_cands))

    # (B) 그래프 노드를 거슬러 후진한 뒤 옆 간선으로 부드럽게 꺾어 방향 전환
    seeds: list[tuple[str | tuple[str, str], tuple[float, float], str | None]] = []
    seen_nodes: set[str] = set()
    for gap, a, b, f, length in starts:
        if gap > min_gap + 0.04:
            continue
        on_graph = gap <= 0.03 and 0.0 < f < 1.0
        for n0, p in ((a, b), (b, a)):
            if n0 not in seen_nodes:
                seen_nodes.add(n0)
                seeds.append((n0, (g.nodes[n0].x, g.nodes[n0].y), p if on_graph else None))
        if not on_graph and 0.0 < f < 1.0:
            ax, ay = g.nodes[a].x, g.nodes[a].y
            bx, by = g.nodes[b].x, g.nodes[b].y
            # 수선의 발뿐 아니라 후진 방향 쪽으로 살짝 진행한 완만한 합류점도 시드로 추가 (10:45 143° 급꺾임 방지)
            for shift in (0.0, 0.12, -0.12):
                fs = min(0.95, max(0.05, f + shift / max(length, 0.1)))
                seeds.append(((a, b), (ax + fs * (bx - ax), ay + fs * (by - ay)), None))

    def seed_xy(item_id, fallback_xy=None):
        if isinstance(item_id, str):
            return (g.nodes[item_id].x, g.nodes[item_id].y)
        return fallback_xy

    chains: list[tuple[list, list[tuple[float, float]], str | None, float]] = []
    for n0, xy0, prev0 in seeds:
        d0 = math.dist(pos, xy0)
        if d0 > ESCAPE_MAX_M:
            continue
        if d0 > 0.03 and abs(math.remainder(math.atan2(xy0[1] - pos[1], xy0[0] - pos[0]) - motion, math.tau)) > HEADING_LIMIT_RAD:
            continue
        stack = [([n0], [xy0], prev0, d0)]
        while stack:
            seq, seq_xy, prev, dist = stack.pop()
            chains.append((seq, seq_xy, prev, dist))
            if len(seq) >= ESCAPE_MAX_NODES:
                continue
            cur = seq[-1]
            nbr_list = (
                [(nb, (g.nodes[nb].x, g.nodes[nb].y)) for nb in g.adj.get(cur, {}) if g.edge_allowed(cur, nb, profile)]
                if isinstance(cur, str)
                else [(cur[0], (g.nodes[cur[0]].x, g.nodes[cur[0]].y)), (cur[1], (g.nodes[cur[1]].x, g.nodes[cur[1]].y))]
            )
            for m, m_xy in nbr_list:
                if m == prev or m in seq or m in blocked:
                    continue
                if isinstance(cur, str) and isinstance(prev, str) and not g.turn_allowed(m, cur, prev, profile):
                    continue
                step = math.dist(seq_xy[-1], m_xy)
                if dist + step <= ESCAPE_MAX_M:
                    stack.append((seq + [m], seq_xy + [m_xy], cur if isinstance(cur, str) else None, dist + step))

    for seq, seq_xy, prev, dist in chains:
        cur = seq[-1]
        cur_xy = seq_xy[-1]
        nbr_list = (
            [(c, (g.nodes[c].x, g.nodes[c].y)) for c in g.adj.get(cur, {}) if g.edge_allowed(cur, c, profile)]
            if isinstance(cur, str)
            else [(cur[0], (g.nodes[cur[0]].x, g.nodes[cur[0]].y)), (cur[1], (g.nodes[cur[1]].x, g.nodes[cur[1]].y))]
        )
        for c, c_xy in nbr_list:
            if c == prev or c in seq or c in blocked:
                continue
            if isinstance(cur, str) and isinstance(prev, str) and not g.turn_allowed(c, cur, prev, profile):
                continue
            wc = math.dist(cur_xy, c_xy)
            if wc < 0.05:
                continue
            back = min(ESCAPE_BACK_M, 0.5 * wc) if isinstance(cur, str) else min(ESCAPE_BACK_M, max(0.0, wc - 0.02))
            if back < ESCAPE_MIN_BACK_M or dist + back > ESCAPE_MAX_M:
                continue
            ux, uy = (c_xy[0] - cur_xy[0]) / wc, (c_xy[1] - cur_xy[1]) / wc
            stop_xy = (cur_xy[0] + back * ux, cur_xy[1] + back * uy)
            raw_pts = [pos]
            for q in [*seq_xy, stop_xy]:
                if math.dist(q, raw_pts[-1]) > 1e-3:
                    raw_pts.append(q)
            if len(raw_pts) < 2:
                continue

            # 핵심(10:45 교훈): 115° 초과 급꺾임 및 r_eff < 11cm 커스프 후진 후보 원천 차단
            pts, min_r, max_turn, max_dyaw = fillet_points_with_stats(raw_pts, radius=0.18, step=0.02)
            if len(pts) < 2 or max_turn > MAX_BASKET_CORNER_RAD or min_r < MIN_BASKET_FILLET_R or max_dyaw > MAX_BASKET_STEP_DYAW:
                continue
            first_back_dir = math.atan2(pts[1][1] - pts[0][1], pts[1][0] - pts[0][0])
            if abs(math.remainder(first_back_dir - motion, math.tau)) > HEADING_LIMIT_RAD:
                continue

            rev_poses = poses_from_points(pts, reverse=True)
            if occ_map is not None:
                try:
                    occ_map.check_static_poses(rev_poses, cfg["footprint"], padding=padding)
                except ValueError:
                    continue

            rep = replay_rpp(rev_poses, start_pose=start_pose, cfg=cfg, occ_map=occ_map, reverse_mode=True)
            if not rep.ok or rep.sign_flips > 0:
                continue

            snap_info, fwd_cands = _build_forward_candidates(
                g, profile, rep.final_pose, target, occ_map, cfg, min_runup=max(0.08, TURN_RUNUP_M - float(cfg["xy_tol"]) - 0.01)
            )
            valid_r = max(0.10, float(cfg["xy_tol"]))
            fwd_cands = [
                fc for fc in fwd_cands
                if single_goal_approach(fc["snap_points"], valid_r)
                or (fc["direct_points"] is not None and single_goal_approach(fc["direct_points"], valid_r))
            ]
            if not fwd_cands:
                continue
            length_back = sum(math.dist(u, v) for u, v in zip(pts, pts[1:]))
            trav_nodes = [n for n in seq if isinstance(n, str)] + ([c] if isinstance(c, str) else [])
            leg = MotionLeg("escape", True, trav_nodes, pts, rev_poses, length_back, rep)
            options.append((2.0 * length_back + fwd_cands[0]["cost"], leg, snap_info, fwd_cands))

    if not options:
        return None
    # 짧은 직선 후진(A)은 바구니가 옆으로 휘지 않으므로 곡선 후진(B)보다 먼저 쓴다.
    # 단, 그 뒤의 전진 길을 다른 로봇이 막고 있으면 막히지 않은 후보가 먼저다.
    _, best_leg, best_snap, best_fwd = min(
        options, key=lambda o: (bool(blocked & set(o[3][0]["ids"])), bool(o[1].nodes), o[0])
    )
    return best_leg, best_snap, best_fwd


def _select_validated_forward_leg(
    g: NavGraph,
    profile: str,
    plan_pose: tuple[float, float, float],
    snap_info: tuple[float, str, str, float, tuple[float, float]],
    candidates: list[dict],
    occ_map: OccupancyMap1cm | None,
    rcfg: dict,
    *,
    allow_already_at_snap: bool = True,
) -> tuple[MotionLeg | None, list[tuple[float, float]] | None, str, str | None, str | None, bool]:
    """후보 경로들에 대해 정적 외형 검사 + RPP 제어기 재생 + 도착 자세 후진 복귀 가능성을 검증해 최적 전진 구간을 고른다."""
    can_rotate = bool(rcfg["rotate"]) and not bool(rcfg["reverse"])
    padding = float(rcfg.get("footprint_padding", 0.005))
    xy_tol = float(rcfg["xy_tol"])
    snap_gap, _, _, _, snap = snap_info

    chosen_leg: MotionLeg | None = None
    chosen_entry: list[tuple[float, float]] | None = None
    stop_mode = "CALL_ARRIVED"
    wait_reason: str | None = None
    first_direct_fail_reason: str | None = None

    for cand in candidates:
        # (A) 클릭 지점까지 직접 진입 가능한지 먼저 시험
        if snap_gap <= 0.01:
            pts = cand["snap_points"]
            if single_goal_approach(pts, max(0.10, xy_tol)):
                poses = poses_from_points(pts, reverse=False)
                static_ok = True
                if occ_map is not None:
                    try:
                        occ_map.check_static_poses(poses, rcfg["footprint"], padding=padding)
                    except ValueError:
                        static_ok = False
                if static_ok:
                    rep = replay_rpp(poses, start_pose=plan_pose, cfg=rcfg, occ_map=occ_map, reverse_mode=False)
                    if rep.ok and rep.sign_flips == 0:
                        length = sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
                        chosen_leg = MotionLeg("forward", False, cand["ids"], pts, poses, length, rep)
                        stop_mode = "CALL_ARRIVED"
                        break
        else:
            direct_fail: str | None = None
            if not can_rotate and snap_gap <= CALL_TAIL_MIN_M:
                direct_fail = f"그래프에서 {snap_gap * 100:.1f}cm(10cm 이하) 짧은 진입 구간은 바구니형 방향 정렬/후진 합류 불가"
            elif not cand["direct_quality_ok"] or cand["direct_points"] is None:
                direct_fail = "클릭 지점 진입 구간의 급격한 회전 곡률로 추종 불가"
            else:
                d_pts = cand["direct_points"]
                if not single_goal_approach(d_pts, max(0.10, xy_tol)):
                    direct_fail = "클릭 지점 진입 경로가 도착 반경에 조기 재접근함"
                else:
                    d_poses = poses_from_points(d_pts, reverse=False)
                    if occ_map is not None:
                        try:
                            occ_map.check_static_poses(d_poses, rcfg["footprint"], padding=padding)
                        except ValueError as exc:
                            direct_fail = f"찍은 지점까지 진입할 차체 공간 부족 ({exc})"
                    if direct_fail is None:
                        rep_dir = replay_rpp(d_poses, start_pose=plan_pose, cfg=rcfg, occ_map=occ_map, reverse_mode=False)
                        if not rep_dir.ok and rep_dir.code == 105 and not can_rotate and rep_dir.trajectory:
                            xy_hit = next(
                                (p for p in rep_dir.trajectory if math.hypot(d_poses[-1][0] - p[0], d_poses[-1][1] - p[1]) <= xy_tol),
                                None,
                            )
                            if xy_hit is not None and abs(math.remainder(xy_hit[2] - d_poses[-1][2], math.tau)) <= math.radians(25.0):
                                adjusted_poses = [*d_poses[:-1], (d_poses[-1][0], d_poses[-1][1], xy_hit[2])]
                                rep_adj = replay_rpp(adjusted_poses, start_pose=plan_pose, cfg=rcfg, occ_map=occ_map, reverse_mode=False)
                                if rep_adj.ok and rep_adj.sign_flips == 0:
                                    d_poses = adjusted_poses
                                    rep_dir = rep_adj
                        if not rep_dir.ok or rep_dir.sign_flips > 0:
                            direct_fail = f"클릭 지점 진입 제어기 재생 미통과 ({rep_dir.reason})"
                        elif can_rotate:
                            rot_ok = occ_map is None or occ_map.rotation_is_clear(
                                rep_dir.final_pose[0], rep_dir.final_pose[1], rcfg["footprint"], padding=padding
                            )
                            ret_ok = call_pocket_retreat_basic(g, profile, rep_dir.final_pose, occ_map, rcfg) is not None
                            if not rot_ok and not ret_ok and snap_gap + xy_tol > START_LIMIT_M:
                                direct_fail = "찍은 지점에서 회전 공간이 부족하고 직선 후진 복귀도 불가"
                            else:
                                length = sum(math.dist(a, b) for a, b in zip(d_pts, d_pts[1:]))
                                chosen_leg = MotionLeg("forward", False, cand["ids"], d_pts, d_poses, length, rep_dir)
                                stop_mode = "CALL_ARRIVED"
                                break
                        else:
                            room_ok = occ_map is None or (
                                occ_map.pocket_has_room(d_poses[-1], rcfg["footprint"], margin=CALL_POCKET_MARGIN_M)
                                and occ_map.pocket_has_room(rep_dir.final_pose, rcfg["footprint"], margin=CALL_POCKET_MARGIN_M)
                            )
                            retrace_pts = (
                                verify_basket_entry_retrace(g, profile, d_pts, rep_dir.final_pose, occ_map, rcfg)
                                if room_ok
                                else None
                            )
                            if room_ok and retrace_pts is not None:
                                length = sum(math.dist(a, b) for a, b in zip(d_pts, d_pts[1:]))
                                chosen_leg = MotionLeg("forward", False, cand["ids"], d_pts, d_poses, length, rep_dir)
                                chosen_entry = retrace_pts
                                stop_mode = "CALL_ARRIVED"
                                break
                            if not room_ok:
                                direct_fail = f"찍은 지점 정차 자세에서 벽 여유 {CALL_POCKET_MARGIN_M * 100:g}cm 미만"
                            else:
                                direct_fail = "찍은 지점 정차 자세에서 그래프 후진 복귀 경로 미확인"

            if first_direct_fail_reason is None and direct_fail is not None:
                first_direct_fail_reason = direct_fail

            # (B) 직접 진입이 안전하지 않으면 그래프 연결선 위 투영점(snap) 대기 경로 검증
            s_pts = cand["snap_points"]
            if allow_already_at_snap and math.dist((plan_pose[0], plan_pose[1]), snap) <= xy_tol:
                pose_ok = occ_map is None or occ_map.pose_is_free(
                    plan_pose[0], plan_pose[1], plan_pose[2], pad_footprint(rcfg["footprint"], padding)
                )[0]
                if pose_ok:
                    wait_reason = direct_fail or first_direct_fail_reason or "그래프 연결선에서 대기"
                    return None, None, "GRAPH_WAIT", wait_reason, first_direct_fail_reason, True

            if not single_goal_approach(s_pts, max(0.10, xy_tol)):
                continue
            s_poses = poses_from_points(s_pts, reverse=False)
            if occ_map is not None:
                try:
                    occ_map.check_static_poses(s_poses, rcfg["footprint"], padding=padding)
                except ValueError:
                    continue
            rep_snap = replay_rpp(s_poses, start_pose=plan_pose, cfg=rcfg, occ_map=occ_map, reverse_mode=False)
            if rep_snap.ok and rep_snap.sign_flips == 0:
                length = sum(math.dist(a, b) for a, b in zip(s_pts, s_pts[1:]))
                chosen_leg = MotionLeg("forward", False, cand["ids"], s_pts, s_poses, length, rep_snap)
                stop_mode = "GRAPH_WAIT"
                wait_reason = direct_fail or first_direct_fail_reason or "그래프 연결선에서 대기"
                break

    return chosen_leg, chosen_entry, stop_mode, wait_reason, first_direct_fail_reason, False


def plan_free_call(
    g: NavGraph,
    robot_id: int,
    start_pose: tuple[float, float, float],
    target_xy: tuple[float, float],
    occ_map: OccupancyMap1cm | None = None,
    cfg: dict | None = None,
    prev_entry_points: list[tuple[float, float]] | None = None,
    graph_data: dict | None = None,
) -> CallPlan:
    """현재 로봇 자세에서 자유 좌표 target_xy 호출을 검증하고 (필요 시 후진 복귀/탈출 + 전진 또는 그래프 대기) 계획을 반환한다."""
    profile = g.profile_of(robot_id)
    rcfg = dict(default_cfg_for_profile(profile, robot_id, graph_data))
    if cfg:
        rcfg.update(cfg)
    can_rotate = bool(rcfg["rotate"]) and not bool(rcfg["reverse"])
    padding = float(rcfg.get("footprint_padding", 0.005))
    xy_tol = float(rcfg["xy_tol"])

    cur_pose = (float(start_pose[0]), float(start_pose[1]), float(start_pose[2]))
    target = (float(target_xy[0]), float(target_xy[1]))

    if math.dist((cur_pose[0], cur_pose[1]), target) < CALL_MIN_TRAVEL_M:
        # 이미 목표 근처인지 또는 그래프 대기 지점인지 확인을 위해 snap 먼저 조회
        snap_gap, ta, tb, _, snap = snap_to_graph(g, profile, target, occ_map)
        if not math.isinf(snap_gap) and math.dist((cur_pose[0], cur_pose[1]), snap) <= xy_tol:
            anchor = ta if math.dist(snap, (g.nodes[ta].x, g.nodes[ta].y)) <= math.dist(snap, (g.nodes[tb].x, g.nodes[tb].y)) else tb
            return CallPlan(
                robot_id=robot_id,
                profile=profile,
                requested_xy=target,
                planned_xy=(cur_pose[0], cur_pose[1]),
                planned_yaw=cur_pose[2],
                stop_mode="CALL_ARRIVED" if snap_gap <= xy_tol else "GRAPH_WAIT",
                graph_wait_reason=None if snap_gap <= xy_tol else "이미 그래프 대기 허용 범위 안에 정차 중",
                click_distance_m=math.dist((cur_pose[0], cur_pose[1]), target),
                no_move_needed=True,
                graph_nodes=[anchor],
                anchor_node=anchor,
                anchor_edge=(ta, tb),
                legs=[],
            )
        raise CallPlanError(f"호출 지점이 현재 위치에서 {math.dist((cur_pose[0], cur_pose[1]), target) * 100:.1f}cm로 너무 가깝습니다.")

    pre_legs: list[MotionLeg] = []
    plan_pose = cur_pose

    # 1) 이전 호출로 그래프 밖에 들어가 있는 경우: 저장된 진입 경로 후진 되짚기 우선 시도
    if not can_rotate and prev_entry_points:
        retrace_leg = basket_retrace_from_pose(prev_entry_points, cur_pose, occ_map, rcfg)
        if retrace_leg is not None and retrace_leg.replay is not None:
            pre_legs.append(retrace_leg)
            plan_pose = retrace_leg.replay.final_pose

    # 2) 현재 자세에서 전진 후보 탐색 및 정적 외형 + RPP 제어기 재생 검증
    snap_info, candidates = _build_forward_candidates(g, profile, plan_pose, target, occ_map, rcfg)
    chosen_leg: MotionLeg | None = None
    chosen_entry: list[tuple[float, float]] | None = None
    stop_mode = "CALL_ARRIVED"
    wait_reason: str | None = None
    first_direct_fail_reason: str | None = None
    already_at_snap = False

    if candidates:
        (
            chosen_leg,
            chosen_entry,
            stop_mode,
            wait_reason,
            first_direct_fail_reason,
            already_at_snap,
        ) = _select_validated_forward_leg(
            g, profile, plan_pose, snap_info, candidates, occ_map, rcfg, allow_already_at_snap=(not pre_legs)
        )

    # 3) 전진만으로 유효 경로가 없을 때(오목 주머니 내 제자리 회전 충돌 포함): 일반형 직선 후진 또는 바구니형 후진 탈출 시도
    if chosen_leg is None and not already_at_snap:
        if can_rotate:
            retreat_leg = call_pocket_retreat_basic(g, profile, plan_pose, occ_map, rcfg)
            if retreat_leg is not None:
                next_pose = retreat_leg.poses[-1]
                snap_info2, cands2 = _build_forward_candidates(g, profile, next_pose, target, occ_map, rcfg)
                if cands2:
                    leg2, entry2, mode2, wait2, fail2, _ = _select_validated_forward_leg(
                        g, profile, next_pose, snap_info2, cands2, occ_map, rcfg, allow_already_at_snap=False
                    )
                    if leg2 is not None:
                        pre_legs.append(retreat_leg)
                        plan_pose = next_pose
                        snap_info, candidates = snap_info2, cands2
                        chosen_leg, chosen_entry, stop_mode, wait_reason = leg2, entry2, mode2, wait2
                        first_direct_fail_reason = first_direct_fail_reason or fail2
        elif can_reverse(rcfg):
            esc = _plan_reverse_escape(g, profile, plan_pose, target, occ_map, rcfg)
            if esc is not None:
                esc_leg, snap_info2, cands2 = esc
                next_pose = esc_leg.replay.final_pose if esc_leg.replay else esc_leg.poses[-1]
                leg2, entry2, mode2, wait2, fail2, _ = _select_validated_forward_leg(
                    g, profile, next_pose, snap_info2, cands2, occ_map, rcfg, allow_already_at_snap=False
                )
                if leg2 is not None:
                    pre_legs.append(esc_leg)
                    plan_pose = next_pose
                    snap_info, candidates = snap_info2, cands2
                    chosen_leg, chosen_entry, stop_mode, wait_reason = leg2, entry2, mode2, wait2
                    first_direct_fail_reason = first_direct_fail_reason or fail2

    snap_gap, ta, tb, _, snap = snap_info
    anchor_node = ta if math.dist(snap, (g.nodes[ta].x, g.nodes[ta].y)) <= math.dist(snap, (g.nodes[tb].x, g.nodes[tb].y)) else tb

    # 이미 그래프 대기 지점 허용 반경 안에 안전하게 서 있고 최종 판정도 그래프 대기(또는 직접 진입 불가)인 경우 목표 전송 생략
    if (
        (already_at_snap or chosen_leg is None or stop_mode == "GRAPH_WAIT")
        and not prev_entry_points
        and snap_gap > 0.01
        and math.dist((cur_pose[0], cur_pose[1]), snap) <= xy_tol
    ):
        pose_ok = occ_map is None or occ_map.pose_is_free(
            cur_pose[0], cur_pose[1], cur_pose[2], pad_footprint(rcfg["footprint"], padding)
        )[0]
        if pose_ok and (chosen_leg is None or stop_mode == "GRAPH_WAIT"):
            return CallPlan(
                robot_id=robot_id,
                profile=profile,
                requested_xy=target,
                planned_xy=snap,
                planned_yaw=cur_pose[2],
                stop_mode="GRAPH_WAIT",
                graph_wait_reason=wait_reason or first_direct_fail_reason or "현재 그래프 대기 위치에서 클릭 지점으로 직접 진입 불가",
                click_distance_m=math.dist((cur_pose[0], cur_pose[1]), target),
                no_move_needed=True,
                graph_nodes=[anchor_node],
                anchor_node=anchor_node,
                anchor_edge=(ta, tb),
                legs=[],
                entry_points=None,
            )

    if chosen_leg is None:
        raise CallPlanError(
            first_direct_fail_reason
            or "현재 위치·방향에서 외형 및 회전 제약을 만족하는 호출 경로를 찾지 못했습니다 (후진 탈출 포함)."
        )

    all_legs = [*pre_legs, chosen_leg]
    planned_pose = chosen_leg.poses[-1]
    all_nodes: list[str] = []
    for lg in all_legs:
        for n in lg.nodes:
            if not all_nodes or all_nodes[-1] != n:
                all_nodes.append(n)
    if anchor_node not in all_nodes:
        all_nodes.append(anchor_node)

    return CallPlan(
        robot_id=robot_id,
        profile=profile,
        requested_xy=target,
        planned_xy=(planned_pose[0], planned_pose[1]),
        planned_yaw=planned_pose[2],
        stop_mode=stop_mode,
        graph_wait_reason=wait_reason,
        click_distance_m=math.dist((planned_pose[0], planned_pose[1]), target),
        no_move_needed=False,
        graph_nodes=all_nodes,
        anchor_node=anchor_node,
        anchor_edge=(ta, tb),
        legs=all_legs,
        entry_points=chosen_entry,
    )


def build_segment_poses(
    g: NavGraph,
    robot_id: int,
    node_seq: list[str],
    current_pose: tuple[float, float, float] | None = None,
    prev_node: tuple[str, float, float] | None = None,
) -> tuple[list[tuple[float, float, float]], bool]:
    """FM 예약 구간(node_seq)을 2cm 간격 (x, y, yaw) 경로점과 reverse 여부로 변환한다.
    바구니형 후진 주차(MATE2_PARK → MATE2_PC → MATE2_START) 구간이면 reverse=True 로 생성한다."""
    profile = g.profile_of(robot_id)
    rp_map = g.reverse_park.get(profile, {})
    full_seq = (
        [prev_node[0], *node_seq]
        if (prev_node is not None and prev_node[0] in g.nodes and (not node_seq or prev_node[0] != node_seq[0]))
        else list(node_seq)
    )
    is_rev = False
    for rp in rp_map.values():
        rev_list = rp.get("reverse_nodes", [])
        rev_set = set(rev_list)
        if len(full_seq) >= 2 and set(full_seq) <= rev_set and full_seq[-1] != rp.get("approach_node"):
            idx_a = rev_list.index(full_seq[0]) if full_seq[0] in rev_list else -1
            idx_b = rev_list.index(full_seq[-1]) if full_seq[-1] in rev_list else -1
            if idx_a >= 0 and idx_b > idx_a:
                is_rev = True
                break

    pts = [(g.nodes[n].x, g.nodes[n].y) for n in node_seq]
    if prev_node is not None and current_pose is not None:
        _, px, py = prev_node
        if math.hypot(current_pose[0] - px, current_pose[1] - py) > 0.02 and (
            math.hypot(current_pose[0] - pts[0][0], current_pose[1] - pts[0][1])
            > math.hypot(px - pts[0][0], py - pts[0][1]) - 0.01
        ):
            pts = [(px, py)] + pts
    if current_pose is not None and math.hypot(current_pose[0] - pts[0][0], current_pose[1] - pts[0][1]) > 0.03:
        pts = [(current_pose[0], current_pose[1])] + pts

    radius = 0.18 if profile == "CARRIER_210" else 0.14
    radii = None
    if not is_rev:
        pts, radii = shape_corners(g, profile, pts, radius)
    dense, _, _, _ = fillet_points_with_stats(pts, radius=radius, step=0.02, radii=radii)
    return poses_from_points(dense, reverse=is_rev), is_rev
