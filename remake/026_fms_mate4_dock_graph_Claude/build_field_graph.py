"""Convert the field survey to the FMS graph and replay directed movements with mate4 geometry."""

import argparse
from ast import literal_eval
from collections import Counter
import hashlib
from itertools import product
import json
import math
from pathlib import Path
from shutil import copy2
import sys
from tempfile import TemporaryDirectory

import numpy as np
import yaml
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parent
REFERENCE = ROOT / "Shared/Config/farm1cm"
OUTPUT = ROOT / "Shared/Config/farm1cm_field"
sys.path[:0] = [str(ROOT / "Servers/FM"), str(REFERENCE)]

from call_planner import build_segment_poses, default_cfg_for_profile, poses_from_points, sample_line
from navgraph import MAX_BASKET_TURN_RAD, STRAIGHT_RAD, load_testbed
from rpp_replay import OccupancyMap1cm, pad_footprint, replay_rpp
from to_fm_1cm import write_fms_graph

PROFILE = "CARRIER_210"
ROBOT = 4
EXTRA_PADDING = 0.008
SAMPLE_STEP = 0.005
# 구간이 끝날 때 남을 수 있는 오차. 이 자세에서 출발해도 코너를 통과해야 한다.
DISTURBANCES = [(d, math.radians(a)) for d, a in product((-.02, 0, .02), (-6, 0, 6)) if d or a]
# 회전 속도 상한 0.40 rad/s, 코너 속도 0.04 m/s 에서 실제로 돌 수 있는 반경은 10cm 안팎이다.
CORNER_RADII = (.07, .08, .10, .12, .15, .18)
CORNER_PUSH_IN = (-.04, -.02, 0, .02, .04, .06)
CORNER_PUSH_OUT = (-.04, -.02, 0, .02, .04)
CHARGER_NODES = {"MATE2_START", "MATE2_PC", "MATE2_PARK", "MATE3_START"}   # 주차 동작은 reverse_park 가 따로 맡는다
PARK = ("MATE2_PARK", "MATE2_PC", "MATE2_START")
SURVEY_IDS = {
    "G_S1": "F1W", "G_M1": "F1M", "G_N1": "F1E",
    "G_S2": "F2W", "G_M2": "F2M", "G_N2": "F2E",
    "G_S3": "F3W", "G_M3": "F3M", "G_N3": "F3E",
    "M_S": "R1", "M_B": "R2", "M_A": "R3", "H_M": "R4",
    "R_N": "R7", "R8": "R8", "R_S": "R9",
    "B_W": "T1", "B_C": "W2", "B_E": "WB", "A_W": "T2", "A_C": "E2", "A_E": "EB",
    "I_W": "TM", "I_C": "M1", "I_E": "MB",
    # 026: 선반 칸 접근 노드 (운전팀 W1·W3·E1·E3). 칸 도킹은 로봇의 dock.py 가 맡는다
    "B_1": "W1", "B_3": "W3", "A_1": "E1", "A_3": "E3",
}
# 026: 통로 간선을 접근 노드로 나눈다 (기존 간선 → 새 노드 순서)
AISLE_SPLITS = {("B_W", "B_C"): ["B_W", "B_1", "B_C"], ("B_C", "B_E"): ["B_C", "B_3", "B_E"],
                ("A_W", "A_C"): ["A_W", "A_1", "A_C"], ("A_C", "A_E"): ["A_C", "A_3", "A_E"]}
SURVEY_TO_FMS = {"W1": "B_1", "W2": "B_C", "W3": "B_3", "E1": "A_1", "E2": "A_C", "E3": "A_3"}
BAYS_FILE = ROOT / "mate4/feat/dock/bays_024.yaml"

# Metre offsets selected on the measured grid to allow the padded chassis in both headings.
OFFSETS = {
    "R_N": (-.05, 0), "R_S": (-.03, .04), "M_S": (.01, .06),
    "G_N1": (.03, 0), "G_N3": (-.02, -.01), "G_S1": (0, .03),
    "G_S2": (0, .02), "G_S3": (-.05, .03),
    "A_E": (-.04, 0), "I_W": (.04, 0), "I_E": (-.03, 0), "B_E": (-.03, 0),
}

CONTROL_KEYS = {
    "v": "desired_linear_vel", "look_scaled": "use_velocity_scaled_lookahead_dist",
    "look_dist": "lookahead_dist", "look_min": "min_lookahead_dist", "look_max": "max_lookahead_dist",
    "look_time": "lookahead_time", "search": "max_robot_pose_search_dist",
    "reverse": "allow_reversing", "rotate": "use_rotate_to_heading", "collision_check": "use_collision_detection",
    "regulated": "use_regulated_linear_velocity_scaling", "reg_radius": "regulated_linear_scaling_min_radius",
    "reg_min": "regulated_linear_scaling_min_speed", "approach": "approach_velocity_scaling_dist",
    "approach_min": "min_approach_linear_velocity", "max_ang_accel": "max_angular_accel",
}


def robot_config(data):
    params = yaml.safe_load((ROOT / "mate4/feat/SECOND_B_mate4.yaml").read_text())
    costmap = params["local_costmap"]["local_costmap"]["ros__parameters"]
    controller = params["controller_server"]["ros__parameters"]
    rpp = controller["FollowPath"]
    goal = controller["general_goal_checker"]
    progress = controller["progress_checker"]
    back, back_goal = controller["FollowPathReverse"], controller["reverse_goal_checker"]
    smoother = params["velocity_smoother"]["ros__parameters"]
    cfg = default_cfg_for_profile(PROFILE, ROBOT, data)
    cfg.update({name: rpp[key] for name, key in CONTROL_KEYS.items() if key in rpp})
    cfg["rev"] = {name: back[key] for name, key in CONTROL_KEYS.items() if key in back}
    cfg["rev"].update(xy_tol=back_goal["xy_goal_tolerance"], yaw_tol=back_goal["yaw_goal_tolerance"])
    cfg.update(w_max=smoother["max_velocity"][2], max_lin_accel=smoother["max_accel"][0])
    cfg.update(footprint=literal_eval(costmap["footprint"]), footprint_padding=costmap["footprint_padding"],
               xy_tol=goal["xy_goal_tolerance"], yaw_tol=goal["yaw_goal_tolerance"],
               progress_time=progress["movement_time_allowance"], progress_radius=progress["required_movement_radius"])
    return cfg


def survey_points(survey, meta):
    if survey["frame"] != "floor" or survey["map"]["origin"] != meta["origin"][:2]:
        raise ValueError("Survey must be in the farm floor frame with the recorded map origin")
    if survey["map"]["resolution"] != meta["resolution_m"]:
        raise ValueError("Survey and FMS grid resolution differ")
    return {name: tuple(round(value + origin, 3) for value, origin in zip(xy, meta["origin"]))
            for name, xy in survey["nodes"].items()}


def add_shelves(data, survey, origin):
    """026: 선반 칸 14개를 dock 노드로 넣는다. 관제는 접근 노드까지 그래프로 가고, 칸 안팎은 로봇 dock.py 가 움직인다."""
    nodes, roles = data["nodes"], data["node_roles"]
    bays = yaml.safe_load(BAYS_FILE.read_text())["bays"]
    for old, chain in AISLE_SPLITS.items():
        zone = next(z for z in data["zones"].values() if list(old) in z["edges"] or list(old[::-1]) in z["edges"])
        for edges in (data["edges"], zone["edges"]):
            edges[:] = [e for e in edges if set(e) != set(old)]
            edges.extend([list(p) for p in zip(chain, chain[1:])])
        for n in chain[1:-1]:
            roles[n] = ["aisle", "shelf_approach"]
            if n not in zone["nodes"]:
                zone["nodes"].append(n)
    docks = data.setdefault("docks", [])
    for slot, info in survey["slots"].items():
        if slot not in bays:
            continue                                    # 충전 칸 C1~C4 는 024 후진 주차 + 충전 V 도킹이 맡는다
        approach = SURVEY_TO_FMS[info["approach"]]
        nodes[slot] = [round(info["x"] + origin[0], 3), round(info["y"] + origin[1], 3)]
        roles[slot] = ["shelf"]
        docks.append(slot)
        zone = next(z for z in data["zones"].values() if approach in z["nodes"])
        zone["nodes"].append(slot)
        for edges in (data["edges"], zone["edges"]):
            edges.append([approach, slot])
        yaw = round(bays[slot]["open_yaw"], 4)          # 도킹했을 때 로봇 앞 = 칸이 열린 쪽
        data["locations"].append({"id": slot, "name": f"선반 {slot}", "uses": ["load"],
                                  "x": nodes[slot][0], "y": nodes[slot][1], "yaw": yaw})
    data.setdefault("no_shadow", [])


def align_graph(data, points, occ, survey=None):
    nodes = data["nodes"]
    for name, source_id in SURVEY_IDS.items():
        delta = OFFSETS.get(name, (0, 0))
        nodes[name] = [round(p + d, 3) for p, d in zip(points[source_id], delta)]
    data["node_roles"]["R8"] = ["aisle"]
    zone = data["zones"]["outer_east_south"]
    zone["nodes"].append("R8")
    for edges in (data["edges"], zone["edges"]):
        edges[:] = [edge for edge in edges if set(edge) != {"R_N", "R_S"}]
        edges.extend([["R_N", "R8"], ["R8", "R_S"]])
    for loc in data["locations"]:
        loc["x"], loc["y"] = nodes[loc.get("node", loc["id"])]
    if survey is not None:
        add_shelves(data, survey, data["map_meta"]["origin"])

    row, col = np.nonzero(occ.grid != 0)
    occupied = np.column_stack((occ.origin_x + (col + .5) * occ.resolution,
                                occ.origin_y + (row + .5) * occ.resolution))
    tree = cKDTree(occupied)
    half_diagonal = occ.resolution / math.sqrt(2)
    data["clearance_cm"] = {nid: round(max(0, tree.query(xy)[0] - half_diagonal) * 100, 1)
                            for nid, xy in nodes.items()}
    data["edge_clearance_cm"] = {}
    for a, b in data["edges"] + data["oneway"]:
        distance = min(tree.query(sample_line(nodes[a], nodes[b], .005))[0])
        margin = round(max(0, distance - half_diagonal) * 100, 1)
        data["edge_clearance_cm"][f"{a}:{b}"] = margin
        if [a, b] in data["edges"]:
            data["edge_clearance_cm"][f"{b}:{a}"] = margin


def verify_motion(poses, initial, reverse, cfg, occ, extra=EXTRA_PADDING):
    padding = cfg["footprint_padding"] + extra
    try:
        occ.check_static_poses(poses, cfg["footprint"], padding=padding, sample_step=SAMPLE_STEP)
    except ValueError as exc:
        return f"계획 경로 여유 부족. {exc}"
    result = replay_rpp(poses, initial, cfg, occ, reverse_mode=reverse)
    if not result.ok:
        return result.reason
    try:
        occ.check_static_poses(result.trajectory, cfg["footprint"], padding=padding, sample_step=SAMPLE_STEP)
    except ValueError as exc:
        return f"주행 재생 여유 부족. {exc}"
    return None


def verify_route(graph, path, cfg, occ, extra=EXTRA_PADDING):
    anchor = graph.nodes[path[0]]
    initial = (anchor.x, anchor.y, graph.edge_heading(*path[:2]))
    poses, reverse = build_segment_poses(graph, ROBOT, list(path[1:]), initial, (anchor.id, anchor.x, anchor.y))
    if reverse:
        initial = (*initial[:2], poses[0][2])
    return verify_motion(poses, initial, reverse, cfg, occ, extra)


def load_graph(data):
    with TemporaryDirectory() as temp:
        file = Path(temp) / "graph.json"
        file.write_text(json.dumps(data))
        return load_testbed(file)[0]


def disturbed_passes(graph, path, cfg, occ):
    """a 노드에서 옆으로 2cm, 방향 6° 까지 어긋난 채 출발했을 때 (통과 수, 시험 수)."""
    a = graph.nodes[path[0]]
    heading = graph.edge_heading(*path[:2])
    passed = tried = 0
    for side, turn in DISTURBANCES:
        pose = (a.x - side * math.sin(heading), a.y + side * math.cos(heading), heading + turn)
        fp = pad_footprint(cfg["footprint"], cfg["footprint_padding"])
        if not occ.pose_is_free(*pose, fp)[0]:
            continue                # 출발 자세부터 벽에 닿는 조합은 코너와 무관하다
        poses, _ = build_segment_poses(graph, ROBOT, list(path[1:]), pose, (a.id, a.x, a.y))
        tried += 1
        passed += replay_rpp(poses, pose, cfg, occ).ok
    return passed, tried


def corner_margin(graph, path, cfg, occ):
    """계획과 재생이 모두 통과하는 추가 여유(mm). 기준 여유를 못 넘으면 -1."""
    best = -1
    for extra in (EXTRA_PADDING, .012, .016, .020, .030, .040):
        if verify_route(graph, path, cfg, occ, extra):
            break
        best = round(extra * 1000)
    return best


def tune_corners(data, cfg, occ):
    """막혔거나 외란에 약한 코너의 반경과 정점을 찾는다. 외란 조합을 모두 통과한 코너만 새로 연다."""
    graph = load_graph(data)
    profile = data["profiles"][PROFILE]
    table = graph.turn_geometry.setdefault(PROFILE, {})
    validated = {tuple(t) for t in profile["validated_turns"]}
    excluded = {tuple(t) for t in profile["excluded_turns"]}
    report = []
    for b in graph.nodes:
        around = [n for n in graph.adj[b] if graph.edge_allowed(n, b, PROFILE)]
        for a, c in product(around, around):
            turn = (a, b, c)
            if (a == c or b in CHARGER_NODES or c in CHARGER_NODES or graph.turn_angle(*turn) > MAX_BASKET_TURN_RAD
                    or any(graph.nodes[n].kind == "dock" for n in turn)):
                continue
            was_open = graph.turn_allowed(*turn, PROFILE)
            margin = corner_margin(graph, turn, cfg, occ)
            passed, tried = disturbed_passes(graph, turn, cfg, occ) if margin >= 0 else (0, 0)
            before = {"margin_mm": margin, "disturbed": [passed, tried]}
            chosen = None
            if margin < 0 or passed < tried:
                best = (passed if margin >= 0 else -1, margin)
                if graph.turn_angle(*turn) > STRAIGHT_RAD:
                    for option in product(CORNER_RADII, CORNER_PUSH_IN, CORNER_PUSH_OUT):
                        table[turn] = option
                        m = corner_margin(graph, turn, cfg, occ)
                        if m < 0:
                            continue
                        p, n = disturbed_passes(graph, turn, cfg, occ)
                        if (p, m) > best:
                            best, chosen, passed, tried, margin = (p, m), option, p, n, m
                table.pop(turn, None)
            solid = margin >= 0 and tried > 0 and passed == tried
            opened = solid and not was_open
            # 이미 쓰던 코너는 나아질 때만 바꾸고, 막혀 있던 코너는 외란까지 모두 통과할 때만 연다
            if chosen and (was_open or opened):
                table[turn] = chosen
            if opened:
                excluded.discard(turn)
                validated.add(turn)
            if chosen or opened or not was_open or not solid:
                report.append({"path": turn, "was_open": was_open, "opened": opened, "before": before,
                               "geometry": table.get(turn), "margin_mm": margin, "disturbed": [passed, tried]})
    profile["validated_turns"] = sorted(map(list, validated))
    profile["excluded_turns"] = sorted(map(list, excluded))
    profile["turn_geometry"] = {":".join(t): list(v) for t, v in sorted(table.items())}
    return report


def audit(data, survey, points, cfg, occ):
    graph = load_graph(data)
    directions = [
        (a, b) for a, neighbours in graph.adj.items() for b in neighbours
        if graph.edge_allowed(a, b, PROFILE) and not graph.is_dock_edge(a, b)   # 칸 안팎은 dock.py
    ]
    edge_results = [{"path": p, "failure": verify_route(graph, p, cfg, occ)} for p in directions]
    incoming = {b: [a for a in graph.adj if graph.edge_allowed(a, b, PROFILE)] for b in graph.nodes}
    turn_results = []
    for b, c in directions:
        for a in incoming[b]:
            path = (a, b, c)
            if graph.nodes[a].kind == "dock":
                continue
            if not graph.turn_allowed(*path, PROFILE):
                turn_results.append({"path": path, "status": "기존 제한"})
                continue
            # The operational forward approach traverses PC and PARK in a single path.
            probe = (*path, "MATE2_PARK") if path[-2:] == ("H_G", "MATE2_PC") else path
            failure = verify_route(graph, probe, cfg, occ)
            turn_results.append({"path": path, "status": "제한" if failure else "통과", "failure": failure})

    original_directions = []
    for a, b in survey["edges"]:
        for start, end in ((a, b), (b, a)):
            poses = poses_from_points(sample_line(points[start], points[end], .02))
            failure = verify_motion(poses, poses[0], False, cfg, occ)
            original_directions.append({"path": (start, end), "failure": failure})
    return {
        "extra_padding_m": EXTRA_PADDING, "sample_step_m": SAMPLE_STEP, "survey_directions": original_directions,
        "directions": edge_results, "turns": turn_results,
        "reverse_parking": {"path": PARK, "failure": verify_route(graph, PARK, cfg, occ)},
    }


def build(source):
    survey_bytes = source.read_bytes()
    survey = json.loads(survey_bytes)
    data = json.loads((REFERENCE / "course_graph.json").read_text())
    occ = OccupancyMap1cm.from_map_dir(REFERENCE, data["map_meta"])
    points = survey_points(survey, data["map_meta"])
    align_graph(data, points, occ, survey)
    cfg = robot_config(data)
    data["profiles"][PROFILE]["footprint_mate4"] = cfg["footprint"]
    data["profiles"][PROFILE]["nav_cfg_mate4"] = cfg
    corners = tune_corners(data, cfg, occ)
    for item in corners:
        print("코너", *item["path"], "새로 엶" if item["opened"] else ("사용 중" if item["was_open"] else "막힘 유지"),
              item["geometry"], f"여유 {item['before']['margin_mm']}→{item['margin_mm']}mm",
              f"외란 {item['before']['disturbed']}→{item['disturbed']}")
    results = audit(data, survey, points, cfg, occ)
    turn_counts = dict(Counter(turn["status"] for turn in results["turns"]))
    edge_failures = [edge for edge in results["directions"] if edge["failure"]]
    print(f"mate4 방향 {len(results['directions'])}개, 실패 {len(edge_failures)}개, 회전 {turn_counts}")
    for edge in edge_failures:
        print(edge)
    if edge_failures or results["reverse_parking"]["failure"]:
        raise SystemExit(f"검증 결과를 확인하세요. 후진 주차 결과 {results['reverse_parking']}")

    excluded = data["profiles"][PROFILE]["excluded_turns"]
    excluded.extend(list(case["path"]) for case in results["turns"] if case["status"] == "제한")
    results["corner_tuning"] = corners
    data["map"] = "farm1cm_field"
    data["map_meta"]["field_validation"] = {
        "robot": ROBOT, "extra_padding_m": EXTRA_PADDING, "sample_step_m": SAMPLE_STEP,
    }
    data["_comment"] = "1cm 현장 좌표 기반 024 운행 그래프. 위치 보정 및 방향 검증은 geometry_report.json 참조."
    results["survey_sha256"] = hashlib.sha256(survey_bytes).hexdigest()
    results["survey_mapping"] = {nid: {"source_id": name, "survey_map_xy": points[name], "used_xy": data["nodes"][nid]}
                                 for nid, name in SURVEY_IDS.items()}
    results["survey_only_nodes"] = sorted(set(points) - set(SURVEY_IDS.values()))
    OUTPUT.mkdir(parents=True, exist_ok=True)
    for asset in ("farm.yaml", "farm.pgm", "farm.png"):
        copy2(REFERENCE / asset, OUTPUT / asset)
    write_fms_graph(data, OUTPUT)
    (OUTPUT / "geometry_report.json").write_text(json.dumps(results, ensure_ascii=False, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=OUTPUT / "field_nodes_source.json")
    build(parser.parse_args().source)
