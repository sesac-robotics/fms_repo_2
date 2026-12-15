#!/usr/bin/env python3
"""016의 1cm 지도·그래프(farm1cm_graph.json, farm.pgm, farm.yaml)를
FMS(FM 서버 + Web/GUI)용 course_graph.json · farm_data.js · farm.png 로 변환한다."""
from __future__ import annotations

import hashlib
import heapq
import json
from pathlib import Path
from PIL import Image
import yaml

HERE = Path(__file__).resolve().parent


def compute_occupancy_digest(pgm_path: Path, occ_thresh: float = 0.65, free_thresh: float = 0.196) -> tuple[tuple[int, int], str]:
    """016 expected_map_digest() 와 동일한 규칙으로 점유 격자 SHA-256 해시를 계산한다."""
    img = Image.open(pgm_path).convert("L")
    values = bytearray()
    for row in range(img.height - 1, -1, -1):
        for col in range(img.width):
            occ = (255 - img.getpixel((col, row))) / 255.0
            values.append(100 if occ > occ_thresh else (0 if occ < free_thresh else 255))
    return img.size, hashlib.sha256(values).hexdigest()


def render_web_png(pgm_path: Path, png_path: Path) -> None:
    """Web SVG 바닥 도면(map/farm.png)으로 겹쳐 그릴 1cm 지도 이미지를 생성한다."""
    src = Image.open(pgm_path).convert("L")
    rgba = Image.new("RGBA", src.size)
    px_in = src.load()
    px_out = rgba.load()
    for r in range(src.height):
        for c in range(src.width):
            v = px_in[c, r]
            if v <= 90:
                px_out[c, r] = (45, 56, 50, 215)       # 점유 벽 셀
            elif v >= 245:
                px_out[c, r] = (247, 250, 248, 120)    # 자유 주행 공간
            else:
                px_out[c, r] = (198, 206, 201, 150)    # 미확인 영역
    rgba.save(png_path)


def dijkstra_nodes(adj: dict[str, list[tuple[str, float]]], src: str, dst: str) -> list[str]:
    pq = [(0.0, src, [src])]
    best = {src: 0.0}
    while pq:
        cost, cur, path = heapq.heappop(pq)
        if cur == dst:
            return path
        if cost > best.get(cur, 1e18):
            continue
        for nxt, w in adj.get(cur, []):
            nc = cost + w
            if nc < best.get(nxt, 1e18):
                best[nxt] = nc
                heapq.heappush(pq, (nc, nxt, path + [nxt]))
    return []


def extract_validated_basket_turns(raw_graph: dict, turns_doc: dict) -> list[list[str]]:
    """016 validated_turns('mate2') 와 동일하게 순환 완주 꺾임 + Gazebo 통과 꺾임을 추출한다."""
    adj: dict[str, list[tuple[str, float]]] = {n["id"]: [] for n in raw_graph["nodes"] if n.get("design_enabled", True)}
    for e in raw_graph["edges"]:
        if not e.get("design_enabled", True) or e.get("profile_access") == "BASIC_ONLY":
            continue
        a, b, w = e["from"], e["to"], float(e["length_m"])
        adj[a].append((b, w))
        if e.get("bidirectional", True):
            adj[b].append((a, w))

    turns: set[tuple[str, str, str]] = set()
    for rname in ("mate2", "mate4"):
        route = raw_graph.get("cycle_routes", {}).get(rname, [])
        if len(route) >= 2:
            full = [route[0]]
            for a, b in zip(route, route[1:]):
                seg = dijkstra_nodes(adj, a, b)
                if seg:
                    full.extend(seg[1:])
            for t in zip(full, full[1:], full[2:]):
                turns.add(t)

    for item in turns_doc.get("gazebo_single_ok", []):
        t = tuple(item["turn"])
        if len(t) == 3:
            turns.add(t)
    return [list(t) for t in sorted(turns)]


def build_fms_assets(src_dir: Path = HERE, out_dir: Path = HERE) -> dict:
    raw = json.loads((src_dir / "farm1cm_graph.json").read_text(encoding="utf-8"))
    yml = yaml.safe_load((src_dir / "farm.yaml").read_text(encoding="utf-8"))
    pgm_path = src_dir / "farm.pgm"
    overrides = json.loads((src_dir / "node_overrides.json").read_text(encoding="utf-8")) if (src_dir / "node_overrides.json").is_file() else {}
    turns_doc = json.loads((src_dir / "basket_turns.json").read_text(encoding="utf-8")) if (src_dir / "basket_turns.json").is_file() else {}
    pairs_doc = json.loads((src_dir / "basket_pairs.json").read_text(encoding="utf-8")) if (src_dir / "basket_pairs.json").is_file() else {}

    meta = raw["map"]
    res = float(meta["resolution_m"])
    ox, oy, oz = [float(v) for v in meta["origin"]]
    w_px, h_px = int(meta["image_size_px"]["width"]), int(meta["image_size_px"]["height"])
    img_size, sha256 = compute_occupancy_digest(
        pgm_path,
        occ_thresh=float(yml.get("occupied_thresh", 0.65)),
        free_thresh=float(yml.get("free_thresh", 0.196)),
    )
    if img_size != (w_px, h_px):
        raise ValueError(f"지도 크기 불일치: 그래프 {(w_px, h_px)} != PGM {img_size}")
    if abs(float(yml["resolution"]) - res) > 1e-9 or any(abs(float(a) - b) > 1e-9 for a, b in zip(yml["origin"], (ox, oy, oz))):
        raise ValueError("farm.yaml 과 farm1cm_graph.json 의 해상도/원점이 일치하지 않습니다.")

    r3 = lambda v: round(float(v), 3)
    nodes_raw = [n for n in raw["nodes"] if n.get("design_enabled", True)]
    edges_raw = [e for e in raw["edges"] if e.get("design_enabled", True)]

    nodes = {n["id"]: [r3(n["x"]), r3(n["y"])] for n in nodes_raw}
    node_roles = {n["id"]: list(n.get("roles", [])) for n in nodes_raw}
    clearance_cm = {n["id"]: float(n.get("wall_clearance_cm", 99.0)) for n in nodes_raw}

    edges: list[list[str]] = []
    oneway: list[list[str]] = []
    basic_only: list[list[str]] = []
    carrier_only: list[list[str]] = []
    edge_clearance_cm: dict[str, float] = {}

    for e in edges_raw:
        a, b = e["from"], e["to"]
        if a not in nodes or b not in nodes:
            raise ValueError(f"간선 {e['id']} 가 비활성/미정의 노드를 참조합니다: {a} -> {b}")
        pair = [a, b]
        if e.get("bidirectional", True):
            edges.append(pair)
        else:
            oneway.append(pair)
        acc = e.get("profile_access")
        if acc == "BASIC_ONLY":
            basic_only.append(pair)
        elif acc == "CARRIER_ONLY":
            carrier_only.append(pair)
        edge_clearance_cm[f"{a}:{b}"] = float(e.get("min_clearance_cm", 99.0))
        if e.get("bidirectional", True):
            edge_clearance_cm[f"{b}:{a}"] = float(e.get("min_clearance_cm", 99.0))

    edge_set = {frozenset(p) for p in edges} | {frozenset(p) for p in oneway}

    # 1cm 실측 도면 기반 단일 로봇 점유 예약 구역 (좁은 통로 및 교차 진입부)
    zones_spec: dict[str, tuple[list[str], list[list[str]]]] = {
        "gh_entrance": (["G_ENT", "G_N2"], [["H_G", "G_ENT"], ["G_ENT", "G_N2"]]),
        "gh_lane_1": (["G_N1", "G_M1", "G_S1"], [["G_N1", "G_N2"], ["G_N1", "G_M1"], ["G_M1", "G_S1"]]),
        "gh_lane_2": (["G_M2"], [["G_N2", "G_M2"], ["G_M2", "G_S2"]]),
        "gh_lane_3": (["G_N3", "G_M3", "G_S3"], [["G_N2", "G_N3"], ["G_N3", "G_M3"], ["G_M3", "G_S3"]]),
        "gh_south": (["G_S2"], [["G_S1", "G_S2"], ["G_S2", "G_S3"]]),
        "rack_aisle_A": (["A_W", "A_C", "A_E"], [["M_A", "A_W"], ["A_W", "A_C"], ["A_C", "A_E"]]),
        "rack_island": (
            ["I_W", "I_C", "I_E"],
            [["A_W", "I_W"], ["I_W", "I_C"], ["I_C", "I_E"], ["A_E", "I_E"], ["I_W", "B_W"], ["I_E", "B_E"]],
        ),
        "rack_aisle_B": (["B_W", "B_C", "B_E"], [["M_B", "B_W"], ["B_W", "B_C"], ["B_C", "B_E"]]),
        "outer_east_south": (["R_N", "R_S", "M_S"], [["H_M", "R_N"], ["R_N", "R_S"], ["R_S", "M_S"], ["M_S", "M_B"]]),
        "home_west": (
            ["MATE2_START", "MATE2_PC", "MATE2_PARK", "MATE3_START"],
            [["MATE2_START", "H_G"], ["H_G", "MATE2_PC"], ["MATE2_PC", "MATE2_PARK"], ["MATE2_PC", "MATE2_START"], ["MATE3_START", "H_G"]],
        ),
    }
    for zname, (z_nodes, z_edges) in zones_spec.items():
        for zn in z_nodes:
            if zn not in nodes:
                raise ValueError(f"예약 구역 {zname} 노드 누락: {zn}")
        for a, b in z_edges:
            if frozenset((a, b)) not in edge_set:
                raise ValueError(f"예약 구역 {zname} 간선 누락: {a}-{b}")

    wait_nodes = ["H_M", "H_G", "M_A", "M_I", "M_B"]
    areas = {
        "greenhouse": ["G_ENT", "G_N1", "G_N2", "G_N3", "G_M1", "G_M2", "G_M3", "G_S1", "G_S2", "G_S3"],
    }

    # 작업 지점 (상하차 · 호출 · 충전/시작 · 순찰)
    loc_defs = [
        ("H_M", "중앙 헤드랜드", ["load", "call"]),
        ("H_G", "재배지 입구 앞", ["load", "call"]),
        ("M_A", "중앙 A 분기", ["load", "call"]),
        ("M_I", "중앙 대기점", ["load", "call"]),
        ("M_B", "중앙 B 분기", ["load", "call"]),
        ("G_N2", "재배지 북측 분기", ["call"]),
        ("G_M1", "재배 1통로", ["load", "call"]),
        ("G_M2", "재배 2통로", ["load", "call"]),
        ("G_M3", "재배 3통로", ["load", "call"]),
        ("G_S2", "재배지 남측 분기", ["call"]),
        ("A_W", "상자 A 서측", ["call"]),
        ("A_C", "상자 통로 A", ["load", "call"]),
        ("A_E", "상자 A 동측", ["call"]),
        ("I_C", "섬 중앙 통로", ["call"]),
        ("B_W", "상자 B 서측", ["call"]),
        ("B_C", "상자 통로 B", ["load", "call"]),
        ("B_E", "상자 B 동측", ["call"]),
    ]
    locations = [
        {"id": lid, "name": name, "uses": uses, "x": nodes[lid][0], "y": nodes[lid][1], "yaw": 0.0}
        for lid, name, uses in loc_defs
    ]
    chargers = [
        {"id": "MATE2_START", "name": "충전소 M2", "uses": ["charger"], "x": nodes["MATE2_START"][0], "y": nodes["MATE2_START"][1], "yaw": 0.0},
        {"id": "MATE3_START", "name": "충전소 M3", "uses": ["charger"], "x": nodes["MATE3_START"][0], "y": nodes["MATE3_START"][1], "yaw": -0.015},
    ]

    # 순찰 경로: 016 patrol_routes 전체 + GUI 기본 route_id 'ALL' 호환
    patrol_routes = raw.get("patrol_routes", {})
    patrol_nodes_ordered: list[str] = []
    for seq in patrol_routes.values():
        for nid in seq:
            if nid not in patrol_nodes_ordered:
                patrol_nodes_ordered.append(nid)
    patrol_point_id = {nid: f"P_{idx + 1:02d}" for idx, nid in enumerate(patrol_nodes_ordered)}
    patrol_points = [
        {"id": pid, "name": f"순찰 {nid}", "uses": ["patrol"], "node": nid, "x": nodes[nid][0], "y": nodes[nid][1], "yaw": 0.0}
        for nid, pid in patrol_point_id.items()
    ]

    routes = []
    if "monitor_left_all" in patrol_routes:
        routes.append({"id": "ALL", "name": "전체 순찰", "points": [patrol_point_id[n] for n in patrol_routes["monitor_left_all"]]})
    for rid, seq in patrol_routes.items():
        routes.append({"id": rid, "name": raw.get("patrol_route_notes", {}).get(rid, rid), "points": [patrol_point_id[n] for n in seq]})

    home_yaw = {
        "MATE2_START": 0.0,
        "MATE3_START": -0.015,
        "H_M": 0.0,
        "M_I": -1.5708,
        "G_M1": -1.5708,
    }
    robot_homes = {
        "1": "H_M",
        "2": "MATE2_START",
        "3": "MATE3_START",
        "4": "MATE2_START",
    }
    robot_profiles = {
        "1": "BASIC",
        "2": "CARRIER_210",
        "3": "BASIC",
        "4": "CARRIER_210",
    }

    # 도면(mm): farm.pgm (286x250, 0.01m) 과 1:1 정밀 매칭
    width_m = round(w_px * res, 3)
    height_m = round(h_px * res, 3)
    fx1, fy1 = ox, oy
    fx2, fy2 = round(ox + width_m, 3), round(oy + height_m, 3)
    to_mm = lambda x, y: [round((x - fx1) * 1000.0, 1), round((fy2 - y) * 1000.0, 1)]

    racks_draw = []
    for rk in raw.get("racks", []):
        rx0 = float(rk["x"]) - float(rk["width_m"]) / 2.0
        rx1 = float(rk["x"]) + float(rk["width_m"]) / 2.0
        ry_top = max(float(rk["opening_y"]), float(rk["back_y"]))
        ry_bot = min(float(rk["opening_y"]), float(rk["back_y"]))
        p_tl = to_mm(rx0, ry_top)
        p_br = to_mm(rx1, ry_bot)
        racks_draw.append([round(p_tl[0]), round(p_tl[1]), max(20, round(p_br[0] - p_tl[0])), max(20, round(p_br[1] - p_tl[1]))])

    zone_boxes_m = [
        ("재배 구역", -1.24, -1.96, -0.28, -0.24),
        ("상자 통로 A", 0.18, -0.69, 1.18, -0.43),
        ("섬 중앙", 0.18, -1.13, 1.18, -0.89),
        ("상자 통로 B", 0.18, -1.58, 1.18, -1.32),
    ]
    zones_draw = []
    for zlabel, zx0, zy0, zx1, zy1 in zone_boxes_m:
        tl, br = to_mm(zx0, zy1), to_mm(zx1, zy0)
        zones_draw.append({"name": zlabel, "x": round(tl[0]), "y": round(tl[1]), "w": round(br[0] - tl[0]), "h": round(br[1] - tl[1])})

    out_dir.mkdir(parents=True, exist_ok=True)
    render_web_png(pgm_path, out_dir / "farm.png")

    drawing = {
        "size": [round(width_m * 1000), round(height_m * 1000)],
        "frame": [fx1, fy1, fx2, fy2],
        "image": "map/farm.png",
        "walls": [],
        "beds": [],
        "racks": racks_draw,
        "posts": [],
        "charger": None,
        "dashed": [],
        "zones": zones_draw,
        "labels": [
            {"x": round(to_mm(-0.767, 0.28)[0]), "y": round(to_mm(-0.767, 0.28)[1]), "text": "시작 · 대기 구역"},
            {"x": round(to_mm(0.693, -0.15)[0]), "y": round(to_mm(0.693, -0.15)[1]), "text": "상자 랙 구역"},
        ],
    }

    validated_turns = extract_validated_basket_turns(raw, turns_doc)
    excluded_turns = [list(item["turn"]) for item in turns_doc.get("excluded", []) if len(item.get("turn", ())) == 3]

    course_graph = {
        "_comment": "Shared/Config/farm1cm/to_fm_1cm.py 가 016 farm1cm_graph.json + farm.pgm 에서 생성함",
        "map": "farm1cm",
        "map_meta": {
            "schema_version": raw.get("schema_version", "farm_mate_graph_v1"),
            "image": "farm.pgm",
            "yaml": "farm.yaml",
            "resolution_m": res,
            "origin": [ox, oy, oz],
            "width_px": w_px,
            "height_px": h_px,
            "sha256": sha256,
        },
        "origin": [ox, oy],
        "size_m": [width_m, height_m],
        "nodes": nodes,
        "node_roles": node_roles,
        "edges": edges,
        "oneway": oneway,
        "docks": [],
        "no_shadow": ["MATE2_START", "MATE3_START"],
        "zones": {z: {"capacity": 1, "nodes": ns, "edges": es} for z, (ns, es) in zones_spec.items()},
        "areas": areas,
        "hold": wait_nodes,
        "wait_nodes": wait_nodes,
        "robot_homes": robot_homes,
        "robot_profiles": robot_profiles,
        "home_yaw": home_yaw,
        "clearance_cm": clearance_cm,
        "edge_clearance_cm": edge_clearance_cm,
        "profiles": {
            "BASIC": {
                "forbidden_edges": carrier_only,
                "only_edges": basic_only,
                "can_rotate": True,
                "allow_reversing": False,
                "footprint": [[0.055, 0.055], [0.055, -0.055], [-0.055, -0.055], [-0.055, 0.055]],
            },
            "CARRIER_210": {
                "forbidden_edges": basic_only,
                "only_edges": carrier_only,
                "can_rotate": False,
                "allow_reversing": True,
                "reverse": [["MATE2_PARK", "MATE2_PC"], ["MATE2_PC", "MATE2_START"]],
                "reverse_park": {
                    "MATE2_START": {
                        "approach_node": "MATE2_PARK",
                        "reverse_nodes": ["MATE2_PARK", "MATE2_PC", "MATE2_START"],
                    }
                },
                "footprint": [[-0.155, -0.055], [-0.155, 0.055], [0.055, 0.055], [0.055, -0.055]],
                "footprint_mate4": [[0.040, 0.056], [0.040, -0.056], [-0.075, -0.056], [-0.170, -0.040], [-0.170, 0.040], [-0.075, 0.056]],
                "validated_turns": validated_turns,
                "excluded_turns": excluded_turns,
                "forbidden_pairs": [[e["start"], e["goal"]] for e in pairs_doc.get("forbidden", [])],
                "caution_pairs": [[e["start"], e["goal"]] for e in pairs_doc.get("caution", [])],
            },
        },
        "node_overrides": overrides,
        "locations": locations + patrol_points + chargers,
        "routes": routes,
        "cycle_routes": raw.get("cycle_routes", {}),
        "initial_routes": raw.get("initial_routes", {}),
        "drawing": drawing,
    }

    write_fms_graph(course_graph, out_dir)
    return course_graph


def write_fms_graph(course_graph: dict, out_dir: Path) -> None:
    meta = course_graph["map_meta"]
    ox, oy = meta["origin"][:2]
    res, sha256 = meta["resolution_m"], meta["sha256"]
    width_m = round(meta["width_px"] * res, 3)
    height_m = round(meta["height_px"] * res, 3)
    fx1, fy2 = ox, round(oy + height_m, 3)
    (out_dir / "course_graph.json").write_text(json.dumps(course_graph, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    js_payload = {
        k: course_graph[k]
        for k in ("nodes", "edges", "oneway", "docks", "zones", "drawing", "locations", "routes", "robot_homes", "robot_profiles", "map_meta")
    }
    farm_js = f"""/* FarmMate 1cm 농장 지도 — Shared/Config/farm1cm/to_fm_1cm.py 자동 생성 */
var FARM = (function () {{
  var G = {json.dumps(js_payload, ensure_ascii=False)};
  var X0 = {fx1}, Y1 = {fy2};
  return {{
    nodes: G.nodes, edges: G.edges, oneway: G.oneway, docks: G.docks, zones: G.zones, drawing: G.drawing,
    robot_homes: G.robot_homes, robot_profiles: G.robot_profiles, map_meta: G.map_meta,
    toMm: function (x, y) {{ return [(x - X0) * 1000, (Y1 - y) * 1000]; }},
    fromMm: function (mx, my) {{ return [+(X0 + mx / 1000).toFixed(3), +(Y1 - my / 1000).toFixed(3)]; }},
    config: {{
      map: {{ width_m: {width_m}, height_m: {height_m}, resolution_m: {res}, origin: [{ox}, {oy}], sha256: "{sha256}" }},
      locations: G.locations, routes: G.routes,
      robots: [1, 2, 3, 4].map(function (i) {{ return {{ id: i, name: "mate" + i, profile: G.robot_profiles[String(i)] }}; }}),
      farms: [], cctvs: [], battery: {{ low: 30, full: 80 }}
    }}
  }};
}})();
if (typeof module !== "undefined") module.exports = FARM;
"""
    (out_dir / "farm_data.js").write_text(farm_js, encoding="utf-8")


if __name__ == "__main__":
    cg = build_fms_assets()
    print(
        f"farm1cm 변환 완료: 노드 {len(cg['nodes'])}개 · 간선 {len(cg['edges']) + len(cg['oneway'])}개 · "
        f"예약 구역 {len(cg['zones'])}개 · 대기 노드 {cg['wait_nodes']} · sha256={cg['map_meta']['sha256'][:12]}"
    )
