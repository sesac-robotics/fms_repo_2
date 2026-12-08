#!/usr/bin/env python3
"""graph.json → 관제가 읽는 course_graph.json · farm_data.js. 사용법은 README.md"""
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
G = json.load(open(os.path.join(HERE, "graph.json")))
ren = lambda n: ("PAD_" + n[1:-1] + "F") if n[0] == "C" and n[1:-1].isdigit() and n.endswith("F") else (
    "PAD_" + n[1:]) if n[0] == "C" and n[1:].isdigit() else n
N = {ren(k): v for k, v in G["nodes"].items()}
E = [[ren(a), ren(b)] for a, b in G["edges"]]
PADS = sorted(k for k in N if k.startswith("PAD_") and not k.endswith("F"))

ZONES = {
    "road_left": (["L_1", "L_2"], [["B_W", "L_1"], ["L_1", "L_2"], ["L_2", "M_W"]]),
    "road_bottom": (["B_1", "B_2", "B_3"], [["B_W", "B_1"], ["B_1", "B_2"], ["B_2", "B_3"], ["B_3", "B_E"]]),
    "road_right": (["R_1", "R_2"], [["B_E", "R_1"], ["R_1", "R_2"], ["R_2", "M_E"]]),
    "gh_lane_top": (["G_MT"], [["G_RT", "G_MT"], ["G_MT", "G_LT"]]),
    "gh_lane_mid": (["G_MM"], [["G_RM", "G_MM"], ["G_MM", "G_LM"]]),
    "gh_lane_bot": (["G_MB"], [["G_RB", "G_MB"], ["G_MB", "G_LB"]]),
    "gh_door": (["G_D"], [["G_F", "G_D"], ["G_D", "G_RM"]]),
    "gh_back": (["G_BD"], [["G_LB", "G_BD"], ["G_BD", "M_W"]]),
    "wh_door1": (["WD1", "WI1"], [["M_D1", "WD1"], ["WD1", "WI1"]]),
    "wh_door2": (["WD2", "WI2"], [["M_D2", "WD2"], ["WD2", "WI2"]]),
    "charger_front": ([f"{p}F" for p in PADS], [[f"PAD_{i}F", f"PAD_{i + 1}F"] for i in range(1, len(PADS))] + [[f"{PADS[-1]}F", "C_J"]]),
}
for z, (ns, es) in ZONES.items():
    for n in ns:
        assert n in N, (z, n)
    for a, b in es:
        assert [a, b] in E or [b, a] in E, (z, a, b)

# 목적지일 때만 들어가는 곳
AREAS = {"greenhouse": sorted(k for k in N if k.startswith("G_") and k != "G_F"),
         "warehouse1": ["WD1", "WI1"], "warehouse2": ["WD2", "WI2"]}
LOC = [("WI1", "창고 1", ["load", "call"]), ("WI2", "창고 2", ["load", "call"]), ("G_F", "재배지 앞", ["load", "call"]),
       ("B_2", "아래 길", ["load", "call"]), ("M_2", "가운데", ["call"]), ("L_1", "왼쪽 길", ["load", "call"])]
PATROL = ["G_RM", "G_MM", "G_LM", "G_LB", "G_BD", "L_1", "B_1", "B_2", "B_3", "R_1", "R_2", "M_E", "M_3"]
r3 = lambda v: round(v, 3)
locations = [{"id": i, "name": n, "uses": u, "x": N[i][0], "y": N[i][1], "yaw": 0} for i, n, u in LOC]
points = [{"id": f"P_{k + 1:02d}", "name": f"순찰 {k + 1}", "uses": ["patrol"], "node": n, "x": N[n][0], "y": N[n][1], "yaw": 0}
          for k, n in enumerate(PATROL)]
pads = [{"id": p, "name": f"충전소 C{p[4:]}", "uses": ["charger"], "x": N[p][0], "y": N[p][1], "yaw": 3.1416} for p in PADS]

# 화면 도면 (mm, 왼쪽 위 0). 벽 사각형 → 가운데 선
W, H = G["drawing"]["size_cm"]
FX1, FY1, FX2, FY2 = -0.06, -0.06, W / 100 + 0.06, H / 100 + 0.06
mm = lambda x, y: [round((x - FX1) * 1000), round((FY2 - y) * 1000)]
walls = []
for a0, b0, a1, b1 in G["drawing"]["walls_cm"]:
    a0, b0, a1, b1 = a0 / 100, b0 / 100, a1 / 100, b1 / 100
    walls.append([mm(a0, (b0 + b1) / 2), mm(a1, (b0 + b1) / 2)] if a1 - a0 >= b1 - b0 else [mm((a0 + a1) / 2, b0), mm((a0 + a1) / 2, b1)])
drawing = {"size": [round((FX2 - FX1) * 1000), round((FY2 - FY1) * 1000)], "frame": [FX1, FY1, FX2, FY2], "walls": walls,
           "beds": [], "racks": [], "posts": [], "charger": {"x": 0, "y": 0, "w": 0, "h": 0, "cells": []},
           "dashed": [], "zones": [], "labels": []}
prof = {k: {kk: [[ren(a), ren(b)] for a, b in vv] for kk, vv in v.items()} for k, v in G.get("profiles", {}).items()}
graph = {"_comment": "Shared/Config/farm_map/to_fm.py 가 graph.json 에서 만듦 (새 도면 2026-12-06)", "map": "farm_map", "origin": G["origin"],
         "nodes": {k: [r3(x), r3(y)] for k, (x, y) in N.items()}, "edges": E, "oneway": [], "docks": PADS, "no_shadow": PADS,
         "zones": {z: {"capacity": 1, "nodes": ns, "edges": es} for z, (ns, es) in ZONES.items()},
         "areas": AREAS,
         "hold": [ren(n) for n in G.get("wait_nodes", [])], "wait_nodes": [ren(n) for n in G.get("wait_nodes", [])],
         "profiles": prof, "locations": locations + points + pads, "routes": [{"id": "ALL", "points": [p["id"] for p in points]}],
         "home_yaw": {p: 3.1416 for p in PADS},          # 충전 칸에서 서쪽(밖)을 보고 시작
         "clearance_cm": {ren(k): v for k, v in G.get("clearance_cm", {}).items()},   # 벽까지 거리 (좁은 모퉁이는 작게 돎)
         "drawing": drawing, "size_m": [r3(FX2 - FX1), r3(FY2 - FY1)]}
json.dump(graph, open(os.path.join(HERE, "course_graph.json"), "w"), ensure_ascii=False, indent=1)
js = f"""/* FarmMate 새 농장 지도 — Shared/Config/farm_map/to_fm.py 가 만든 파일 */
var FARM = (function () {{
  var G = {json.dumps({k: graph[k] for k in ("nodes", "edges", "oneway", "docks", "zones", "drawing", "locations", "routes")}, ensure_ascii=False)};
  var X0 = {FX1}, Y1 = {r3(FY2)};
  return {{
    nodes: G.nodes, edges: G.edges, oneway: G.oneway, docks: G.docks, zones: G.zones, drawing: G.drawing,
    toMm: function (x, y) {{ return [(x - X0) * 1000, (Y1 - y) * 1000]; }},
    config: {{
      map: {{ width_m: {graph["size_m"][0]}, height_m: {graph["size_m"][1]} }},
      locations: G.locations, routes: G.routes,
      robots: [1, 2, 3, 4].map(function (i) {{ return {{ id: i, name: "mate" + i }}; }}),
      farms: [], cctvs: [], battery: {{ low: 30, full: 80 }}
    }}
  }};
}})();
if (typeof module !== "undefined") module.exports = FARM;
"""
open(os.path.join(HERE, "farm_data.js"), "w").write(js)
print(f"course_graph.json · farm_data.js: 노드 {len(N)} · 길 {len(E)} · 구역 {len(ZONES)} · 대기 {graph['wait_nodes']}")
