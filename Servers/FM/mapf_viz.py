"""MAPF(CBS) 과정 → RViz 마커 (/fm/mapf). 관제(ros_driver) 와 다시 보기 도구(Tools/mapf_rviz.py) 가 같이 씀.

단계 (stage):
  astar    로봇마다 따로 찾은 A* 경로 (시공간 A*, 서로 안 봄)
  conflict CBS 가 찾은 충돌 (고른 갈래까지 가는 길에서 만난 것): 빨간 공 + "t5 R1xR3"
  final    충돌 없는 최종 경로 + 같은 노드를 지나는 순서 ("W2: R3>R1")
  all      셋 다 (관제가 실제로 계획할 때 내보내는 것)
마커 글씨는 RViz 글꼴 때문에 영어 · 숫자만 씀.
"""
from __future__ import annotations

import math
import re

COLORS = [(0.90, 0.15, 0.12), (0.04, 0.36, 1.0), (0.88, 0.63, 0.0), (0.0, 0.63, 0.35)]   # 로봇 1 ~ 4 (HTML 과 같은 색)


def color(rid, a=1.0):
    r, g, b = COLORS[(int(rid) - 1) % len(COLORS)]
    return (r, g, b, a)


def chain(trace):
    """뿌리 → 고른 갈래 까지의 갈래 목록"""
    if not trace or trace.get("solution") is None:
        return []
    by = {n["id"]: n for n in trace["tree"]}
    out, k = [], trace["solution"]
    while k is not None and k in by:
        out.append(by[k])
        k = by[k]["parent"]
    return out[::-1]


def pass_order(timed):
    """최종 시간표 → 둘 이상이 지나는 노드의 통과 순서 {node: [rid, ...]}"""
    first = {}
    for rid, p in timed.items():
        for t, n in enumerate(p):
            if t == 0 or n != p[t - 1]:
                first.setdefault(n, []).append((t, int(rid)))
    return {n: [r for _, r in sorted(v)] for n, v in first.items() if len({r for _, r in v}) > 1}


def graph_markers(g):
    """노드 · 간선 (회색) + 노드 이름"""
    slot = lambda n: bool(re.fullmatch(r"\d+-\d+|C\d+", n))     # 도킹 칸 (선반 1-1 · 충전 C1): 칸 ↔ 접근 노드 간선은 안 그림 (12-14 사용자, 그림만)
    m = [{"ns": "graph_edges", "id": 0, "type": "lines", "scale": 0.012, "color": (0.55, 0.58, 0.62, 1.0),
          "pts": [p for a in g.adj for b in g.adj[a] if a < b and not (slot(a) or slot(b))
                  for p in ((g.nodes[a].x, g.nodes[a].y, 0.0), (g.nodes[b].x, g.nodes[b].y, 0.0))]}]
    m.append({"ns": "graph_nodes", "id": 0, "type": "points", "scale": 0.03, "color": (0.15, 0.17, 0.2, 1.0),
              "pts": [(n.x, n.y, 0.0) for n in g.nodes.values()]})
    for i, (k, n) in enumerate(g.nodes.items()):
        m.append({"ns": "graph_names", "id": i, "type": "text", "scale": 0.035, "color": (0.3, 0.32, 0.36, 1.0),
                  "pts": [(n.x + 0.03, n.y + 0.03, 0.02)], "text": k})
    return m


def stage_markers(g, trace, stage="all"):
    if not trace:
        return []
    xy = lambda n, z=0.0: (g.nodes[n].x, g.nodes[n].y, z)
    fixed = {a["rid"] for a in trace["agents"] if a["fixed"]}
    out = []
    if stage in ("astar", "all"):
        for k, (rid, p) in enumerate(trace["astar"].items()):
            if int(rid) in fixed:
                continue
            seq = [n for i, n in enumerate(p) if i == 0 or n != p[i - 1]]
            dz = 0.01 * k
            out.append({"ns": "astar", "id": int(rid), "type": "strip", "scale": 0.015, "color": color(rid, 0.55),
                        "pts": [xy(n, 0.03 + dz) for n in seq]})
            # 'R1 A* C1>F1W' 글자는 안 씀 (12-14 사용자: 지움)
    if stage in ("conflict", "all"):
        i = 0
        for node in chain(trace):
            c = node.get("conflict")
            if not c:
                continue
            for n in c["at"]:
                if n not in g.nodes:
                    continue
                out.append({"ns": "conflict", "id": i, "type": "sphere", "scale": 0.10, "color": (0.95, 0.1, 0.1, 0.55), "pts": [xy(n, 0.05)]})
                out.append({"ns": "conflict_label", "id": i, "type": "text", "scale": 0.045, "color": (0.85, 0.05, 0.05, 1.0),
                            "pts": [xy(n, 0.2)], "text": f"t{c['t']} R{c['a']}xR{c['b']} {c['kind']}"})
                i += 1
    if stage in ("final", "all") and trace.get("final"):
        for k, (rid, p) in enumerate(trace["final"].items()):
            if int(rid) in fixed:
                continue
            seq = [n for i, n in enumerate(p) if i == 0 or n != p[i - 1]]
            out.append({"ns": "final", "id": int(rid), "type": "strip", "scale": 0.03, "color": color(rid, 0.95),
                        "pts": [xy(n, 0.06 + 0.01 * k) for n in seq]})
        # 노드별 통과 순서 글자 'N1: R1>R2' 는 안 씀 (12-14 사용자: 지움)
    return out


def _rounded(pts, r=0.12, n=6):
    """꺾이는 점마다 반지름 r 정도로 둥글게 (2차 베지어). pts = [(x, y)]"""
    if len(pts) < 3:
        return pts
    out = [pts[0]]
    for (ax, ay), (bx, by), (cx, cy) in zip(pts, pts[1:], pts[2:]):
        l1, l2 = math.hypot(bx - ax, by - ay), math.hypot(cx - bx, cy - by)
        if l1 < 1e-6 or l2 < 1e-6:
            continue
        k1, k2 = min(r, l1 / 2) / l1, min(r, l2 / 2) / l2
        p0 = (bx - (bx - ax) * k1, by - (by - ay) * k1); p2 = (bx + (cx - bx) * k2, by + (cy - by) * k2)
        for i in range(n + 1):
            t = i / n
            out.append(((1 - t) ** 2 * p0[0] + 2 * (1 - t) * t * bx + t * t * p2[0],
                        (1 - t) ** 2 * p0[1] + 2 * (1 - t) * t * by + t * t * p2[1]))
    out.append(pts[-1])
    return out


def _chevrons(pts, every=0.25, size=0.035):
    """선 위에 진행 방향 꺾쇠 (>) 를 every m 마다 → LINE_LIST 점들"""
    out, acc = [], every / 2
    for (ax, ay), (bx, by) in zip(pts, pts[1:]):
        L = math.hypot(bx - ax, by - ay)
        if L < 1e-6:
            continue
        ux, uy = (bx - ax) / L, (by - ay) / L
        d = acc
        while d < L:
            x, y = ax + ux * d, ay + uy * d
            for sx in (1, -1):
                out += [(x - ux * size + sx * -uy * size * 0.8, y - uy * size + sx * ux * size * 0.8, 0.03), (x, y, 0.03)]
            d += every
        acc = d - L
    return out


def reserve_markers(g, held, robots):
    """지금 교통 상태 (관제 /fm/reserve)
    held   = {노드: 로봇}            로봇이 잡은 노드 → 로봇 색 옅은 원판
    robots = [(id, x, y, localized, 남은 노드들, 기다리는 노드)]
             → 남은 경로: 모퉁이를 둥글게 한 옅은 띠 + 진행 방향 꺾쇠 + 목적지 고리와 이름
             → 기다리는 노드: 빨간 공 + 'wait R2'"""
    out, k = [], 0
    for n, rid in sorted(held.items()):
        if n in g.nodes:
            nd = g.nodes[n]; k += 1
            out.append({"ns": "held", "id": k, "type": "disc", "scale": 0.11, "color": color(rid, 0.35), "pts": [(nd.x, nd.y, 0.003)]})
    for rid, x, y, loc, path, want in robots:
        xy = ([(x, y)] if loc and x is not None else []) + [(g.nodes[n].x, g.nodes[n].y) for n in path if n in g.nodes]
        if len(xy) > 1:
            line = _rounded(xy)
            out.append({"ns": "path_glow", "id": rid, "type": "strip", "scale": 0.05, "color": color(rid, 0.18), "pts": [(a, b, 0.01) for a, b in line]})
            out.append({"ns": "path", "id": rid, "type": "strip", "scale": 0.014, "color": color(rid, 0.85), "pts": [(a, b, 0.02) for a, b in line]})
            ch = _chevrons(line)
            if ch:
                out.append({"ns": "dir", "id": rid, "type": "lines", "scale": 0.01, "color": color(rid, 0.95), "pts": ch})
            gx, gy = xy[-1]
            out.append({"ns": "goal", "id": rid, "type": "disc", "scale": 0.09, "color": color(rid, 0.9), "pts": [(gx, gy, 0.004)]})
            out.append({"ns": "goal_t", "id": rid, "type": "text", "scale": 0.06, "color": color(rid, 1.0), "pts": [(gx, gy + 0.1, 0.1)], "text": f"R{rid} {path[-1]}"})
        if want and want in g.nodes:
            nd = g.nodes[want]
            out.append({"ns": "wait", "id": rid, "type": "sphere", "scale": 0.06, "color": (0.95, 0.1, 0.1, 0.9), "pts": [(nd.x, nd.y, 0.04)]})
            out.append({"ns": "wait_t", "id": rid, "type": "text", "scale": 0.05, "color": (1.0, 0.4, 0.4, 1.0), "pts": [(nd.x, nd.y + 0.09, 0.08)], "text": f"wait R{rid}"})
    return out


def to_msg(markers, stamp, frame="map", clear=True):
    """마커 dict → visualization_msgs/MarkerArray"""
    from geometry_msgs.msg import Point
    from std_msgs.msg import ColorRGBA
    from visualization_msgs.msg import Marker, MarkerArray
    arr = MarkerArray()
    if clear:
        d = Marker()
        d.action = Marker.DELETEALL
        arr.markers.append(d)
    T = {"lines": Marker.LINE_LIST, "strip": Marker.LINE_STRIP, "points": Marker.SPHERE_LIST,
         "sphere": Marker.SPHERE, "text": Marker.TEXT_VIEW_FACING, "disc": Marker.CYLINDER}
    for m in markers:
        k = Marker()
        k.header.frame_id, k.header.stamp = frame, stamp
        k.ns, k.id, k.type, k.action = m["ns"], int(m["id"]), T[m["type"]], Marker.ADD
        k.pose.orientation.w = 1.0
        s = m["scale"]
        k.scale.x = k.scale.y = k.scale.z = s
        if m["type"] in ("lines", "strip"):
            k.scale.y = k.scale.z = 0.0
        if m["type"] == "disc":                          # 바닥에 깐 납작한 원판
            k.scale.z = 0.006
        k.color = ColorRGBA(r=float(m["color"][0]), g=float(m["color"][1]), b=float(m["color"][2]), a=float(m["color"][3]))   # 정수(1)면 ROS 가 관제를 죽임
        if m["type"] in ("sphere", "text", "disc"):
            x, y, z = m["pts"][0]
            k.pose.position.x, k.pose.position.y, k.pose.position.z = float(x), float(y), float(z)
            k.text = m.get("text", "")
        else:
            k.points = [Point(x=float(x), y=float(y), z=float(z)) for x, y, z in m["pts"]]
        arr.markers.append(k)
    return arr
