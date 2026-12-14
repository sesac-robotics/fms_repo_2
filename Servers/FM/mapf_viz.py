"""MAPF(CBS) 과정 → RViz 마커 (/fm/mapf). 관제(ros_driver) 와 다시 보기 도구(Tools/mapf_rviz.py) 가 같이 씀.

단계 (stage):
  astar    로봇마다 따로 찾은 A* 경로 (시공간 A*, 서로 안 봄)
  conflict CBS 가 찾은 충돌 (고른 갈래까지 가는 길에서 만난 것): 빨간 공 + "t5 R1xR3"
  final    충돌 없는 최종 경로 + 같은 노드를 지나는 순서 ("W2: R3>R1")
  all      셋 다 (관제가 실제로 계획할 때 내보내는 것)
마커 글씨는 RViz 글꼴 때문에 영어 · 숫자만 씀.
"""
from __future__ import annotations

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
         "sphere": Marker.SPHERE, "text": Marker.TEXT_VIEW_FACING}
    for m in markers:
        k = Marker()
        k.header.frame_id, k.header.stamp = frame, stamp
        k.ns, k.id, k.type, k.action = m["ns"], int(m["id"]), T[m["type"]], Marker.ADD
        k.pose.orientation.w = 1.0
        s = m["scale"]
        k.scale.x = k.scale.y = k.scale.z = s
        if m["type"] in ("lines", "strip"):
            k.scale.y = k.scale.z = 0.0
        k.color = ColorRGBA(r=m["color"][0], g=m["color"][1], b=m["color"][2], a=m["color"][3])
        if m["type"] in ("sphere", "text"):
            x, y, z = m["pts"][0]
            k.pose.position.x, k.pose.position.y, k.pose.position.z = x, y, z
            k.text = m.get("text", "")
        else:
            k.points = [Point(x=x, y=y, z=z) for x, y, z in m["pts"]]
        arr.markers.append(k)
    return arr
