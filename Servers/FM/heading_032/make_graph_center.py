"""main 그래프의 통로 노드를 1cm 지도의 통로 중앙으로 옮긴다 (이 저장소 Servers/FM/map 을 그 자리에서 고침).
- 칸 · 충전소(docks) 노드와 locations 는 그대로 둔다.
- 폭 45cm 미만 통로를 지나는 간선마다, 간선 위 여러 점에서 양쪽 벽까지 거리를 재 중앙과의 차이를 구한다.
- 노드마다 붙은 간선들의 차이를 최소제곱으로 풀어 옮긴다(가로 간선은 y, 세로 간선은 x 만 움직이게 됨). 두 번 반복한다.
- CA4: C4 출발 때 CA4 → R6 꺾임에서 바구니가 벽에 닿아 6cm 서쪽(x 2.23)으로 (1cm 지도 회전 검사로 확인한 자리).
  python3 -B make_graph_center.py            → 옮길 노드만 보여 줌
  python3 -B make_graph_center.py --write    → course_graph.json · farm_data.js 고침. 그 뒤 check_turns.py 로 꺾임 목록을 다시 만든다
  이미 중앙에 있으면 옮길 노드가 없다(0.5cm 미만은 그대로).
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
MAP_DIR = HERE.parent / "map"     # heading_032 → FM/map
sys.path[:0] = [str(HERE)]
from rpp_replay import OccupancyMap1cm  # noqa: E402

NARROW = 0.45      # 이보다 좁은 통로만 중앙 맞춤
MIN_SHIFT = 0.005  # 0.5cm 미만은 그대로
FIXED_MOVES = {"CA4": (2.23, None)}


def lane_offset(occ, a, b):
    """간선 a→b 위 20~80% 지점들에서 (왼쪽 벽 거리 − 오른쪽 벽 거리)/2 의 중간값 = 중앙까지 왼쪽으로 얼마나 가야 하나."""
    (ax, ay), (bx, by) = a, b
    L = math.dist(a, b)
    if L < 0.08:
        return None
    ux, uy = (bx - ax) / L, (by - ay) / L

    def free(x, y):
        c = int((x - occ.origin_x) / occ.resolution)
        r = int(occ.height - 1 - (y - occ.origin_y) / occ.resolution)
        return 0 <= c < occ.width and 0 <= r < occ.height and occ.free_top_down[r, c]

    offs = []
    for f in (0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8):
        px, py = ax + (bx - ax) * f, ay + (by - ay) * f
        lft = rgt = 0.0
        while lft < 0.6 and free(px - uy * lft, py + ux * lft):
            lft += 0.0025
        while rgt < 0.6 and free(px + uy * rgt, py - ux * rgt):
            rgt += 0.0025
        if lft + rgt < NARROW:
            offs.append((lft - rgt) / 2)
    if len(offs) < 2:
        return None
    return float(np.median(offs)), (-uy, ux)


def center(g, occ):
    docks = set(g["docks"])
    N = {k: list(v) for k, v in g["nodes"].items()}
    rows = {}
    for a, b in g["edges"]:
        if a in docks or b in docks:
            continue
        r = lane_offset(occ, N[a][:2], N[b][:2])
        if r is None:
            continue
        o, nrm = r
        for n in (a, b):
            rows.setdefault(n, []).append((nrm, o))
    moved = {}
    for n, cs in rows.items():
        A = np.array([c[0] for c in cs])
        y = np.array([c[1] for c in cs])
        d = np.linalg.pinv(A, rcond=0.3) @ y   # 간선 방향(통로 따라)으로는 움직이지 않게: 작은 특이값은 버림
        if math.hypot(*d) >= MIN_SHIFT:
            N[n][0] = round(N[n][0] + float(d[0]), 3)
            N[n][1] = round(N[n][1] + float(d[1]), 3)
            moved[n] = d
    for k, v in g["nodes"].items():
        v[:2] = N[k][:2]
    return moved


def main():
    write = "--write" in sys.argv
    mp = MAP_DIR
    g = json.loads((mp / "course_graph.json").read_text())
    orig = {k: tuple(v[:2]) for k, v in g["nodes"].items()}
    occ = OccupancyMap1cm(mp / "map_farm_1cm.pgm", mp / "map_farm_1cm.yaml")
    for _ in range(2):
        center(g, occ)
    for n, (x, y) in FIXED_MOVES.items():
        if x is not None:
            g["nodes"][n][0] = x
        if y is not None:
            g["nodes"][n][1] = y
    if "032 make_graph_center" not in g.get("_comment", ""):
        g["_comment"] = (g.get("_comment", "") + " | 032 make_graph_center.py: 통로 노드를 1cm 지도 통로 중앙으로 (칸 · 충전소 그대로), CA4 x 2.23").strip(" |")
    if write:
        (mp / "course_graph.json").write_text(json.dumps(g, ensure_ascii=False, indent=1))
    # 웹 지도(farm_data.js)의 노드 좌표도 같게
    js = mp / "farm_data.js"
    if write and js.exists():
        import re
        s = js.read_text()
        for k, v in g["nodes"].items():
            s = re.sub(r'("%s": )\[[-0-9.]+, [-0-9.]+\]' % re.escape(k), lambda mm: f'{mm.group(1)}[{v[0]}, {v[1]}]', s, count=1)
        js.write_text(s)
    ch = []
    for k, v in g["nodes"].items():
        dx, dy = v[0] - orig[k][0], v[1] - orig[k][1]
        if abs(dx) > 1e-4 or abs(dy) > 1e-4:
            ch.append((k, orig[k], tuple(v[:2]), round(dx * 100, 1), round(dy * 100, 1)))
    print(f"옮길 노드 {len(ch)}개" + (" → 고침" if write else " (고치려면 --write)"))
    for k, a, b, dx, dy in sorted(ch, key=lambda r: -math.hypot(r[3], r[4])):
        print(f"  {k:5s} {a} → {b}  (x {dx:+.1f}cm, y {dy:+.1f}cm)")


if __name__ == "__main__":
    main()
