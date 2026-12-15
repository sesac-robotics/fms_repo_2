"""main 그래프의 창고 · 재배지 안 꺾임 (앞 노드 p → n → 다음 노드 m) 을 1cm 지도에서 바구니형 RPP 재생으로 검사.
바구니형(FM_NO_ROTATE)이 제자리 회전 없이 못 지나가는 꺾임을 Servers/FM/map/turns_032.json 에 적는다.
관제(navgraph.turn_ok)가 이 목록의 꺾임을 바구니형 경로에 넣지 않는다. 그래프(course_graph.json)가 바뀌면 다시 돌린다.
  python3 -B check_turns.py
"""
import json
import math
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
FM = (Path(os.environ["SIM_FMS"]).resolve() if os.environ.get("SIM_FMS") else HERE.parents[2]) / "Servers" / "FM"
MAP = FM / "map"
sys.path[:0] = [str(HERE), str(FM)]

import graph_path                                   # noqa: E402
from rpp_replay import OccupancyMap1cm, replay_rpp  # noqa: E402

CFG = json.loads((HERE / "nav_cfg_mate4.json").read_text())


def main():
    g = json.loads((MAP / "course_graph.json").read_text())
    N = {k: tuple(v[:2]) for k, v in g["nodes"].items()}
    area = {n: a for a, ns in g["areas"].items() for n in ns}
    docks = set(g["docks"]) if isinstance(g["docks"], (list, dict)) else set()
    adj = {}
    for a, b in g["edges"]:
        adj.setdefault(a, set()).add(b)
        adj.setdefault(b, set()).add(a)
    for a, b in g.get("oneway", []):
        adj.setdefault(a, set()).add(b)
    occ = OccupancyMap1cm(MAP / "map_farm_1cm.pgm", MAP / "map_farm_1cm.yaml")
    bad, ok = [], []
    for n in sorted(area):
        if n in docks:
            continue
        for p in sorted(adj.get(n, ())):
            if p in docks or n not in adj.get(p, ()):
                continue
            for m in sorted(adj.get(n, ())):
                if m == p or m in docks:
                    continue
                # 앞 노드 위에 선 자세는 모퉁이라 벽에 닿을 수 있음(실제로는 둥글게 지나감) → 앞 노드와 n 사이 중간에서 출발
                mid = ((N[p][0] + N[n][0]) / 2, (N[p][1] + N[n][1]) / 2)
                start = (*mid, math.atan2(N[n][1] - N[p][1], N[n][0] - N[p][0]))
                pts = [mid, N[n], N[m]]
                d = graph_path.dense_path(pts, radii=[0.18] * 3)
                res = replay_rpp([(x, y, yw) for (x, y), yw in zip(d, graph_path.yaws(d))],
                                 start_pose=start, cfg=CFG, occ_map=occ, dt=0.05)
                turn = abs(math.degrees(math.remainder(
                    math.atan2(N[m][1] - N[n][1], N[m][0] - N[n][0]) - start[2], math.tau)))
                (ok if res.ok else bad).append({"turn": [p, n, m], "deg": round(turn), "area": area[n],
                                                 "reason": "" if res.ok else res.reason[:60]})
    out = {"_comment": "032 check_turns.py 가 만듦: 창고 · 재배지 안에서 바구니형(mate4 RPP, 제자리 회전 없음)이 못 지나는 꺾임",
           "excluded_turns": [b["turn"] for b in bad], "detail_bad": bad, "ok_count": len(ok)}
    (MAP / "turns_032.json").write_text(json.dumps(out, ensure_ascii=False, indent=1))
    print(f"검사 {len(ok) + len(bad)} · 통과 {len(ok)} · 못 지남 {len(bad)}")
    for b in bad:
        print(" ", "→".join(b["turn"]), f'{b["deg"]}°', b["reason"][:40])


if __name__ == "__main__":
    main()
