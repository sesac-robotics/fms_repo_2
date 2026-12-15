"""그래프 전체를 바구니형(mate4 RPP, 제자리 회전 없음)으로 1cm 지도에서 검사.
  1) 모든 꺾임 p → n → m (칸 · 충전소 노드 제외, U턴 제외), 창고 · 재배지 · 중앙통로 모두
  2) 모든 간선 직진 (양방향, 간선 25% 지점 출발, 칸 · 충전소 간선 제외)
  3) 좁은 통로(45cm 미만) 간선의 통로 중앙과 차이
  python3 -B check_graph_all.py [--json 결과.json]   (다른 저장소 사본: SIM_FMS=<루트>)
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
import graph_path                                     # noqa: E402
from make_graph_center import lane_offset             # noqa: E402
from rpp_replay import OccupancyMap1cm, replay_rpp    # noqa: E402

CFG = json.loads((HERE / "nav_cfg_mate4.json").read_text())


def main():
    g = json.loads((MAP / "course_graph.json").read_text())
    N = {k: tuple(v[:2]) for k, v in g["nodes"].items()}
    area = {n: a for a, ns in g["areas"].items() for n in ns}
    docks = set(g["docks"])
    adj = {}
    for a, b in g["edges"]:
        adj.setdefault(a, set()).add(b)
        adj.setdefault(b, set()).add(a)
    occ = OccupancyMap1cm(MAP / "map_farm_1cm.pgm", MAP / "map_farm_1cm.yaml")

    def replay(pts, start):
        d = graph_path.dense_path(pts, radii=[0.18] * len(pts))
        return replay_rpp([(x, y, yw) for (x, y), yw in zip(d, graph_path.yaws(d))], start_pose=start, cfg=CFG, occ_map=occ, dt=0.05)

    turns = {"ok": 0, "bad": []}
    by_area = {}
    for n in sorted(N):
        if n in docks:
            continue
        for p in sorted(adj.get(n, ())):
            if p in docks:
                continue
            for m in sorted(adj.get(n, ())):
                if m == p or m in docks:
                    continue
                mid = ((N[p][0] + N[n][0]) / 2, (N[p][1] + N[n][1]) / 2)
                start = (*mid, math.atan2(N[n][1] - N[p][1], N[n][0] - N[p][0]))
                deg = abs(math.degrees(math.remainder(math.atan2(N[m][1] - N[n][1], N[m][0] - N[n][0]) - start[2], math.tau)))
                if deg > 120:          # 관제가 어디서도 120° 넘는 꺾임은 바구니형에게 주지 않음(중앙통로에서는 회전으로 처리)
                    continue
                r = replay([mid, N[n], N[m]], start)
                key = area.get(n, "aisle")
                by_area.setdefault(key, [0, 0])
                by_area[key][0] += 1
                if r.ok:
                    turns["ok"] += 1
                else:
                    by_area[key][1] += 1
                    turns["bad"].append({"turn": [p, n, m], "deg": round(deg), "area": key, "reason": r.reason[:50]})
    straight = {"ok": 0, "bad": []}
    for a, b in g["edges"]:
        if a in docks or b in docks:
            continue
        for s, e in ((a, b), (b, a)):
            # 노드 위에 다음 간선 방향으로 선 자세는 실제로 없음(꺾여 들어옴) → 간선 25% 지점에서 출발
            q = (N[s][0] + (N[e][0] - N[s][0]) * 0.25, N[s][1] + (N[e][1] - N[s][1]) * 0.25)
            r = replay([q, N[e]], (*q, math.atan2(N[e][1] - N[s][1], N[e][0] - N[s][0])))
            if r.ok:
                straight["ok"] += 1
            else:
                straight["bad"].append({"edge": [s, e], "reason": r.reason[:50]})
    offs = []
    for a, b in g["edges"]:
        if a in docks or b in docks:
            continue
        r = lane_offset(occ, N[a], N[b])
        if r:
            offs.append({"edge": [a, b], "off_cm": round(r[0] * 100, 1)})
    offs.sort(key=lambda o: -abs(o["off_cm"]))
    out = {"graph": str(MAP / "course_graph.json"), "turns": turns, "turns_by_area": by_area, "straight": straight, "lane_offsets": offs}
    print(f"꺾임 {turns['ok'] + len(turns['bad'])}개 중 못 지남 {len(turns['bad'])}  (구역별 [검사, 못 지남] {by_area})")
    for b in turns["bad"]:
        print("  ", "→".join(b["turn"]), f'{b["deg"]}°', b["area"], b["reason"][:30])
    print(f"직진 {straight['ok'] + len(straight['bad'])}개 중 못 지남 {len(straight['bad'])}")
    for b in straight["bad"]:
        print("  ", "→".join(b["edge"]), b["reason"][:30])
    print(f"좁은 통로 간선 {len(offs)}개, 중앙과 차이 최대 {abs(offs[0]['off_cm']) if offs else 0}cm:",
          ", ".join(f"{'-'.join(o['edge'])} {o['off_cm']}" for o in offs[:6]))
    if "--json" in sys.argv:
        Path(sys.argv[sys.argv.index("--json") + 1]).write_text(json.dumps(out, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
