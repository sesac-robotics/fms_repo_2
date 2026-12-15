"""frames.json → mp4 (지도 · 그래프 · 통로 구역 · 두 로봇). 0.2초 간격 기록을 10 fps 로 = 2배속.
  python3 render.py 결과/main_follow/run1 [--out x.mp4]
"""
import argparse
import json
import math
import shutil
import subprocess
import tempfile
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt                    # noqa: E402
import numpy as np                                 # noqa: E402
import yaml                                        # noqa: E402
from matplotlib import font_manager                # noqa: E402
from matplotlib.patches import Polygon             # noqa: E402

for f in ("NanumGothic", "Noto Sans CJK KR", "Noto Sans CJK JP", "Noto Sans KR"):
    if any(f == x.name for x in font_manager.fontManager.ttflist):
        plt.rcParams["font.family"] = f
        break
plt.rcParams["axes.unicode_minus"] = False

COL = {2: "#1f77b4", 4: "#ff7f0e"}
STATE_KO = {"IDLE": "대기", "TO_STOP": "상하차지 이동", "LOAD_WAIT": "상하차 중", "TO_CHARGER": "복귀",
            "CHARGING": "충전", "DOCKING": "도킹", "WAIT": "대기"}


def load_map(map_dir, meta_version):
    d = Path(map_dir)
    yml = d / ("farm.yaml" if meta_version == "026" else "map_farm_1cm.yaml")
    info = yaml.safe_load(yml.read_text())
    img = plt.imread(str(d / info["image"]))
    if img.ndim == 3:
        img = img[..., 0]
    h, w = img.shape
    res, ox, oy = info["resolution"], info["origin"][0], info["origin"][1]
    return img, [ox, ox + w * res, oy, oy + h * res]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run_dir")
    ap.add_argument("--out")
    a = ap.parse_args()
    rd = Path(a.run_dir)
    data = json.loads((rd / "frames.json").read_text())
    result = json.loads((rd / "result.json").read_text())
    meta, frames, fps = data["meta"], data["frames"], data["footprint"]
    graph = json.loads((Path(meta["map_dir"]) / "course_graph.json").read_text())
    nodes = {k: tuple(v[:2]) if isinstance(v, list) else (v["x"], v["y"]) for k, v in graph["nodes"].items()}
    aisle = result["aisle"]
    zone_nodes = set(graph.get("zones", {}).get(aisle, {}).get("nodes", []))
    img, ext = load_map(meta["map_dir"], meta["version"])

    xs = [p[0] for p in nodes.values()]
    ys = [p[1] for p in nodes.values()]
    pad = 0.15
    fig = plt.figure(figsize=(8, 7.2), dpi=110)
    ax = fig.add_axes([0.02, 0.17, 0.96, 0.76])
    ax.imshow(img, cmap="gray", extent=ext, origin="upper", vmin=0, vmax=1)
    for e in graph["edges"] + graph.get("oneway", []):
        a_, b_ = nodes.get(e[0]), nodes.get(e[1])
        if a_ and b_:
            ax.plot([a_[0], b_[0]], [a_[1], b_[1]], color="#9ab", lw=0.8, zorder=1)
    zx = [nodes[n][0] for n in zone_nodes if n in nodes]
    zy = [nodes[n][1] for n in zone_nodes if n in nodes]
    zone_sc = ax.scatter(zx, zy, s=40, c="#cccccc", edgecolors="k", linewidths=0.4, zorder=2)
    for n in ("3-2", "3-3"):
        ax.annotate(n, nodes[n], fontsize=8, color="crimson", xytext=(3, 3), textcoords="offset points", zorder=3)
    for n in ("A_W", "M_I", "MATE2_START", "C2", "C4", "E1", "EB", "3-1"):
        if n in nodes:
            ax.annotate(n, nodes[n], fontsize=7, color="#333", xytext=(3, -9), textcoords="offset points", zorder=3)
    ax.set_xlim(min(xs) - pad, max(xs) + pad)
    ax.set_ylim(min(ys) - pad, max(ys) + pad)
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])
    title = fig.text(0.02, 0.955, "", fontsize=12, weight="bold")
    info = fig.text(0.02, 0.01, "", fontsize=9, family=plt.rcParams["font.family"], va="bottom")
    polys, labels = {}, {}
    for rid, fp in fps.items():
        rid = int(rid)
        polys[rid] = Polygon(np.zeros((len(fp), 2)), closed=True, fc=COL[rid], ec="k", lw=0.6, alpha=0.9, zorder=5)
        ax.add_patch(polys[rid])
        labels[rid] = ax.text(0, 0, f"mate{rid}", fontsize=8, weight="bold", color=COL[rid], zorder=6)

    name = (f"main 관제 + FollowPath 주행 (바구니형 {meta.get('no_rotate', '')})" if meta["version"] == "main+026주행"
            else "main 관제 (cmd + CBS)")
    tmp = Path(tempfile.mkdtemp(prefix="render_"))
    for i, fr in enumerate(frames):
        hold = fr["hold"]
        zone_sc.set_color(COL[hold[0]] if len(hold) == 1 else ("red" if len(hold) > 1 else "#cccccc"))
        lines = []
        for rid_s, r in fr["robots"].items():
            rid = int(rid_s)
            x, y, yaw = r["pose"]
            c, s = math.cos(yaw), math.sin(yaw)
            pts = [(x + px * c - py * s, y + px * s + py * c) for px, py in fps[rid_s]]
            polys[rid].set_xy(pts)
            labels[rid].set_position((x + 0.06, y + 0.06))
            w = f"  [대기] {r['wait'][0]} 기다림 (mate{r['wait'][1]})" if r["wait"] else ""
            lines.append(f"mate{rid}: {STATE_KO.get(r['state'], r['state'])} · 노드 {r['node']}{w}")
        tk = " · ".join(f"작업{tid}({v['robot'] and 'mate' + str(v['robot'])}) {v['status']}" for tid, v in fr["tasks"].items())
        title.set_text(f"{name}   t = {fr['t']:5.1f}s")
        hz = ", ".join(f"mate{h}" for h in hold) or "없음"
        info.set_text("\n".join(lines) + f"\n통로 구역 {aisle} 예약: {hz}\n{tk}")
        fig.savefig(tmp / f"f{i:05d}.png")
    plt.close(fig)
    out = Path(a.out) if a.out else rd / f"{meta['version']}_{rd.name}.mp4"
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", "10", "-i", str(tmp / "f%05d.png"),
                    "-vf", "pad=ceil(iw/2)*2:ceil(ih/2)*2", "-c:v", "libx264", "-pix_fmt", "yuv420p", str(out)], check=True)
    shutil.rmtree(tmp)
    print(out)


if __name__ == "__main__":
    main()
