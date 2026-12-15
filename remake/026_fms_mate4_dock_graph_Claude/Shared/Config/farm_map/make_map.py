#!/usr/bin/env python3
"""농장 도면 치수(cm) → 지도(farm_map.pgm/yaml) · 그래프(graph.json). 사용법은 README.md"""
import json
import math
import os

import numpy as np
from PIL import Image, ImageDraw

HERE = os.path.dirname(os.path.abspath(__file__))
cm = lambda v: v / 100.0

# ---------- 치수 (cm) ----------
W, H = 300, 275                      # 바깥 안쪽 크기
NOTCH_X, NOTCH_DROP = 300 - 67, 30   # 오른쪽 위: 오른쪽 끝에서 67 cm 구간의 천장이 30 cm 내려옴
ROAD_L, ROAD_B = 25, 25              # 왼쪽 · 아래 도로 폭
WH_W, WH_H = 250, 110                # 창고
WH_DOORS = [(75, 30), (75 + 30 + 50, 30)]       # 창고 위쪽 벽 출구: (왼쪽 끝에서 떨어진 거리, 폭)
GH_W, GH_H = 180, 85                 # 재배지 (왼쪽 위 구석)
GH_DOOR_W = 30                       # 재배지 오른쪽 벽 출구 폭 (가운데 줄 높이)
GH_BACK_W = 25                       # 재배지 뒷문
GH_LANE = 25                         # 재배지 안 줄 간격
GH_LINE_LEN, GH_LINE_X0 = 90, 45     # 재배지 안 줄(얇은 벽) 길이 · 시작
CH_N, CH_H, CH_D = 4, 20, 30         # 충전소: 칸막이 4개 (길이 30 cm, 간격 20 cm)
MAIN_OFF, WAIT_OFF = 20, 11          # 가운데 길: 다니는 줄 · 대기 줄
WALL = 4                             # 벽 두께 (cm) — 지도에 그릴 때
RES = 0.02                           # 지도 칸 (m)
MARGIN = 0.10

WH = (ROAD_L, ROAD_B, ROAD_L + WH_W, ROAD_B + WH_H)              # 창고 (x0, y0, x1, y1) cm
GH = (0, H - GH_H, GH_W, H)                                      # 재배지
GH_LINE_T = 2                                                     # 재배지 안 줄(얇은 벽) 두께
GH_L1 = H - GH_LANE - GH_LINE_T                                   # 위쪽 줄 벽 아래 면 (위 줄 빈 폭 25)
GH_L2 = GH_L1 - GH_LANE - GH_LINE_T                               # 아래쪽 줄 벽 아래 면 (가운데 줄 빈 폭 25)
GH_MID = GH_L1 - GH_LANE / 2                                      # 재배지 가운데 줄 높이 (빈 곳 정가운데)
GH_BOT = (H - GH_H + WALL + GH_L2) / 2                            # 아래 줄 가운데 (재배지 아래 벽 ~ 아래쪽 줄 벽)
GH_DOOR_Y = (GH_MID - GH_DOOR_W / 2, GH_MID + GH_DOOR_W / 2)     # 출구 = 벽 면과 벽 면 사이 30 cm
CH_X0 = W - CH_D                                                  # 충전 칸 왼쪽 끝
CH_TOP = H - NOTCH_DROP


def walls():
    """벽 = 사각형 목록 (cm, x0 y0 x1 y1). 도면 치수 = 벽 면 ~ 벽 면 사이 빈 폭.
    바깥 벽은 빈 곳 바깥으로, 창고 · 재배지 벽은 상자 안쪽으로 두께를 둔다 → 도로 · 출구 폭이 도면 숫자 그대로."""
    t = WALL
    R = []
    top_r = H - NOTCH_DROP
    R += [(-t, -t, W + t, 0), (-t, -t, 0, H + t), (-t, H, NOTCH_X + t, H + t), (NOTCH_X, top_r, NOTCH_X + t, H + t),
          (NOTCH_X, top_r - 0, W + t, top_r + t), (W, -t, W + t, top_r + t)]
    x0, y0, x1, y1 = WH
    R += [(x0, y0, x1, y0 + t), (x0, y0, x0 + t, y1), (x1 - t, y0, x1, y1)]
    xs = [x0] + [v for d, w in WH_DOORS for v in (x0 + d, x0 + d + w)] + [x1]
    for a, b in zip(xs[0::2], xs[1::2]):
        R.append((a, y1 - t, b, y1))
    gx0, gy0, gx1, gy1 = GH
    R += [(gx0 + GH_BACK_W, gy0, gx1, gy0 + t), (gx1 - t, gy0, gx1, GH_DOOR_Y[0]), (gx1 - t, GH_DOOR_Y[1], gx1, gy1)]
    for yy in (GH_L1, GH_L2):                                        # 재배지 안 줄 두 개
        R.append((GH_LINE_X0, yy, GH_LINE_X0 + GH_LINE_LEN, yy + GH_LINE_T))
    for i in range(CH_N + 1):                                        # 충전소 칸막이 (두께 2 cm)
        y = CH_TOP - i * CH_H
        R.append((CH_X0, y - (2 if i == 0 else 1), W, y + (0 if i == 0 else 1)))
    return R


# ---------- 노드 (m) ----------
def nodes():
    c = lambda v: round(cm(v), 3)
    yb, xl = c(ROAD_B / 2), c(ROAD_L / 2)
    xr = c((WH[2] + W) / 2)                     # 오른쪽 도로 가운데
    ym = c(WH[3] + MAIN_OFF)                    # 가운데 길 다니는 줄 (창고 쪽)
    yw = c(GH[1] - WAIT_OFF)                    # 가운데 길 대기 줄 (재배지 쪽)
    d1 = c(WH[0] + WH_DOORS[0][0] + WH_DOORS[0][1] / 2)
    d2 = c(WH[0] + WH_DOORS[1][0] + WH_DOORS[1][1] / 2)
    gm = c(GH_MID)                              # 재배지 가운데 줄
    gt, gb = c(H - GH_LANE / 2), c(GH_BOT)
    gl, gr = c(GH_BACK_W / 2), c((GH_LINE_X0 + GH_LINE_LEN + GH_W) / 2)   # 왼쪽 세로 줄 = 뒷문 가운데
    n = {
        # 아래 도로
        "B_W": (xl, yb), "B_1": (c(70), yb), "B_2": (c(140), yb), "B_3": (c(210), yb), "B_E": (xr, yb),
        # 왼쪽 도로
        "L_1": (xl, c(70)), "L_2": (xl, c(130)),
        # 가운데 (창고 ~ 재배지 사이)
        "M_W": (xl, ym), "M_1": (c(70), ym), "M_D1": (d1, ym), "M_2": (c((d1 + d2) * 50), ym), "M_D2": (d2, ym),
        "M_3": (c(226), ym), "M_E": (xr, ym),
        # 창고 출구 · 안
        "WD1": (d1, c(WH[3])), "WI1": (d1, c(WH[3] - 20)), "WD2": (d2, c(WH[3])), "WI2": (d2, c(WH[3] - 20)),
        # 오른쪽 도로
        "R_1": (xr, c(70)), "R_2": (xr, c(130)),
        # 재배지 앞 · 출구 · 안 (세 줄 + 양 끝)
        "G_F": (c(GH_W + 25), gm), "G_D": (c(GH_W), gm),
        "G_RT": (gr, gt), "G_RM": (gr, gm), "G_RB": (gr, gb), "G_MT": (c(GH_LINE_X0 + GH_LINE_LEN / 2), gt),
        "G_MM": (c(GH_LINE_X0 + GH_LINE_LEN / 2), gm), "G_MB": (c(GH_LINE_X0 + GH_LINE_LEN / 2), gb),
        "G_LT": (gl, gt), "G_LM": (gl, gm), "G_LB": (gl, gb), "G_BD": (gl, c(GH[1])),   # G_BD = 뒷문
        # 충전소 앞 줄 · 칸 (C1 = 맨 위)
    }
    fx = c(CH_X0 - 22)
    for i in range(CH_N):
        y = c(CH_TOP - (i + 0.5) * CH_H)
        n[f"C{i + 1}F"] = (fx, y)
        n[f"C{i + 1}"] = (c(W - CH_D / 2), y)
    # 대기 노드 (문 근처, 다니는 길 옆으로 비켜 서는 곳)
    n["W_D1"] = (n["M_D1"][0], yw); n["W_D2"] = (n["M_D2"][0], yw)   # 창고 출구 1 · 2 맞은편
    n["W_BD"] = (n["M_1"][0], yw)                                     # 재배지 뒷문 앞 (M_1 위)
    n["W_GD"] = (c(GH_W + 15), c(GH[1] + 15))                          # 재배지 출구 앞 (오른쪽 빈 곳)
    n["C_J"] = (fx, ym)                         # 충전소 앞 줄 아래 끝 = 가운데 길과 만나는 곳
    return n


EDGES = [
    ("B_W", "B_1"), ("B_1", "B_2"), ("B_2", "B_3"), ("B_3", "B_E"),
    ("B_W", "L_1"), ("L_1", "L_2"), ("L_2", "M_W"), ("G_LB", "G_BD"), ("G_BD", "M_W"),
    ("M_W", "M_1"), ("M_1", "M_D1"), ("M_D1", "M_2"), ("M_2", "M_D2"), ("M_D2", "M_3"), ("M_3", "C_J"), ("C_J", "M_E"),
    ("M_D1", "WD1"), ("WD1", "WI1"), ("M_D2", "WD2"), ("WD2", "WI2"),
    ("B_E", "R_1"), ("R_1", "R_2"), ("R_2", "M_E"),
    ("M_3", "G_F"), ("G_F", "G_D"), ("G_D", "G_RM"),
    ("G_RT", "G_RM"), ("G_RM", "G_RB"), ("G_LT", "G_LM"), ("G_LM", "G_LB"),
    ("G_RT", "G_MT"), ("G_MT", "G_LT"), ("G_RM", "G_MM"), ("G_MM", "G_LM"), ("G_RB", "G_MB"), ("G_MB", "G_LB"),
    ("C_J", "C4F"), ("C4F", "C3F"), ("C3F", "C2F"), ("C2F", "C1F"),
    ("C1F", "C1"), ("C2F", "C2"), ("C3F", "C3"), ("C4F", "C4"),
    # 대기 노드
    ("M_D1", "W_D1"), ("M_D2", "W_D2"), ("M_1", "W_BD"), ("G_F", "W_GD"),
]


def make():
    S = walls()
    N = nodes()
    # 지도 (pgm): 벽 = 0, 빈 곳 = 254, 바깥 = 205
    wpx = int(round((cm(W) + 2 * MARGIN) / RES)); hpx = int(round((cm(H) + 2 * MARGIN) / RES))
    ox, oy = -MARGIN, -MARGIN
    px = lambda x, y: ((x - ox) / RES, hpx - (y - oy) / RES)
    img = Image.new("L", (wpx, hpx), 205)
    d = ImageDraw.Draw(img)
    poly = [(0, 0), (W, 0), (W, H - NOTCH_DROP), (NOTCH_X, H - NOTCH_DROP), (NOTCH_X, H), (0, H)]
    d.polygon([px(cm(a), cm(b)) for a, b in poly], fill=254)
    arr = np.asarray(img).copy()
    yy, xx = np.mgrid[0:hpx, 0:wpx]
    cx = (ox + (xx + 0.5) * RES) * 100; cy = (oy + (hpx - yy - 0.5) * RES) * 100      # 칸 가운데 (cm)
    for (a0, b0, a1, b1) in S:
        arr[(cx >= a0) & (cx <= a1) & (cy >= b0) & (cy <= b1)] = 0
    img = Image.fromarray(arr)
    img.save(os.path.join(HERE, "farm_map.pgm"))
    with open(os.path.join(HERE, "farm_map.yaml"), "w") as f:
        f.write(f"image: farm_map.pgm\nmode: trinary\nresolution: {RES}\norigin: [{ox}, {oy}, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
    # 그래프
    occ = np.asarray(img) < 100
    def clearance(x, y):                                # 가장 가까운 벽까지 (m)
        ys, xs = np.nonzero(occ)
        wx = ox + (xs + 0.5) * RES; wy = oy + (hpx - ys - 0.5) * RES
        return float(np.min(np.hypot(wx - x, wy - y)))
    g = {
        "_comment": "make_map.py 가 만듦 (새 도면 2026-12-06). 노드 좌표 m, 지도 farm_map.yaml 과 같은 좌표",
        "map": "farm_map", "origin": [ox, oy],
        "nodes": {k: [v[0], v[1]] for k, v in N.items()},
        "edges": [list(e) for e in EDGES], "oneway": [],
        "clearance_cm": {k: round(clearance(*v) * 100, 1) for k, v in N.items()},
        "drawing": {"walls_cm": S, "size_cm": [W, H]},
        "home_yaw": {f"C{i + 1}": 0.0 for i in range(CH_N)},
        "wait_nodes": ["W_D1", "W_D2", "W_BD", "W_GD"],    # 관제: 다른 로봇에게 길을 비켜 줄 때 가는 곳
        # 로봇 형태별 규칙. basic(일반형) = 모든 길 양방향 · 제자리 회전 가능.
        # basket: 제자리 회전 없는 로봇용 규칙
        #   oneway  : a → b 방향으로만
        #   reverse : 후진해도 되는 길
        "profiles": {"basket": {
            "oneway": [["G_RT", "G_MT"], ["G_MT", "G_LT"], ["G_RM", "G_MM"], ["G_MM", "G_LM"], ["G_RB", "G_MB"], ["G_MB", "G_LB"],
                       ["G_LT", "G_LM"], ["G_LM", "G_LB"], ["G_LB", "G_BD"], ["G_BD", "M_W"], ["G_D", "G_RM"]],
            "reverse": [["WD1", "WI1"], ["M_D1", "WD1"], ["WD2", "WI2"], ["M_D2", "WD2"],          # 창고 안에서 뒤로 나와
                        ["M_1", "M_D1"], ["M_D1", "M_2"], ["M_2", "M_D2"], ["M_D2", "M_3"],
                        ["M_D1", "W_D1"], ["M_D2", "W_D2"], ["M_1", "W_BD"], ["G_F", "W_GD"]] +           # 대기 노드에서 뒤로 나오기      # 가운데 길로 뒤로 꺾어 돌기
                       [[f"C{i + 1}F", f"C{i + 1}"] for i in range(CH_N)] +                       # 충전 칸에서 뒤로 나와
                       [["C1F", "C2F"], ["C2F", "C3F"], ["C3F", "C4F"], ["C4F", "C_J"]],          # 충전소 앞 줄에서 뒤로 꺾기
        }},
    }
    json.dump(g, open(os.path.join(HERE, "graph.json"), "w"), ensure_ascii=False, indent=1)
    low = {k: v for k, v in g["clearance_cm"].items() if v < 9}
    print(f"farm_map.pgm {wpx}×{hpx} px · 노드 {len(N)} · 길 {len(EDGES)} · 벽까지 9 cm 안 되는 노드: {low or '없음'}")
    return g


if __name__ == "__main__":
    make()
