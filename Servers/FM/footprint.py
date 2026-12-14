"""지나가는 노드에서 로봇이 볼 방향이 지도에 들어가는지 (몸 모양 = 로봇 Nav2 footprint, 꼬리 바구니가 17 cm 뒤로 김)
예: EB(1.47, 0.39) 에서 북쪽을 보면 꼬리가 아래 벽(y 0.28)에 닿음 → Nav2 가 "no valid path" (12-11 mate5)"""
from __future__ import annotations

import math
import os
from pathlib import Path

# 로봇 nav2 params 의 footprint (base_footprint 기준, 앞 +x) + footprint_padding 0.005
FOOT = [(0.040, 0.056), (0.040, -0.056), (-0.075, -0.056), (-0.170, -0.040), (-0.170, 0.040), (-0.075, 0.056)]
PAD = 0.005


def _inside(px, py, poly):
    c = False
    for (x0, y0), (x1, y1) in zip(poly, poly[1:] + poly[:1]):
        if (y0 > py) != (y1 > py) and px < x0 + (py - y0) * (x1 - x0) / (y1 - y0):
            c = not c
    return c


def _grow(poly, d):
    """대충 키우기: 가운데에서 바깥쪽으로 d"""
    cx = sum(x for x, _ in poly) / len(poly); cy = sum(y for _, y in poly) / len(poly)
    out = []
    for x, y in poly:
        L = math.hypot(x - cx, y - cy) or 1.0
        out.append((x + d * (x - cx) / L, y + d * (y - cy) / L))
    return out


class MapFit:
    def __init__(self, yaml_path: str | Path):
        import yaml
        from PIL import Image
        y = yaml.safe_load(open(yaml_path))
        im = Image.open(Path(yaml_path).parent / y["image"]).convert("L")
        self.w, self.h = im.size
        self.px = im.load()
        self.res = float(y["resolution"]); self.ox, self.oy = map(float, y["origin"][:2])
        self.neg = int(y.get("negate", 0))
        poly = _grow(FOOT, PAD)
        step = 0.01
        xs = [x for x, _ in poly]; ys = [y for _, y in poly]
        self.pts = [(x, yy) for x in _frange(min(xs), max(xs), step) for yy in _frange(min(ys), max(ys), step) if _inside(x, yy, poly)]
        self.pts += poly

    def blocked(self, x, y):
        i = int((x - self.ox) / self.res); j = self.h - 1 - int((y - self.oy) / self.res)
        if not (0 <= i < self.w and 0 <= j < self.h):
            return True
        v = self.px[i, j]
        if self.neg:
            v = 255 - v
        return v < 250                                   # 벽 · 모름 (Nav2 allow_unknown false)

    def fits(self, x, y, yaw) -> bool:
        c, s = math.cos(yaw), math.sin(yaw)
        return not any(self.blocked(x + c * a - s * b, y + s * a + c * b) for a, b in self.pts)


def _frange(a, b, d):
    n = int((b - a) / d) + 1
    return [a + k * d for k in range(n + 1) if a + k * d <= b + 1e-9]


def load(map_dir: str | None = None):
    """로봇 Nav2 가 쓰는 지도 (MAP_DIR/mate2_clean.yaml, 로봇 ~/mateN/maps 와 같은 파일) → MapFit. 없으면 None (검사 안 함)
    final_map.pgm 은 벽이 더 두꺼워 실제로 되는 모퉁이(R6 동쪽)도 안 된다고 나와서 안 씀"""
    d = Path(map_dir or os.environ.get("MAP_DIR") or Path(__file__).resolve().parents[2] / "Shared/Config/final_map")
    for name in (os.environ.get("FM_NAV_MAP", "mate2_clean.yaml"),):
        if (d / name).exists():
            try:
                return MapFit(d / name)
            except Exception as e:
                print("지도 몸 모양 검사 못 씀:", e)
    return None
