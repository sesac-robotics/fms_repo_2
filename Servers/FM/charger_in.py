"""035: FM_LINK=follow 충전 칸 들어가기 전 자세 잡기 (팀 move_core 의 charger_mode: lidar 순서를 관제에서).

로봇이 접근 노드(CA)에 FollowPath 로 와서 선 뒤:
  room  (그 자리에서 돌 자리가 없으면) 지금 방향 그대로 앞뒤로 조금(±2 ~ 8cm) 움직여 돌 수 있는 곳으로 (팀 charger_room_steps 와 같은 생각)
  turn  CA 에서 바깥(out, 도킹했을 때 바라보는 쪽)을 보도록 제자리 회전. CA 는 창고 · 재배지 밖 (회전 허용).
        돌 방향은 지도(바구니 외형)로 3° 마다 닿는지 보고, 둘 다 되면 짧은 쪽
  line  CA 줄(CA 를 지나는 out 방향 줄)을 따라 좌우를 바로잡으며 앞으로, 충전 V 에서 v_start 떨어진 곳까지
  trim  줄 끝에서 방향을 다시 3° 안으로 (줄 따라가며 좌우를 바로잡느라 몇 도 틀어져 있음)
  cdock 충전 V 라이다 도킹 (로봇 dock.py --target park --topic cdock) — 여기서는 '이제 cdock' 만 알림
ROS 없이 시험할 수 있게 시각 · 위치만 받아 속도 명령과 결과를 돌려준다.
"""

from __future__ import annotations

import math
import os
from dataclasses import dataclass

CHARGER_BACK = float(os.environ.get("FM_CHARGER_BACK", "0.040"))      # 칸 노드 → 도킹했을 때 base (팀 charger_back)
V_START = float(os.environ.get("FM_CHARGER_V_START", "0.48"))         # V 도킹 시작 거리 (라이다 → V 꼭짓점, 팀 charger_v_start)
V_DSTOP = float(os.environ.get("FM_CHARGER_V_DSTOP", "0.202"))        # 도킹 노드 --d-stop (launch charger_stop 20.2cm)


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def charger_plan(ca_xy, slot_xy):
    """(out 방향, CA 에서 줄 따라 앞으로 갈 거리 run_v). 팀 move_core.charger_geom 과 같은 계산"""
    ax, ay = ca_xy
    cx, cy = slot_xy
    out = round(math.atan2(ay - cy, ax - cx) / (math.pi / 2)) * (math.pi / 2)    # 창고 벽이 축에 나란함
    u = (math.cos(out), math.sin(out))
    tx, ty = cx + CHARGER_BACK * u[0], cy + CHARGER_BACK * u[1]
    s_t = (tx - ax) * u[0] + (ty - ay) * u[1]           # 칸 목표 (CA 기준, 음수 = 칸 쪽)
    return out, s_t + V_START - V_DSTOP


def turn_dir(x, y, yaw, out, fits=None, step_deg=3.0):
    """제자리에서 yaw → out 으로 돌 방향 (+1 왼쪽, -1 오른쪽). 지도에 닿으면 그 방향은 안 씀. 둘 다 안 되면 0"""
    err = wrap(out - yaw)
    order = [1, -1] if err >= 0 else [-1, 1]            # 짧은 쪽 먼저
    for sgn in order:
        sweep = err if sgn * err >= 0 else err - sgn * 2 * math.pi
        n = max(1, int(abs(math.degrees(sweep)) / step_deg))
        if fits is None or all(fits(x, y, yaw + sweep * k / n) for k in range(n + 1)):
            return sgn
    return 0


@dataclass
class ChargerIn:
    ca: tuple[float, float]
    out: float
    run_v: float
    started: float
    fits: object = None                 # (x, y, yaw) → 몸이 지도에 들어가나 (footprint.MapFit.fits). None = 검사 안 함
    turn_tol: float = math.radians(3.0)
    max_lat: float = 0.08               # 줄에서 이만큼 넘게 벗어나면 실패 (팀 charger_fwd_max_lat)
    max_start: float = 0.15             # 시작할 때 CA 에서 이만큼 넘게 떨어져 있으면 실패
    speed: float = 0.04
    k_lat: float = 15.0                 # 줄에서 1cm 벗어나면 atan(0.15) ≈ 8.5° 틀어 바로잡음 (팀 charger_line_k)
    max_ang: float = math.radians(8.0)
    timeout: float = 40.0
    room_steps: tuple = (-0.02, 0.02, -0.04, 0.04, -0.06, 0.06, -0.08)   # 돌 자리 찾기: 지금 방향으로 이만큼 (뒤 먼저 = 대개 벽에서 멀어짐)
    phase: str = "start"
    sign: int = 0
    room_to: tuple | None = None        # (시작 x, y, yaw, 움직일 거리)

    def _line(self, pose):
        u = (math.cos(self.out), math.sin(self.out))
        dx, dy = pose[0] - self.ca[0], pose[1] - self.ca[1]
        return dx * u[0] + dy * u[1], -dx * u[1] + dy * u[0]          # (줄 따라 간 거리, 줄에서 왼쪽 거리)

    def tick(self, now, pose):
        """→ (lin, ang, 결과). 결과: None = 계속, 'cdock' = 자세 다 잡음, ('FAIL', 이유)"""
        if pose is None:
            return 0.0, 0.0, ("FAIL", "로봇 위치 없음") if now - self.started > 3.0 else None
        if now - self.started > self.timeout:
            return 0.0, 0.0, ("FAIL", f"충전 칸 앞 자세 잡기 시간 초과 {self.timeout:.0f}s ({self.phase})")
        s, lat = self._line(pose)
        if self.phase == "start":
            if math.hypot(s, lat) > self.max_start:
                return 0.0, 0.0, ("FAIL", f"접근 노드에서 {math.hypot(s, lat) * 100:.1f}cm 떨어져 있음")
            self.phase = "turn"
            # 줄 맞추기 먼저: 돌기 전 방향이 줄과 비스듬하면(대개 직각), 지금 방향으로 앞뒤로 가서 줄 위로 (12-16 ROS 모의:
            #   FollowPath 가 CA4 4cm 앞에서 멈춤 → 돌고 나면 옆 4cm, C4 는 줄 따라 6.7cm 뿐이라 못 바로잡음 → V 시작 옆 7cm)
            sn = math.sin(wrap(pose[2] - self.out))
            if abs(lat) > 0.015 and abs(sn) > 0.5:
                d = -lat / sn
                c, s_ = math.cos(pose[2]), math.sin(pose[2])
                x, y = pose[0] + d * c, pose[1] + d * s_
                if abs(d) <= 0.08 and (self.fits is None or all(self.fits(pose[0] + d * k / 4 * c, pose[1] + d * k / 4 * s_, pose[2])
                                                                for k in range(1, 5))) \
                        and turn_dir(x, y, pose[2], self.out, self.fits) != 0:
                    self.phase, self.room_to = "room", (pose[0], pose[1], pose[2], d)
            self.sign = turn_dir(pose[0], pose[1], pose[2], self.out, self.fits) if self.phase == "turn" else 1
            if self.sign == 0:
                c, s_ = math.cos(pose[2]), math.sin(pose[2])
                for d in self.room_steps:
                    x, y = pose[0] + d * c, pose[1] + d * s_
                    path_ok = self.fits is None or all(self.fits(pose[0] + d * k / 4 * c, pose[1] + d * k / 4 * s_, pose[2]) for k in range(1, 5))   # 지금 자리는 빼고 (이미 서 있음)
                    if path_ok and turn_dir(x, y, pose[2], self.out, self.fits) != 0:
                        self.phase, self.room_to = "room", (pose[0], pose[1], pose[2], d)
                        break
                else:
                    return 0.0, 0.0, ("FAIL", "접근 노드에서 바깥 쪽으로 돌 자리가 없음 (지도, 앞뒤 8cm 안에도 없음)")
        if self.phase == "room":
            x0, y0, yaw0, d = self.room_to
            moved = (pose[0] - x0) * math.cos(yaw0) + (pose[1] - y0) * math.sin(yaw0)
            if abs(moved) < abs(d) - 0.003:
                return math.copysign(0.03, d), 0.0, None
            self.phase = "turn"
            self.sign = turn_dir(pose[0], pose[1], pose[2], self.out, self.fits)
            if self.sign == 0:
                return 0.0, 0.0, ("FAIL", "돌 자리로 움직였지만 여전히 돌 자리가 없음 (지도)")
        if self.phase == "turn":
            err = wrap(self.out - pose[2])
            if abs(err) <= self.turn_tol:
                self.phase = "line"
                return 0.0, 0.0, None
            if err * self.sign < 0 and abs(err) < math.radians(30):      # 거의 다 돌았는데 넘어감 → 가까운 쪽으로 되돌림
                self.sign = 1 if err > 0 else -1
            w = min(0.5, max(0.15, 1.5 * abs(err) if err * self.sign > 0 else 0.5))
            return 0.0, self.sign * w, None
        if self.phase == "line":
            if abs(lat) > self.max_lat:
                return 0.0, 0.0, ("FAIL", f"줄에서 {lat * 100:+.1f}cm 벗어남")
            if s >= self.run_v - 0.003:
                self.phase = "trim"
                return 0.0, 0.0, None
            want = self.out - max(-self.max_ang, min(self.max_ang, math.atan(self.k_lat * lat)))
            ang = max(-0.3, min(0.3, 2.0 * wrap(want - pose[2])))
            return self.speed, ang, None
        if self.phase == "trim":
            err = wrap(self.out - pose[2])
            if abs(err) <= self.turn_tol:
                self.phase = "end"
                return 0.0, 0.0, "cdock"
            return 0.0, math.copysign(min(0.3, max(0.12, 1.5 * abs(err))), err), None
        return 0.0, 0.0, None
