"""작업 진행: 요청(노드/자유좌표 호출 포함) → 배정 → 이동/후진복귀/그래프대기/취소/라이다감시 → 완료 → 충전소."""
from __future__ import annotations

import math
import os
import re
import threading
import time
from collections import deque
from dataclasses import dataclass, field

from aisle_pass_link import AislePassCoordinator
from allocator import RobotView, TaskView, allocate
from call_planner import (
    CALL_SNAP_M,
    CallPlan,
    CallPlanError,
    MotionLeg,
    _plan_reverse_escape,
    plan_straight_back,
    basket_retrace_from_pose,
    build_segment_poses,
    default_cfg_for_profile,
    plan_free_call,
    snap_to_graph,
)
from mapf import Agent, CBS, Plan
from navgraph import HEADING_LIMIT_RAD, STRAIGHT_RAD
from rpp_replay import OccupancyMap1cm
from scan_monitor import RouteCursor
from traffic import TrafficManager, Waiting

PASS_R = 0.10         # 노드에서 이 거리(m) 안이면 지났다고 본다
LEAVE_R = 0.25        # 지나온 노드에서 이만큼 떨어져야 그 노드를 놓는다
ARRIVE_R = 0.15       # Nav2 성공이어도 노드에서 이보다 멀면 도착 아님
HOME_R = 0.20         # 켤 때 충전소에서 이 거리(m) 안이어야 준비됨
LOOKAHEAD = 2         # 한 번에 예약 · 주행할 노드 수
OFFLINE_S = 3.0       # MB · MP 가 이 시간 넘게 없으면 끊김
RETRY_S = 2.0         # 실패한 구간을 다시 보내기까지
CYCLE_S = 1.0         # (MAPF) 서로 기다림이 이만큼 이어져야 교착
HANDOFF_LAG_S = 0.15  # 새 목표를 보내고 로봇이 받아 바꿀 때까지
EXTEND_M = 0.35       # 구간 끝이 이만큼 남으면 다음 구간을 이어 붙인다 (도착 감속 0.18m 전)
EXTEND_RETRY_S = 0.3
DETOUR_S = 4.0        # 서 있는 로봇에 막혀 이만큼 기다리면 돌아갈 길을 찾는다
BATTERY_OK = float(os.environ.get("FM_BATTERY_OK", "80"))   # 이 이상이면 충전 → 작업 대기 (026: 현장 시험은 FM_BATTERY_OK=0)
KEEP_DONE_S = 600.0   # 끝난 작업을 ST 에 남겨 두는 시간
AI_S = 0.2            # AR · AT 주기
INSPECT_S = 1.0       # 순찰 중 AN 주기
INSPECT_DWELL = 2.0   # 포인트에 서서 점검하는 시간
AI_WAIT = 2.0         # AI 답 재요청 주기
AI_DOWN = 10.0        # 순찰 점검 타임아웃
REGISTER_N, LOST_N = 3, 5
KIND_KO = {"load": "상차", "unload": "하차"}
TARGET_KO = {"crop": "작물", "facility": "시설물"}
ANOMALY_KO = {"disease": "병해", "pest": "해충", "wilting": "시듦", "crack": "벽 균열"}
PLANNER = os.environ.get("FM_PLANNER", "reserve")
FM_NAV = os.environ.get("FM_NAV", "poses")
FM_REQUIRE_HOME = os.environ.get("FM_REQUIRE_HOME", "0" if FM_NAV == "follow" else "1") == "1"
# 026: 후진 주차 뒤 충전 V 라이다 도킹(로봇 cdock 노드). lidar = 사용, off = 024 처럼 주차로 끝
FM_CHARGER_DOCK = os.environ.get("FM_CHARGER_DOCK", "lidar")
DOCK_QUIET_RETRY = int(os.environ.get("FM_DOCK_QUIET_RETRY", "2"))   # 026: 알림 없이 다시 시도할 칸 도킹 실패 횟수
# 026: 칸 도킹 직전 구간은 접근 노드가 아니라 칸 정면(통로 선 위)에서 끝낸다. Nav2 도킹의 staging pose 와 같은 역할
AUTO_DONE_S = float(os.environ.get("FM_AUTO_DONE_S", "0"))   # 026 현장 시험: 상하차 대기 뒤 이 초가 지나면 완료 자동 (0 = 끔)
UNDOCK_YAW_TOL_DEG = 30.0      # 026: 칸 나오기 뒤 다음 간선 방향과 이보다 틀어져 있으면 나오기를 다시 시킨다
FM_DOCK_STAGE = os.environ.get("FM_DOCK_STAGE", "1") != "0"
GOING = ("TO_STOP", "TO_POINT", "TO_CALL", "DOCKING", "TO_CHARGER")
MOVING = {"load": "TO_STOP", "patrol": "TO_POINT", "follow": "TO_CALL"}


class FmError(Exception):
    """HTTP 오류로 나갈 것: code + 사람이 읽는 메시지."""
    def __init__(self, code: int, detail: str):
        super().__init__(detail)
        self.code, self.detail = code, detail


@dataclass
class Task:
    id: int
    type: str                               # load · patrol · follow
    user: int
    user_name: str
    requested_at: float
    stops: list[dict] = field(default_factory=list)
    route_id: str | None = None
    points: list[str] = field(default_factory=list)
    found: dict = field(default_factory=dict)
    location_id: str | None = None
    person_id: str | None = None
    wait_reason: str | None = None
    # 자유 좌표 호출 · 그래프 대기 · 취소 구분 확장 필드
    requested_xy: tuple[float, float] | None = None
    anchor_node: str | None = None
    target_robot_id: int | None = None
    planned_xy: list[float] | None = None
    planned_yaw: float | None = None
    actual_xy: list[float] | None = None
    actual_yaw: float | None = None
    stop_mode: str | None = None            # CALL_ARRIVED | GRAPH_WAIT | None
    graph_wait_reason: str | None = None
    click_distance_m: float | None = None
    cancel_kind: str | None = None          # waiting_cancel | in_progress_stop | replaced
    status: str = "WAITING"                 # WAITING → ASSIGNED → IN_PROGRESS → COMPLETED | CANCELED
    robot_id: int | None = None
    assigned_at: float | None = None
    started_at: float | None = None
    finished_at: float | None = None
    current: int = 0

    def places(self):
        if self.stops:
            return [s["location_id"] for s in self.stops]
        if self.points:
            return self.points
        return [self.location_id or self.anchor_node]

    def json(self):
        d = {
            k: getattr(self, k)
            for k in (
                "id", "type", "status", "user", "user_name", "robot_id",
                "requested_at", "assigned_at", "started_at", "finished_at", "cancel_kind",
            )
        }
        if self.type == "load":
            return d | {"current": self.current, "stops": [dict(s) for s in self.stops]}
        if self.type == "patrol":
            return d | {"current": self.current, "route_id": self.route_id, "points": list(self.points), "anomalies": len(self.found)}
        return d | {
            "location_id": self.location_id,
            "person_id": self.person_id,
            "wait_reason": self.wait_reason,
            "requested_xy": list(self.requested_xy) if self.requested_xy else None,
            "planned_xy": self.planned_xy,
            "planned_yaw": self.planned_yaw,
            "actual_xy": self.actual_xy,
            "actual_yaw": self.actual_yaw,
            "stop_mode": self.stop_mode,
            "graph_wait_reason": self.graph_wait_reason,
            "click_distance_m": self.click_distance_m,
        }


@dataclass
class Robot:
    id: int
    charger: str
    node: str
    state: str = "INIT"
    task: Task | None = None
    goal: str | None = None
    path: list[str] = field(default_factory=list)
    segment: list[str] = field(default_factory=list)
    leaving: list = field(default_factory=list)
    docking: tuple | None = None
    cmd: int | None = None
    canceling_cmd: int | None = None
    pending_after_cancel: tuple | None = None          # ("STOP", return_home) | ("REPLACE", next_task_id) | ("SCAN_PAUSE", reason)
    handoff: tuple[str, int | None] | None = None      # (new goal, replacement task ID or None for return)
    drive_cursor: RouteCursor | None = None
    drive_reverse: bool = False
    retry_at: float | None = None
    extend_at: float = -math.inf
    wait: object = None
    wait_since: float | None = None
    gave_way: int = 0
    failed: bool = False
    fail_what: str = ""                      # 026: 실패 알림을 띄운 일 (재시도 성공 알림용)
    dock_fail_n: int = 0                      # 026: 같은 칸 도킹 연속 실패 횟수
    after_undock: bool = False                # 026: 칸 나오기 직후 첫 주행 (접근 노드로 되돌아가지 않음)
    battery: float | None = None
    localized: bool = False
    x: float | None = None
    y: float | None = None
    yaw: float | None = None
    tf_x: float | None = None
    tf_y: float | None = None
    tf_yaw: float | None = None
    tf_stamp_ns: int = 0
    seen: float | None = None
    ai_no: int | None = None
    ai_at: float = -1e9
    since: float = 0.0
    ai_loc: str | None = None
    answered: bool = False
    ai_down: bool = False
    hits: tuple = (None, 0)
    misses: int = 0
    online: bool | None = None
    # 자유 좌표 호출 · 후진 복귀 · 라이다 감시 상태
    nav_cfg: dict = field(default_factory=dict)
    map_verified: bool | None = None
    map_verify_detail: str = ""
    call_plan: CallPlan | None = None
    call_leg_idx: int = 0
    active_custom_leg: MotionLeg | None = None
    call_entry_points: list[tuple[float, float]] | None = None
    scan_waiting: bool = False
    scan_reason: str | None = None
    scan_resume_poses: list[tuple[float, float, float]] | None = None
    scan_cursor: object = None
    aisle_pass: AislePassCoordinator | None = None


class Manager:
    def __init__(
        self,
        g,
        data: dict,
        driver,
        robots: dict[int, str],
        clock=time.time,
        ai=None,
        occ_map: OccupancyMap1cm | None = None,
    ):
        self.g, self.data, self.driver, self.clock, self.ai = g, data, driver, clock, ai
        self.occ_map = occ_map
        if self.occ_map is None and os.environ.get("MAP_DIR"):
            self.occ_map = OccupancyMap1cm.from_map_dir(os.environ["MAP_DIR"], data.get("map_meta"))
        self.map_version = f"{getattr(g, 'map_name', 'map')}:{self.occ_map.sha256[:12] if self.occ_map else 'nohash'}"
        self.routes = {r["id"]: r["points"] for r in data["routes"]}
        self.places = {l["id"]: l for l in data["locations"]}
        self.lock = threading.RLock()
        self.tm = TrafficManager(g)
        ap_auto = os.environ.get("FM_AISLE_PASS_AUTO", "0") == "1"
        self.robots = {
            i: Robot(
                i,
                n,
                n,
                path=[n],
                nav_cfg=default_cfg_for_profile(g.profile_of(i), i, data),
                aisle_pass=AislePassCoordinator(i, auto=ap_auto),
            )
            for i, n in robots.items()
        }
        for r in self.robots.values():
            self.tm.place(r.id, r.node)
        self.tasks: dict[int, Task] = {}
        self._events: deque = deque(maxlen=200)
        self.logs: deque = deque(maxlen=1000)
        self.on_trace = None
        self._seq = self._cmd = self._log_id = 0
        self.mapf = CBS(g) if PLANNER == "mapf" else None
        self.plan: Plan | None = None
        self.plan_idx: dict[int, int] = {}
        self.plan_sig, self.plan_dirty, self.plan_off = None, False, None
        self._cyc = None

    # ================= 웹 API 입구 =================
    def create_task(self, b: dict) -> dict:
        """TK 작업 요청 (등록 지점 및 자유 좌표 호출·대체 호출 지원)."""
        user, name, role = self._who(b)
        make = {"load": self._load, "patrol": self._patrol, "follow": self._follow}.get(
            b.get("type") if isinstance(b.get("type"), str) else None
        )
        if make is None:
            raise FmError(400, "작업 종류는 load · patrol · follow 입니다")
        what = make(b, role)
        replace_flag = bool(b.get("replace"))
        replace_tid = b.get("replace_task_id") if type(b.get("replace_task_id")) is int else None

        with self.lock:
            t = Task(len(self.tasks) + 1, b["type"], user, name, self.clock(), **what)
            self.tasks[t.id] = t
            self._trace(
                "TK",
                task=t.id,
                type=t.type,
                user=name,
                places=t.places(),
                requested_xy=list(t.requested_xy) if t.requested_xy else None,
                replace=replace_flag or replace_tid,
            )

            # 실행 중 작업 대체 호출 처리
            if t.type == "follow" and (replace_flag or replace_tid is not None):
                old_task = self._find_replaceable_task(user, role, replace_tid, t.target_robot_id)
                if old_task is not None and old_task.robot_id is not None:
                    r = self.robots[old_task.robot_id]
                    t.target_robot_id = r.id
                    self._replace_running_task(r, old_task, t)
                    return t.json()

            self._allocate()
            return t.json()

    def _find_replaceable_task(self, user: int, role: str, replace_tid: int | None, robot_id: int | None) -> Task | None:
        if replace_tid is not None:
            old = self._my_task(replace_tid, user, role)
            if old.status in ("ASSIGNED", "IN_PROGRESS"):
                return old
            return None
        cands = [
            tk for tk in self.tasks.values()
            if tk.status in ("ASSIGNED", "IN_PROGRESS")
            and (robot_id is None or tk.robot_id == robot_id)
            and (role == "admin" or tk.user == user)
        ]
        return sorted(cands, key=lambda x: x.id)[-1] if cands else None

    def _uses(self, loc):
        return (
            self.places[loc].get("uses", [])
            if isinstance(loc, str) and loc in self.places and self._node(loc) in self.g.nodes
            else []
        )

    def _load(self, b, role):
        stops = b.get("stops")
        if not isinstance(stops, list) or not 1 <= len(stops) <= 20:
            raise FmError(400, "지점을 1개 이상 고르세요")
        out = []
        for s in stops:
            loc, kind = (s.get("location_id"), s.get("kind")) if isinstance(s, dict) else (None, None)
            if "load" not in self._uses(loc):
                raise FmError(400, f"상하차할 수 없는 지점입니다: {loc}")
            if kind not in ("load", "unload"):
                raise FmError(400, "kind 는 load 또는 unload 입니다")
            out.append({"location_id": loc, "kind": kind, "done": False})
        return {"stops": out}

    def _patrol(self, b, role):
        if role != "admin":
            raise FmError(403, "순찰은 관리자만 요청할 수 있습니다")
        rid = b.get("route_id")
        if not isinstance(rid, str) or rid not in self.routes:
            raise FmError(400, f"없는 순찰 경로입니다: {rid}")
        return {"route_id": rid, "points": list(self.routes[rid])}

    def _follow(self, b, role):
        target_rid = b.get("robot_id")
        if target_rid is not None:
            if type(target_rid) is not int or target_rid not in self.robots:
                raise FmError(400, f"유효하지 않은 로봇 번호입니다: {target_rid}")
        if "x" in b and "y" in b and b.get("x") is not None and b.get("y") is not None:
            x_raw, y_raw = b.get("x"), b.get("y")
            if not (isinstance(x_raw, (int, float)) and isinstance(y_raw, (int, float)) and math.isfinite(x_raw) and math.isfinite(y_raw)):
                raise FmError(400, "호출 좌표 x, y 는 유한한 숫자여야 합니다")
            tx, ty = float(x_raw), float(y_raw)
            prof = self.g.profile_of(target_rid) if target_rid else "CARRIER_210"
            try:
                gap, ta, tb, _, snap = snap_to_graph(self.g, prof, (tx, ty), self.occ_map)
            except CallPlanError as exc:
                raise FmError(400, str(exc))
            if math.isinf(gap):
                raise FmError(400, f"클릭 지점 ({tx:.3f}, {ty:.3f})에서 벽을 지나지 않고 닿는 연결선이 {CALL_SNAP_M * 100:.0f}cm 안에 없습니다")
            if gap > CALL_SNAP_M:
                raise FmError(400, f"클릭 지점이 그래프 연결선에서 {gap * 100:.1f}cm 떨어져 있습니다 (허용 {CALL_SNAP_M * 100:.0f}cm)")
            anchor = ta if math.dist(snap, (self.g.nodes[ta].x, self.g.nodes[ta].y)) <= math.dist(snap, (self.g.nodes[tb].x, self.g.nodes[tb].y)) else tb
            return {
                "location_id": None,
                "requested_xy": (round(tx, 3), round(ty, 3)),
                "anchor_node": anchor,
                "target_robot_id": target_rid,
            }

        loc = b.get("location_id")
        if "call" not in self._uses(loc):
            raise FmError(400, f"호출할 수 없는 지점입니다: {loc}")
        return {"location_id": loc, "target_robot_id": target_rid}

    def stop_done(self, tid: int, b: dict) -> dict:
        """SD 상하차 완료."""
        user, _, role = self._who(b, need_name=False)
        with self.lock:
            t = self._my_task(tid, user, role)
            r = self.robots.get(t.robot_id)
            if t.status != "IN_PROGRESS" or r is None or r.state != "LOAD_WAIT":
                raise FmError(409, "로봇이 상하차 대기가 아닙니다")
            if type(b.get("robot_no")) is not int or b["robot_no"] != r.id:
                raise FmError(400, "로봇 번호가 다릅니다")
            self._finish_stop(t, r)
            return t.json()

    def _finish_stop(self, t, r, auto: bool = False) -> None:
        t.stops[t.current]["done"] = True
        self._trace("SD", task=t.id, robot=r.id, place=t.stops[t.current]["location_id"], auto=auto)
        self._log("상하차 완료", r, t, t.current + 1, t.stops[t.current]["location_id"], {"robot_no": r.id, "auto": auto})
        self._show(r, "")
        if t.current + 1 < len(t.stops):
            t.current += 1
            loc = t.stops[t.current]["location_id"]
            self._event("STATUS", "다음 지점으로 이동", t, r, {"location_id": loc})
            self._go(r, loc, "TO_STOP")
        else:
            self._complete(r, "운반 완료", {})

    def follow(self, tid: int, b: dict) -> dict:
        """FL 추종/호출 중단 · 재개 · 완료."""
        user, _, role = self._who(b, need_name=False)
        if b.get("action") not in ("pause", "resume", "done"):
            raise FmError(400, "action 은 pause · resume · done 입니다")
        with self.lock:
            t = self._my_task(tid, user, role)
            r = self.robots.get(t.robot_id)
            allowed_states = ("FOLLOWING", "FOLLOW_WAIT", "REGISTERING", "GRAPH_WAIT") if b["action"] == "done" else ("FOLLOWING", "FOLLOW_WAIT")
            ok = {"pause": t.wait_reason != "paused", "resume": t.wait_reason == "paused", "done": True}[b["action"]]
            if t.type != "follow" or t.status != "IN_PROGRESS" or r is None or r.state not in allowed_states or not ok:
                raise FmError(409, "지금은 할 수 없는 동작입니다")
            self._trace("FL", task=t.id, robot=r.id, action=b["action"])
            self._log({"pause": "추종 중단", "resume": "추종 재개", "done": "추종 종료"}[b["action"]], r, t)
            if b["action"] == "pause":
                self._follow_wait(r, "paused", "PAUSED", "추종 중단")
            elif b["action"] == "resume":
                self._follow_go(r, "RESUMED", 0.0, 0.0)
            else:
                if r.state in ("FOLLOWING", "FOLLOW_WAIT"):
                    self._mf(r, "STOP", "NONE")
                self._complete(r, "호출/추종 완료" if r.state in ("REGISTERING", "GRAPH_WAIT") else "추종 완료", {}, rejoin=True)
            return t.json()

    def cancel(self, tid: int, b: dict) -> dict:
        """TC 작업 취소 (배정 전 WAITING 작업 전용 — 실행 중 정지와 의미 구분)."""
        user, _, role = self._who(b, need_name=False)
        with self.lock:
            t = self._my_task(tid, user, role)
            if t.status != "WAITING":
                raise FmError(409, "로봇이 배정된 작업은 요청 취소(DELETE) 대신 실행 중 정지(/stop)를 사용하세요")
            t.status, t.finished_at, t.cancel_kind = "CANCELED", self.clock(), "waiting_cancel"
            self._trace("TC", task=t.id, kind="waiting_cancel")
            self._event("DONE", "배정 대기 작업 취소", t, None, {"cancel_kind": "waiting_cancel"})
            return t.json()

    def stop_task(self, tid: int, b: dict) -> dict:
        """TS 실행 중 작업 정지/취소: 활성 목표 취소 응답을 확인한 뒤 안전 정차(점유 유지) 또는 귀환."""
        user, _, role = self._who(b, need_name=False)
        return_home = bool(b.get("return_home", False))
        with self.lock:
            t = self._my_task(tid, user, role)
            if t.status == "WAITING":
                return self.cancel(tid, b)
            if t.status not in ("ASSIGNED", "IN_PROGRESS") or t.robot_id is None:
                raise FmError(409, "실행 중인 작업이 아닙니다")
            r = self.robots[t.robot_id]
            self._trace("TS", task=t.id, robot=r.id, active_cmd=r.cmd, return_home=return_home)
            self._discard_handoff(r)
            if return_home and self._request_handoff(r, r.charger):
                return t.json()
            if r.cmd is not None:
                self._begin_cancel(r, ("STOP", return_home), pin_reason=f"작업 #{t.id} 실행 중 정지 중")
            else:
                self._finalize_stopped_task(r, t, cancel_kind="in_progress_stop", return_home=return_home)
            return t.json()

    def _replace_running_task(self, r: Robot, old_task: Task, new_task: Task) -> None:
        self._trace("REPLACE_REQ", robot=r.id, old_task=old_task.id, new_task=new_task.id, active_cmd=r.cmd)
        self._discard_handoff(r)
        if new_task.requested_xy is None and self._request_handoff(r, self._node(new_task.places()[0]), new_task.id):
            return
        if r.cmd is not None:
            self._begin_cancel(r, ("REPLACE", new_task.id), pin_reason=f"대체 호출 #{new_task.id} 전환 정지 중")
        else:
            self._finalize_stopped_task(r, old_task, cancel_kind="replaced", return_home=False)
            self._assign_direct(r, new_task)

    def stop_return(self, rid: int, b: dict) -> dict:
        _, _, role = self._who(b, need_name=False)
        if role != "admin":
            raise FmError(403, "복귀 중인 로봇은 관리자만 정지할 수 있습니다")
        with self.lock:
            r = self.robots.get(rid)
            if r is None:
                raise FmError(404, "없는 로봇입니다")
            if r.state != "TO_CHARGER" or r.docking:
                raise FmError(409, "그래프 복귀 중인 로봇만 정지할 수 있습니다")
            if r.cmd is not None:
                self._begin_cancel(r, ("STOP_RETURN", None), pin_reason="복귀 정지 중")
            else:
                self._finish_return_stop(r)
            return {"robot_id": rid, "canceling": r.canceling_cmd is not None}

    def _finish_return_stop(self, r: Robot) -> None:
        pose = self._live_pose(r)
        if pose is not None:
            self._sync_stopped_node_and_pins(r, pose, reason="복귀 중 정차 위치 통로 점유")
        self._clear_motion(r)
        r.path = [r.node]
        self._set(r, "IDLE")
        self._event("STATUS", "충전소 복귀 정지", None, r, {})

    def _discard_handoff(self, r: Robot) -> None:
        if r.handoff is None:
            return
        _, next_id = r.handoff
        r.handoff = None
        if r.task is not None and r.task.wait_reason == "handoff":
            r.task.wait_reason = None
        t = self.tasks.get(next_id)
        if t is not None and t.status == "WAITING":
            t.status, t.finished_at = "CANCELED", self.clock()
            t.cancel_kind = "waiting_cancel"
            self._event("DONE", "대체 호출 취소", t, r, {"cancel_kind": t.cancel_kind})

    def _request_handoff(self, r: Robot, goal: str, next_id: int | None = None) -> bool:
        cursor = r.drive_cursor
        if (self.mapf is not None or r.task is None or not r.segment or r.cmd is None
                or r.canceling_cmd is not None or r.docking or r.call_plan is not None
                or r.scan_waiting or r.drive_reverse or cursor is None or cursor.index == 0):
            return False
        r.handoff = (goal, next_id)
        r.task.wait_reason = "handoff"
        self._try_handoff(r, cursor)
        return True

    def _forward_tail(self, r: Robot, cursor: RouteCursor) -> list[tuple[float, float, float]] | None:
        """교체할 경로의 앞부분. 새 목표가 로봇에 닿을 때까지 움직일 거리만큼 앞에서 시작해 첫 점이 뒤에 남지 않게 한다."""
        tail = cursor.remaining_poses()
        pose = self._live_pose(r)
        if (self.occ_map is None or not cursor.matched or cursor.lost or len(tail) < 2 or pose is None
                or math.dist(pose[:2], tail[0][:2]) > PASS_R):
            return None
        lead = float(r.nav_cfg["v"]) * HANDOFF_LAG_S
        c, s = math.cos(pose[2]), math.sin(pose[2])
        while len(tail) > 2 and (tail[0][0] - pose[0]) * c + (tail[0][1] - pose[1]) * s < lead:
            tail = tail[1:]
        return tail

    def _join_extension(self, r: Robot, tail: list, path: list[str]) -> tuple[list, int] | None:
        """tail 끝(path[0])에서 다음 구간을 한꺼번에 예약하고 이어 붙인다. 안 되면 예약을 그대로 두고 None."""
        anchor = path[0]
        node = self.g.nodes[anchor]
        if math.dist(tail[-1][:2], (node.x, node.y)) > 0.01:
            return None
        end = min(LOOKAHEAD, len(path) - 1)
        while end < len(path) - 1 and self.g.turn_angle(*path[end - 1:end + 2]) > STRAIGHT_RAD:
            if "reverse_park" in self.g.node_roles.get(path[end], ()):
                break
            end += 1
        for i in range(1, end + 1):
            if self.g.is_dock_edge(path[i - 1], path[i]):
                end = i - 1
                break
            if "reverse_park" in self.g.node_roles.get(path[i], ()):
                end = i
                break
        if end == 0:
            return None

        extension, reverse = build_segment_poses(self.g, r.id, path[1:end + 1], tail[-1], (anchor, node.x, node.y))
        if reverse or abs(math.remainder(extension[0][2] - tail[-1][2], math.tau)) > STRAIGHT_RAD:
            return None
        joined = self._stage_for_dock(tail + extension[1:], path[end], path[end + 1] if end + 1 < len(path) else None)
        field = self.g.map_meta.get("field_validation", {})
        padding = r.nav_cfg["footprint_padding"]
        sample_step = None
        if field.get("robot") == r.id:
            padding += field["extra_padding_m"]
            sample_step = field["sample_step_m"]
        try:
            self.occ_map.check_static_poses(joined, r.nav_cfg["footprint"], padding=padding, sample_step=sample_step)
        except ValueError:
            return None
        if any(self._queued(r, nid) for nid in path[1:end + 1]):
            return None
        others = {o.id: o.path for o in self.robots.values()}
        nxt = path[end + 1] if end + 1 < len(path) else None
        if self.tm.reserve_extension(r.id, path[:end + 1], others, nxt) is not None:
            return None
        return joined, end

    def _try_extend(self, r: Robot) -> None:
        """바구니형이 전진 구간 끝에서 감속하기 전에 다음 구간을 예약해 이어 붙인다. 막혀 있으면 원래대로 구간 끝에서 선다."""
        cursor = r.drive_cursor
        if (FM_NAV != "follow" or self.mapf is not None or r.cmd is None or not r.segment or cursor is None
                or r.drive_reverse or r.docking or r.handoff is not None or r.retry_at is not None
                or self.g.profile_of(r.id) != "CARRIER_210" or not self._ready(r)):
            return
        path = r.path[len(r.segment):]
        remaining = cursor.distance[-1] - cursor.distance[cursor.index]
        if (len(path) < 2 or path[0] != r.segment[-1] or not ARRIVE_R < remaining <= EXTEND_M
                or "reverse_park" in self.g.node_roles.get(path[0], ())
                or self.clock() - r.extend_at < EXTEND_RETRY_S):
            return
        r.extend_at = self.clock()
        tail = self._forward_tail(r, cursor)
        joined = self._join_extension(r, tail, path) if tail else None
        if joined is None:
            return
        poses, end = joined
        r.segment.extend(path[1:end + 1])
        self._trace("ROUTE_EXTEND", robot=r.id, anchor=path[0], prefix=len(tail), segment=list(r.segment))
        self._send_nav(r, prebuilt=poses)

    def _try_handoff(self, r: Robot, cursor: RouteCursor) -> None:
        goal, next_id = r.handoff
        tail = self._forward_tail(r, cursor)
        if tail is None:
            return
        anchor = r.segment[-1]
        path = self.g.astar(anchor, goal, profile=self.g.profile_of(r.id), heading=tail[-1][2])
        joined = self._join_extension(r, tail, path) if len(path) > 1 else None
        if joined is None:
            return
        joined, end = joined

        old = r.task
        kind = "replaced" if next_id is not None else "return_home"
        old.status, old.cancel_kind, old.finished_at, old.wait_reason = "CANCELED", kind, self.clock(), None
        self._record_run_audit(r, old, outcome=kind.upper())
        self._event("DONE", "경로 전환 중 이전 작업 종료", old, r, {"cancel_kind": kind})
        r.handoff = None
        r.goal, r.path = goal, [r.node, *r.segment, *path[1:]]
        r.segment.extend(path[1:end + 1])
        r.task = self.tasks.get(next_id)
        if r.task is None:
            self._set(r, "TO_CHARGER")
        else:
            r.task.status, r.task.robot_id, r.task.assigned_at = "ASSIGNED", r.id, self.clock()
            self._set(r, "TO_CALL")
            self._event("ASSIGNED", f"로봇 {r.id}번 배정", r.task, r, {})
        self._trace("ROUTE_HANDOFF", robot=r.id, anchor=anchor, prefix=len(tail), path=list(r.path))
        self._send_nav(r, prebuilt=joined)

    def _finish_handoff_at_node(self, r: Robot) -> None:
        _, next_id = r.handoff
        r.handoff = None
        next_task = self.tasks.get(next_id)
        if next_task is not None and next_task.status != "WAITING":
            r.task.wait_reason = None
            self._advance(r)
            return
        kind = "replaced" if next_task else "return_home"
        self._finalize_stopped_task(r, r.task, cancel_kind=kind, return_home=next_task is None)
        if next_task is not None:
            self._assign_direct(r, next_task)

    def _begin_cancel(self, r: Robot, after_action: tuple, pin_reason: str) -> None:
        """활성 목표에 취소 명령을 보내고, 현재 점유한 모든 노드와 구역을 고정해 종료 응답 전 해제를 막는다."""
        occupied_nodes, occupied_zones = self._current_occupation(r)
        self.tm.pin_occupation(r.id, occupied_nodes, occupied_zones, reason=pin_reason)
        active_no = r.cmd
        r.canceling_cmd = active_no
        r.pending_after_cancel = after_action
        r.retry_at = None
        if r.task:
            r.task.wait_reason = "canceling"
        if active_no is not None and hasattr(self.driver, "cancel_nav"):
            self.driver.cancel_nav(r.id, active_no)

    def _current_occupation(self, r: Robot) -> tuple[set[str], set[str]]:
        nodes = {r.node} | {p for p, _ in r.leaving} | {n for _, n in r.leaving} | set(r.segment)
        zones = {self.g.nodes[n].zone for n in nodes if n in self.g.nodes and self.g.nodes[n].zone}
        way = [r.node] + r.segment
        zones |= {self.g.zone_of_edge(a, b) for a, b in zip(way, way[1:]) if a in self.g.nodes and b in self.g.nodes}
        if r.call_plan is not None:
            nodes.add(r.call_plan.anchor_node)
            az = self.g.zone_of_edge(*r.call_plan.anchor_edge)
            if az:
                zones.add(az)
        zones.discard(None)
        return nodes, zones

    def _finalize_stopped_task(self, r: Robot, t: Task, *, cancel_kind: str, return_home: bool) -> None:
        pose = self._live_pose(r)
        if pose is not None:
            t.actual_xy = [round(pose[0], 3), round(pose[1], 3)]
            t.actual_yaw = round(pose[2], 4)
            self._sync_stopped_node_and_pins(r, pose, reason=f"작업 #{t.id} 정차 위치 통로 점유")
        t.status = "CANCELED"
        t.cancel_kind = cancel_kind
        t.finished_at = self.clock()
        t.wait_reason = None
        self._record_run_audit(r, t, outcome=cancel_kind.upper())
        r.task = None
        self._clear_motion(r)
        self._show(r, "")
        label = "대체 호출로 이전 작업 종료" if cancel_kind == "replaced" else "실행 중 작업 정지 완료"
        self._event("DONE", label, t, r, {"cancel_kind": cancel_kind, "actual_xy": t.actual_xy})
        if return_home:
            self._go(r, r.charger, "TO_CHARGER", rejoin=True)
        else:
            r.path = [r.node]
            self._set(r, "IDLE")

    def _clear_motion(self, r: Robot) -> None:
        self._discard_handoff(r)
        r.goal = None
        r.segment = []
        r.leaving = []
        r.docking = None
        r.dock_fail_n = 0
        r.after_undock = False
        r.call_plan = None
        r.active_custom_leg = None
        r.scan_waiting = False
        r.scan_reason = None
        r.scan_resume_poses = None
        r.scan_cursor = None
        r.drive_cursor = None
        r.drive_reverse = False
        if r.aisle_pass is not None:
            r.aisle_pass.cancel()
        r.wait = r.wait_since = None
        r.retry_at = None
        self.tm.release_all(r.id, r.node)

    def _sync_stopped_node_and_pins(self, r: Robot, pose: tuple[float, float, float], reason: str) -> None:
        """정지한 실제 좌표에서 가장 가까운 활성 간선/노드를 찾아 현재 점유 노드와 통로 구역을 유지한다."""
        prof = self.g.profile_of(r.id)
        try:
            gap, a, b, _, _ = snap_to_graph(self.g, prof, (pose[0], pose[1]), self.occ_map)
        except CallPlanError:
            return
        nearest = a if math.dist((pose[0], pose[1]), (self.g.nodes[a].x, self.g.nodes[a].y)) <= math.dist((pose[0], pose[1]), (self.g.nodes[b].x, self.g.nodes[b].y)) else b
        old_node = r.node
        r.node = nearest
        self.tm.place(r.id, nearest)
        if old_node != nearest and self.tm.node_holder.get(old_node) == r.id and math.dist((pose[0], pose[1]), (self.g.nodes[old_node].x, self.g.nodes[old_node].y)) > LEAVE_R:
            if old_node not in self.tm.pinned_nodes.get(r.id, set()):
                del self.tm.node_holder[old_node]
        zones = {z for z in (self.g.zone_of_edge(a, b), self.g.nodes[nearest].zone) if z}
        pin_nodes = {nearest}
        if gap > 0.04:
            pin_nodes |= {a, b}
        self.tm.clear_pins(r.id, keep_node=nearest)
        self.tm.pin_occupation(r.id, pin_nodes, zones, reason=reason)

    def _my_task(self, tid, user, role):
        t = self.tasks.get(tid)
        if t is None:
            raise FmError(404, "없는 작업입니다")
        if role != "admin" and user != t.user:
            raise FmError(403, "요청한 사람만 누를 수 있습니다")
        return t

    def _complete(self, r, text, data, rejoin=False):
        t, r.task = r.task, None
        t.status, t.finished_at, t.wait_reason = "COMPLETED", self.clock(), None
        self._record_run_audit(r, t, outcome="COMPLETED")
        r.call_plan = None
        r.active_custom_leg = None
        r.scan_cursor = None
        if r.aisle_pass is not None:
            r.aisle_pass.cancel()
        self._show(r, "")
        self._event("DONE", text, t, r, data)
        self._go(r, r.charger, "TO_CHARGER", rejoin)

    def state(self, after: int = 0) -> dict:
        """ST 상태 조회."""
        with self.lock:
            now = self.clock()
            robots = []
            for r in self.robots.values():
                pose = self._live_pose(r)
                vis_path = self._visual_path(r)
                robots.append({
                    "id": r.id,
                    "profile": self.g.profile_of(r.id),
                    "state": r.state,
                    "x": pose[0] if (r.localized and pose) else None,
                    "y": pose[1] if (r.localized and pose) else None,
                    "yaw": pose[2] if (r.localized and pose) else None,
                    "battery": None if r.battery is None else round(r.battery),
                    "charging": r.state == "CHARGING",
                    "online": self._online(r),
                    "task_id": r.task.id if r.task else None,
                    "path": vis_path,
                    "canceling": r.canceling_cmd is not None,
                    "scan_wait": r.scan_reason if r.scan_waiting else None,
                    "aisle_pass": r.aisle_pass.snapshot() if r.aisle_pass else None,
                    "reserved": self.tm.reserved_snapshot(r.id),
                    "wait": (
                        {
                            "node": r.wait.want,
                            "by": r.wait.blocker,
                            "reason": getattr(r.wait, "reason", ""),
                            "order": getattr(r.wait, "order", False),
                        }
                        if r.wait
                        else None
                    ),
                    "giving_way": r.id in self.tm.retreating or r.id in self.tm.yield_to,
                })
            tasks = [t.json() for t in self.tasks.values() if t.finished_at is None or now - t.finished_at <= KEEP_DONE_S]
            return {
                "robots": robots,
                "tasks": tasks,
                "queue": [t.id for t in self.tasks.values() if t.status == "WAITING"],
                "farm": [],
                "map_version": self.map_version,
                "events": [dict(e) for e in self._events if e["seq"] > after],
                "last_seq": self._seq,
                "ts": now,
            }

    def _visual_path(self, r: Robot) -> list[list[float]]:
        if r.active_custom_leg is not None:
            return [[round(x, 3), round(y, 3)] for x, y in r.active_custom_leg.points[::3]]
        if r.call_plan is not None and r.call_leg_idx < len(r.call_plan.legs):
            pts = r.call_plan.legs[r.call_leg_idx].points
            return [[round(x, 3), round(y, 3)] for x, y in pts[::3]]
        if r.drive_cursor is not None and r.cmd is not None:
            return [[x, y] for x, y, _ in r.drive_cursor.remaining_poses()]
        return [[self.g.nodes[n].x, self.g.nodes[n].y] for n in r.path[1:]] if r.goal else []

    def log_list(self, robot_id=None, task_id=None, event_type=None, since=None, until=None, before=None, limit=100) -> dict:
        for d in (since, until):
            if d is not None and not re.fullmatch(r"\d{4}-\d\d-\d\d(T\d\d:\d\d)?", d):
                raise FmError(400, "날짜 형식은 2026-11-29 또는 2026-11-29T14:00 입니다")
        with self.lock:
            out = [
                dict(x)
                for x in reversed(self.logs)
                if (robot_id is None or x["robot_id"] == robot_id)
                and (task_id is None or x["task_id"] == task_id)
                and (event_type is None or x["event_type"] == event_type)
                and (before is None or x["log_id"] < before)
                and (since is None or x["logged_at"] >= since)
                and (until is None or x["logged_at"][:len(until)] <= until)
            ]
        return {"logs": out[:limit], "next_before": out[limit - 1]["log_id"] if len(out) > limit else None}

    def _log(self, event_type, r, t=None, stop_order=None, point=None, detail=None):
        self._log_id += 1
        at = time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(self.clock() + 9 * 3600))
        self.logs.append({
            "log_id": self._log_id,
            "logged_at": at,
            "robot_id": r.id,
            "task_id": t.id if t else None,
            "stop_order": stop_order,
            "point_code": point,
            "event_type": event_type,
            "detail": detail,
        })

    def _record_run_audit(
        self,
        r: Robot,
        t: Task | None,
        *,
        outcome: str,
        error_code: int = 0,
        error_msg: str = "",
        cmd_sign_flips: int = 0,
    ) -> None:
        pose = self._live_pose(r)
        snap = self.tm.reserved_snapshot(r.id)
        audit = {
            "map_version": self.map_version,
            "profile": self.g.profile_of(r.id),
            "outcome": outcome,
            "requested_xy": list(t.requested_xy) if (t and t.requested_xy) else None,
            "planned_xy": t.planned_xy if t else None,
            "planned_yaw_deg": round(math.degrees(t.planned_yaw), 1) if (t and t.planned_yaw is not None) else None,
            "actual_xy": [round(pose[0], 3), round(pose[1], 3)] if pose else None,
            "actual_yaw_deg": round(math.degrees(pose[2]), 1) if pose else None,
            "tf_stamp_ns": r.tf_stamp_ns,
            "cmd_sign_flips": cmd_sign_flips,
            "error_code": error_code,
            "error_msg": error_msg,
            "reserved_nodes": snap["nodes"],
            "reserved_zones": snap["zones"],
        }
        self._trace("AUDIT", robot=r.id, task=t.id if t else None, **audit)
        self._log("주행 기록", r, t, point=(t.location_id or t.anchor_node) if t else r.node, detail=audit)

    def _trace(self, what, **d):
        if self.on_trace is not None:
            try:
                self.on_trace({"t": self.clock(), "what": what, **d})
            except Exception:
                pass

    def _show(self, r, text):
        self._trace("MD", robot=r.id, text=text)
        self.driver.display(r.id, text)

    def _live_pose(self, r: Robot) -> tuple[float, float, float] | None:
        if r.tf_x is not None and r.tf_y is not None and r.tf_yaw is not None:
            return (r.tf_x, r.tf_y, r.tf_yaw)
        if r.x is not None and r.y is not None and r.yaw is not None:
            return (r.x, r.y, r.yaw)
        return None

    # ================= 로봇 콜백 =================
    def on_battery(self, rid: int, percent: float) -> None:
        with self.lock:
            r = self.robots.get(rid)
            if r and math.isfinite(percent):
                r.battery = round(float(percent), 1)
                self._heard(r)

    def on_pose(self, rid: int, localized: bool, x: float, y: float, yaw: float) -> None:
        with self.lock:
            r = self.robots.get(rid)
            if r is None:
                return
            self._heard(r)
            r.localized = bool(localized) and all(map(math.isfinite, (x, y, yaw)))
            if r.localized:
                r.x, r.y, r.yaw = float(x), float(y), float(yaw)

    def on_tf_pose(self, rid: int, x: float, y: float, yaw: float, stamp_ns: int = 0) -> None:
        with self.lock:
            r = self.robots.get(rid)
            if r is None or not all(map(math.isfinite, (x, y, yaw))):
                return
            self._heard(r)
            r.tf_x, r.tf_y, r.tf_yaw, r.tf_stamp_ns = float(x), float(y), float(yaw), int(stamp_ns)
            if r.drive_cursor is not None:
                r.drive_cursor.matched = r.drive_cursor.locate((x, y))
            if not r.localized:
                r.localized = True
                r.x, r.y, r.yaw = float(x), float(y), float(yaw)

    def on_robot_config(self, rid: int, cfg: dict) -> None:
        with self.lock:
            r = self.robots.get(rid)
            if r is None:
                return
            r.nav_cfg.update(cfg)
            self._trace("ROBOT_CFG", robot=rid, v=cfg.get("v"), rotate=cfg.get("rotate"), reverse=cfg.get("reverse"), reverse_v=cfg.get("rev", {}).get("v"), exact=cfg.get("exact_verified"))

    def on_map_verified(self, rid: int, ok: bool, detail: str) -> None:
        with self.lock:
            r = self.robots.get(rid)
            if r is None:
                return
            r.map_verified, r.map_verify_detail = ok, detail
            self._trace("MAP_VERIFY", robot=rid, ok=ok, detail=detail, expected=self.map_version)
            if not ok:
                self._event("ALERT", f"로봇 {rid}번 지도 불일치: {detail}", r.task, r, {"reason": "map_mismatch"})

    def on_robot_event(self, rid: int, event: str, battery: float) -> None:
        with self.lock:
            r = self.robots.get(rid)
            if r is None:
                return
            self._heard(r)
            self._trace("ME", robot=rid, event=event, battery=round(float(battery), 1))
            if event in ("ESTOP_ON", "ESTOP_OFF"):
                self._event("ALERT", f"로봇 {rid}번 " + ("비상 정지" if event == "ESTOP_ON" else "비상 정지 풀림"), r.task, r, {"reason": "estop"})

    def robot_heard(self, rid: int, kind: str, data: dict) -> None:
        with self.lock:
            self._trace("HEARD", robot=rid, kind=kind, data=data)

    def robot_sent(self, rid: int, kind: str, data: dict) -> None:
        with self.lock:
            self._trace(kind, robot=rid, **data)

    def on_odom(self, rid: int, vx: float, vy: float, wz: float) -> None:
        with self.lock:
            r = self.robots.get(rid)
            if r is not None and r.aisle_pass is not None:
                if all(map(math.isfinite, (vx, vy, wz))):
                    r.aisle_pass.on_odom(self.clock(), float(vx), float(vy), float(wz))

    def on_aisle_pass_state(self, rid: int, payload: dict) -> None:
        with self.lock:
            r = self.robots.get(rid)
            if r is not None and r.aisle_pass is not None and isinstance(payload, dict):
                r.aisle_pass.on_remote_state(self.clock(), payload)

    def aisle_pass_request_for(self, rid: int) -> dict | None:
        with self.lock:
            r = self.robots.get(rid)
            if r is None or r.aisle_pass is None or r.aisle_pass.request_payload is None:
                return None
            return dict(r.aisle_pass.request_payload)

    def is_aisle_pass_driving(self, rid: int) -> bool:
        with self.lock:
            r = self.robots.get(rid)
            return bool(
                r
                and r.aisle_pass
                and (r.aisle_pass.phase in ("DRIVING", "SETTLING") or r.aisle_pass.midway)
            )

    def control_aisle_pass(self, rid: int, b: dict) -> dict:
        """AP 온보드 025 좁은길/선반 비켜 가기 허가 · 취소."""
        user, _, role = self._who(b, need_name=False)
        action = b.get("action")
        if action not in ("approve", "cancel"):
            raise FmError(400, "action 은 approve · cancel 입니다")
        with self.lock:
            r = self.robots.get(rid)
            if r is None or r.aisle_pass is None:
                raise FmError(404, f"없는 로봇입니다: {rid}")
            if role != "admin" and (r.task is None or r.task.user != user):
                raise FmError(403, "담당 작업자 또는 관리자만 제어할 수 있습니다")
            if action == "cancel":
                r.aisle_pass.cancel()
                self._trace("AISLE_PASS_CANCEL", robot=rid)
                self._event("STATUS", f"로봇 {rid}번 좁은길 비켜 가기 취소", r.task, r, {"action": "cancel"})
                return {"robot_id": rid, "aisle_pass": r.aisle_pass.snapshot()}
            if not r.scan_waiting or r.canceling_cmd is not None or r.call_plan is not None:
                raise FmError(409, "그래프 주행 중 장애물 일시 정지 상태에서만 비켜 가기를 허가할 수 있습니다")
            pose = self._live_pose(r)
            if pose is None:
                raise FmError(409, "로봇의 현재 위치를 확인할 수 없습니다")
            ok, msg = r.aisle_pass.approve(self.clock(), pose, token=b.get("token"))
            if not ok:
                raise FmError(409, msg)
            self._trace("AISLE_PASS_GO", robot=rid, token=r.aisle_pass.token, room_m=round(r.aisle_pass.room_m, 3))
            self._log("좁은길 비켜 가기 허가", r, r.task, detail={"token": r.aisle_pass.token, "room_m": round(r.aisle_pass.room_m, 3)})
            self._event("STATUS", msg, r.task, r, {"action": "approve", "aisle_pass": r.aisle_pass.snapshot()})
            return {"robot_id": rid, "aisle_pass": r.aisle_pass.snapshot(), "message": msg}

    # ---------- 라이다 지연 · 동적 장애물 감시 연동 ----------
    def is_scan_waiting(self, rid: int) -> bool:
        with self.lock:
            r = self.robots.get(rid)
            return bool(r and r.scan_waiting)

    def on_scan_block(
        self,
        rid: int,
        cmd_no: int,
        reason: str,
        hit_detail: str | None = None,
        *,
        cursor=None,
    ) -> None:
        with self.lock:
            r = self.robots.get(rid)
            if r is None or r.cmd != cmd_no or r.canceling_cmd is not None:
                return
            r.scan_waiting = True
            r.scan_reason = reason
            r.scan_cursor = cursor
            if r.aisle_pass is not None:
                r.aisle_pass.reset()
                r.aisle_pass.midway = False
            self._trace("SCAN_PAUSE", robot=rid, no=cmd_no, reason=reason, hit=hit_detail)
            self._event("STATUS", f"라이다 일시 정지 ({reason})", r.task, r, {"scan_reason": reason, "hit": hit_detail})
            self._begin_cancel(r, ("SCAN_PAUSE", reason), pin_reason=f"라이다 대기({reason})")

    def on_scan_clear(self, rid: int, remaining_poses: list[tuple[float, float, float]], wall_ratio: float | None = None) -> None:
        with self.lock:
            r = self.robots.get(rid)
            if r is None or not r.scan_waiting or r.canceling_cmd is not None or r.cmd is not None:
                return
            if self.is_aisle_pass_driving(rid):
                return
            pose = self._live_pose(r)
            if pose is None or len(remaining_poses) < 2:
                return
            # 재개 전 현재 자세와 남은 경로 시작점 일치 및 점유 구간 유지 확인
            if math.hypot(pose[0] - remaining_poses[0][0], pose[1] - remaining_poses[0][1]) > 0.12:
                return
            if self.occ_map is not None:
                try:
                    self.occ_map.check_static_poses(
                        remaining_poses, r.nav_cfg["footprint"], padding=float(r.nav_cfg.get("footprint_padding", 0.005))
                    )
                except ValueError:
                    return
            if r.aisle_pass is not None:
                r.aisle_pass.cancel()
            r.scan_waiting = False
            r.scan_reason = None
            r.scan_cursor = None
            r.scan_resume_poses = remaining_poses
            self._trace("SCAN_RESUME", robot=rid, poses=len(remaining_poses), wall_ratio=wall_ratio)
            self._event("STATUS", "통로 비어 있음 확인 · 주행 재개", r.task, r, {"wall_ratio": wall_ratio})
            self._send_resume_poses(r, remaining_poses)

    def _send_resume_poses(self, r: Robot, poses: list[tuple[float, float, float]]) -> None:
        self._cmd += 1
        r.cmd = self._cmd
        is_rev = r.active_custom_leg.reverse if r.active_custom_leg is not None else r.drive_reverse
        if r.active_custom_leg is None:
            self._track_drive_path(r, poses, is_rev)
        self._trace("MN_RESUME", robot=r.id, no=r.cmd, count=len(poses), reverse=is_rev)
        self.driver.navigate(r.id, r.cmd, [], prebuilt_poses=poses, reverse=is_rev)

    # ---------- 액션 수락 · 결과 ----------
    def nav_accepted(self, rid: int, no: int) -> None:
        self._accepted(rid, no)

    def dock_accepted(self, rid: int, no: int) -> None:
        self._accepted(rid, no)

    def _accepted(self, rid, no):
        with self.lock:
            r = self._mine(rid, no)
            if r and r.task and r.task.status == "ASSIGNED":
                r.task.status, r.task.started_at = "IN_PROGRESS", self.clock()

    def nav_result(
        self,
        rid: int,
        no: int,
        ok: bool,
        *,
        status: str | None = None,
        error_code: int = 0,
        error_msg: str = "",
        actual_pose: tuple[float, float, float] | None = None,
        tf_stamp_ns: int = 0,
        cmd_sign_flips: int = 0,
    ) -> None:
        with self.lock:
            r = self.robots.get(rid)
            if r is None:
                return
            if no != r.cmd and no != r.canceling_cmd:
                self._trace("MN_STALE_IGNORED", robot=rid, no=no, active_cmd=r.cmd, canceling_cmd=r.canceling_cmd)
                return
            if actual_pose is not None and all(map(math.isfinite, actual_pose)):
                r.tf_x, r.tf_y, r.tf_yaw = float(actual_pose[0]), float(actual_pose[1]), float(actual_pose[2])
                r.x, r.y, r.yaw = r.tf_x, r.tf_y, r.tf_yaw
                r.localized = True
                if tf_stamp_ns:
                    r.tf_stamp_ns = int(tf_stamp_ns)

            # 1) 취소 대기 중이던 명령의 종료 응답 처리 (종료 확인 후에만 다음 상태로 전이)
            if r.canceling_cmd is not None and no == r.canceling_cmd:
                if r.cmd == no:
                    r.cmd = None
                r.canceling_cmd = None
                after = r.pending_after_cancel
                r.pending_after_cancel = None
                self._trace(
                    "MN_CANCEL_DONE",
                    robot=r.id,
                    no=no,
                    status=status or ("SUCCEEDED" if ok else "CANCELED"),
                    after=after[0] if after else None,
                    at=self._pose_xy_round(r),
                )
                if after is not None:
                    kind_after, payload = after
                    if kind_after == "SCAN_PAUSE":
                        # 라이다 정지 완료: 점유는 그대로 고정한 채 on_scan_clear 대기
                        return
                    if kind_after == "STOP" and r.task is not None:
                        self._finalize_stopped_task(r, r.task, cancel_kind="in_progress_stop", return_home=bool(payload))
                        return
                    if kind_after == "STOP_RETURN":
                        self._finish_return_stop(r)
                        return
                    if kind_after == "REPLACE":
                        if r.task is not None:
                            self._finalize_stopped_task(r, r.task, cancel_kind="replaced", return_home=False)
                        next_t = self.tasks.get(payload)
                        if next_t is not None and next_t.status == "WAITING":
                            self._assign_direct(r, next_t)
                        else:
                            self._allocate()
                        return
                return

            # 2) 이미 지나간 이전 명령의 지연 결과는 새 작업을 건드리지 않고 무시
            r_mine = self._mine(rid, no)
            if r_mine is None or r.docking:
                self._trace("MN_STALE_IGNORED", robot=rid, no=no, active_cmd=r.cmd, canceling_cmd=r.canceling_cmd)
                return

            r.cmd = None
            st_str = status or ("SUCCEEDED" if ok else "ABORTED")
            self._trace(
                "MN_OK" if ok else "MN_FAIL",
                robot=r.id,
                no=no,
                status=st_str,
                error_code=error_code,
                error_msg=error_msg,
                sign_flips=cmd_sign_flips,
                at=self._pose_xy_round(r),
            )

            # 3) 자유 좌표 호출 · 후진 복귀 다단계 구간 결과 처리
            if r.active_custom_leg is not None:
                self._handle_custom_leg_result(r, ok, st_str, error_code, error_msg, cmd_sign_flips)
                return

            # 4) 일반 그래프 구간 주행 결과 처리
            if ok and r.segment and not self._near(r, r.segment[-1], ARRIVE_R) and not self._near_drive_end(r):
                r.retry_at = self.clock() + 0.5
                return
            if ok:
                self._recovered(r)
                r.after_undock = False
                while r.segment:
                    self._pass(r)
                self._release(r, all_=True)
                # 그래프 위를 정상 이동하기 시작하면 이전 오프그래프 고정 핀 해제
                self.tm.clear_pins(r.id, keep_node=r.node)
                self._advance(r)
            elif r.segment:
                self._record_run_audit(r, r.task, outcome="NAV_FAILED", error_code=error_code, error_msg=error_msg, cmd_sign_flips=cmd_sign_flips)
                self._fail(r, "주행", f"코드 {error_code} {error_msg}".strip() if (error_code or error_msg) else "")

    def _pose_xy_round(self, r: Robot):
        p = self._live_pose(r)
        return [round(p[0], 3), round(p[1], 3)] if p else None

    def _handle_custom_leg_result(
        self,
        r: Robot,
        ok: bool,
        status: str,
        error_code: int,
        error_msg: str,
        cmd_sign_flips: int,
    ) -> None:
        leg = r.active_custom_leg
        plan = r.call_plan
        t = r.task
        pose = self._live_pose(r)
        gx, gy, gyaw = leg.poses[-1]
        xy_tol = max(0.07, float(r.nav_cfg.get("xy_tol", 0.05)) + 0.025)
        yaw_tol = max(math.radians(16.0), float(r.nav_cfg.get("yaw_tol", 0.12)) + math.radians(5.0))
        pos_err = math.hypot(pose[0] - gx, pose[1] - gy) if pose else math.inf
        yaw_err = abs(math.remainder(pose[2] - gyaw, math.tau)) if pose else math.inf

        if not ok or pos_err > xy_tol or (leg.kind == "forward" and yaw_err > yaw_tol):
            detail = f"구간({leg.kind}) 실패: status={status} code={error_code} 위치오차={pos_err * 100:.1f}cm 방향오차={math.degrees(yaw_err):.1f}° {error_msg}".strip()
            if pose is not None:
                self._sync_stopped_node_and_pins(r, pose, reason=f"호출 실패 정차({detail[:30]})")
            self._record_run_audit(r, t, outcome="CALL_LEG_FAILED", error_code=error_code, error_msg=detail, cmd_sign_flips=cmd_sign_flips)
            self._fail(r, "호출 주행", detail)
            return

        self._recovered(r)
        if leg.kind == "retrace":
            # 오프그래프 진입 경로를 후진으로 되짚어 그래프로 복귀 완료
            r.call_entry_points = None
        r.active_custom_leg = None
        r.call_leg_idx += 1

        if plan is not None and r.call_leg_idx < len(plan.legs):
            # 다음 단계(예: retrace -> forward, escape -> forward) 진행
            self._advance_call_plan(r)
            return

        # 모든 구간 완료!
        r.call_plan = None
        if plan is not None and plan.stop_mode in ("NODE_GOAL", "NODE_ESCAPE"):
            if pose is not None:
                self._align_node_along_heading(r, pose, reason="후진 복귀/탈출 후 그래프 합류")
            r.call_entry_points = None
            target_goal = r.goal or r.charger
            self._go(r, target_goal, r.state, rejoin=False, allow_escape=False)
            return

        if r.state == "TO_CHARGER":
            r.node = r.charger
            self.tm.clear_pins(r.id, keep_node=r.node)
            self.tm.release_all(r.id, r.node)
            self.tm.place(r.id, r.node)
            self._arrived(r)
            return

        if plan is not None and t is not None:
            if pose is not None:
                t.actual_xy = [round(pose[0], 3), round(pose[1], 3)]
                t.actual_yaw = round(pose[2], 4)
            r.node = plan.anchor_node
            self.tm.clear_pins(r.id, keep_node=r.node)
            self.tm.release_all(r.id, r.node)
            self.tm.place(r.id, r.node)
            edge_zone = self.g.zone_of_edge(*plan.anchor_edge)
            pin_zones = {z for z in (edge_zone, self.g.nodes[plan.anchor_node].zone) if z}
            pin_nodes = {plan.anchor_node} | ({plan.anchor_edge[0], plan.anchor_edge[1]} if plan.stop_mode == "CALL_ARRIVED" else set())
            self.tm.pin_occupation(
                r.id,
                pin_nodes,
                pin_zones,
                reason="그래프 연결선 대기 정차 중" if plan.stop_mode == "GRAPH_WAIT" else "그래프 밖 호출 지점 정차 중(후진 복귀 대기)",
            )
            r.call_entry_points = plan.entry_points if plan.stop_mode == "CALL_ARRIVED" else None
            if t.status == "ASSIGNED":
                t.status, t.started_at = "IN_PROGRESS", self.clock()

            if plan.stop_mode == "GRAPH_WAIT":
                t.wait_reason = "graph_wait"
                self._set(r, "GRAPH_WAIT")
                actual_click_cm = (
                    math.dist((pose[0], pose[1]), plan.requested_xy) * 100.0 if pose else plan.click_distance_m * 100.0
                )
                msg = (
                    f"그래프 연결선에서 대기 중 · {plan.graph_wait_reason} · "
                    f"실제 정차 ({t.actual_xy[0]:.3f}, {t.actual_xy[1]:.3f}) · 클릭 지점까지 {actual_click_cm:.1f}cm"
                )
                self._show(r, "그래프 대기")
                self._event("STATUS", msg, t, r, {"stop_mode": "GRAPH_WAIT", "actual_xy": t.actual_xy, "click_distance_cm": round(actual_click_cm, 1)})
                self._record_run_audit(r, t, outcome="GRAPH_WAIT", cmd_sign_flips=cmd_sign_flips)
            else:
                t.wait_reason = None
                r.hits, r.ai_at = (None, 0), -1e9
                self._set(r, "REGISTERING")
                self._show(r, "앞에 서세요")
                self._event("STATUS", "호출 지점 도착 · 로봇 앞에 서세요", t, r, {"stop_mode": "CALL_ARRIVED", "actual_xy": t.actual_xy})
                self._record_run_audit(r, t, outcome="CALL_ARRIVED", cmd_sign_flips=cmd_sign_flips)

    def dock_result(self, rid: int, no: int, ok: bool, message: str = "") -> None:
        with self.lock:
            r = self._mine(rid, no)
            if r is None or not r.docking:
                return
            if r.canceling_cmd is not None and r.canceling_cmd == no:
                return                                  # 정지 요청 중: 드라이버의 취소 응답(nav_result)으로 마무리
            r.cmd = None
            self._trace("MK_OK" if ok else "MK_FAIL", robot=r.id, no=no, message=message)
            if r.docking[0] == "CHARGE":
                r.docking = None
                self._set(r, "CHARGING")
                self._show(r, "")
                if ok:
                    self._log("충전 시작", r, detail={"battery": round(r.battery) if r.battery is not None else None, "dock": "lidar"})
                else:
                    self._event("ALERT", f"로봇 {r.id}번 충전 V 도킹 실패: {message}. 충전 단자 확인 필요", None, r,
                                {"reason": "charger_dock_fail", "message": message})
                return
            if ok and r.docking[0] == "OUT":
                bad = self._undock_misaligned(r)
                if bad:
                    ok, message = False, bad
                    self._trace("MK_CHECK", robot=r.id, no=no, message=bad)
            if not ok:
                r.dock_fail_n += 1
                if r.dock_fail_n <= DOCK_QUIET_RETRY and not r.failed:
                    # 칸 앞 위치·각도가 조금 어긋나 도킹 노드가 멈춘 경우가 많다. 몇 번은 조용히 다시 시도한다
                    r.retry_at = self.clock() + RETRY_S
                    self._event("STATUS", f"칸 도킹 다시 시도 {r.dock_fail_n}/{DOCK_QUIET_RETRY}: {message}", r.task, r,
                                {"reason": "dock_retry", "message": message})
                    return
                self._fail(r, "도킹", message)
                return
            self._recovered(r)
            r.dock_fail_n = 0
            way, r.docking = r.docking, None
            if way[0] == "IN" and r.task:
                self._log("도킹 완료", r, r.task, r.task.current + 1, r.task.stops[r.task.current]["location_id"])
            r.segment = [r.path[1]]
            self._pass(r)
            self._release(r, all_=True)
            r.after_undock = way[0] == "OUT"
            self._advance(r)

    # ================= AI 콜백 =================
    def register_result(self, rid: int, no: int, res) -> None:
        with self.lock:
            r = self._asked(rid, no)
            if r is None or r.state != "REGISTERING":
                return
            found, theta, dist = self._seen_person(res)
            pid = res.get("person_id") if found else None
            if not isinstance(pid, str):
                r.hits = (None, 0)
                return
            r.hits = (pid, r.hits[1] + 1 if r.hits[0] == pid else 1)
            if r.hits[1] >= REGISTER_N:
                r.task.person_id = pid
                self._show(r, "인식 완료")
                self._log("추종 등록", r, r.task, detail={"person_id": pid})
                self._follow_go(r, "NONE", theta, dist)

    def track_result(self, rid: int, no: int, res) -> None:
        with self.lock:
            r = self._asked(rid, no)
            if r is None or r.state not in ("FOLLOWING", "FOLLOW_WAIT") or r.task.wait_reason == "paused":
                return
            found, theta, dist = self._seen_person(res)
            if not found:
                r.misses += 1
                if r.misses >= LOST_N and r.state == "FOLLOWING":
                    self._log("추종자 놓침", r, r.task, detail={"frames": LOST_N})
                    self._follow_wait(r, "lost", "LOST", "추종자 찾는 중")
                return
            r.misses = 0
            if r.state == "FOLLOW_WAIT":
                self._log("추종자 찾음", r, r.task)
                self._follow_go(r, "FOUND", theta, dist)
            else:
                self._mf(r, "UPDATE", "NONE", theta, dist)

    def inspect_result(self, rid: int, no: int, res) -> None:
        with self.lock:
            r = self._asked(rid, no)
            if r is None or r.task is None or r.task.type != "patrol":
                return
            dets = res.get("detections") if isinstance(res, dict) else None
            if not isinstance(dets, list):
                return
            r.ai_down = False
            t, loc = r.task, r.ai_loc
            if r.state == "INSPECTING" and loc == t.points[t.current]:
                r.answered = True
            for d in dets:
                target, kind, score = (d.get("target"), d.get("kind"), d.get("score")) if isinstance(d, dict) else (None, None, None)
                if (
                    not isinstance(target, str)
                    or target not in TARGET_KO
                    or not isinstance(kind, str)
                    or not isinstance(score, (int, float))
                    or not math.isfinite(score)
                ):
                    continue
                key = (loc, target, kind)
                if key not in t.found:
                    t.found[key] = score
                    self._log(
                        "이상 감지",
                        r,
                        t,
                        t.points.index(loc) + 1,
                        loc,
                        {"target": target, "kind": kind, "score": score, "text": f"{loc} {TARGET_KO[target]} {ANOMALY_KO.get(kind, kind)}"},
                    )

    def _asked(self, rid, no):
        r = self.robots.get(rid)
        if r is None or r.ai_no is None or r.ai_no != no:
            return None
        r.ai_no = None
        return r

    @staticmethod
    def _seen_person(res):
        if not isinstance(res, dict) or res.get("found") is not True:
            return False, 0.0, 0.0
        v = res.get("theta_deg"), res.get("distance_m")
        if not all(isinstance(x, (int, float)) and math.isfinite(x) for x in v):
            return False, 0.0, 0.0
        return True, float(v[0]), float(v[1])

    def _mf(self, r, action, reason, theta=0.0, dist=0.0):
        if action != "UPDATE":
            self._trace("MF", robot=r.id, action=action, reason=reason, person=r.task.person_id)
        self.driver.follow(r.id, action, reason, r.task.person_id, theta, dist)

    def _follow_go(self, r, reason, theta, dist):
        r.task.wait_reason, r.misses = None, 0
        self.tm.clear_pins(r.id, keep_node=r.node)
        self._set(r, "FOLLOWING")
        self._mf(r, "START", reason, theta, dist)
        self._event("STATUS", "추종 중", r.task, r, {"wait_reason": None})

    def _follow_wait(self, r, why, reason, text):
        r.task.wait_reason = why
        self._set(r, "FOLLOW_WAIT")
        self._mf(r, "PAUSE", reason)
        self._event("STATUS", text, r.task, r, {"wait_reason": why})

    def _set(self, r, state):
        if r.state != state:
            r.state, r.since = state, self.clock()

    # ================= 주기 루프 (0.1s) =================
    def tick(self) -> None:
        with self.lock:
            for r in self.robots.values():
                on = self._online(r)
                if r.online is not None and on != r.online:
                    self._event("ALERT", f"로봇 {r.id}번 " + ("다시 연결" if on else "통신 끊김"), r.task, r, {"reason": "online" if on else "offline"})
                    r.online = on
                if r.state == "INIT" and self._ready(r) and r.battery is not None:
                    h = self.g.nodes[r.charger]
                    pose = self._live_pose(r)
                    if pose and math.hypot(pose[0] - h.x, pose[1] - h.y) <= HOME_R:
                        r.state = "IDLE"
                    elif pose and not FM_REQUIRE_HOME:
                        self._sync_stopped_node_and_pins(r, pose, reason="현장 초기 위치 대기")
                        r.path = [r.node]
                        r.state = "IDLE"
                if (AUTO_DONE_S > 0 and r.state == "LOAD_WAIT" and r.task is not None
                        and r.task.status == "IN_PROGRESS" and self.clock() - r.since >= AUTO_DONE_S):
                    self._finish_stop(r.task, r, auto=True)       # 026 현장 시험: 상하차 완료 자동
                if r.state == "CHARGING" and r.battery is not None and r.battery >= BATTERY_OK:
                    r.state = "IDLE"
                    self._log("충전 완료", r, detail={"battery": round(r.battery)})
            self._allocate()
            self._mapf_update()
            for r in sorted(self.robots.values(), key=self._prio):
                if r.canceling_cmd is not None:
                    continue
                if r.scan_waiting:
                    self._step_aisle_pass(r)
                    continue
                if r.call_plan is not None:
                    self._advance_call_plan(r)
                    continue
                self._check_pass(r)
                self._release(r)
                self._try_extend(r)
                self._advance(r)
            self._unblock()
            for r in self.robots.values():
                self._ask_ai(r)
                self._track_place(r)

    def _step_aisle_pass(self, r: Robot) -> None:
        """그래프 주행 중 동적 장애물 정지 시 온보드 025(graph_pass) 프로토콜 상태 머신을 갱신한다."""
        if (
            r.aisle_pass is None
            or r.cmd is not None
            or r.canceling_cmd is not None
            or r.call_plan is not None
            or r.active_custom_leg is not None
            or r.state not in ("TO_STOP", "TO_POINT", "TO_CHARGER", "TO_CALL")
        ):
            return
        pose = self._live_pose(r)
        if pose is None:
            return
        now = self.clock()
        if (
            r.aisle_pass.phase == "IDLE"
            and r.scan_reason == "진행 경로의 장애물 감지"
            and r.scan_cursor is not None
            and r.aisle_pass.remote_fresh(now)
        ):
            started, _ = r.aisle_pass.start_probe_if_eligible(
                now,
                r.scan_cursor.poses,
                r.scan_cursor.distance,
                r.scan_cursor.index,
                pose,
            )
            if started:
                self._trace("AISLE_PASS_PROBE", robot=r.id, token=r.aisle_pass.token, room_m=round(r.aisle_pass.room_m, 3))

        if r.aisle_pass.phase in ("IDLE", "FAILED"):
            return

        ev, rem_poses, msg = r.aisle_pass.step(
            now,
            pose,
            r.scan_cursor,
            self.occ_map,
            r.nav_cfg["footprint"],
            padding=float(r.nav_cfg.get("footprint_padding", 0.005)),
        )
        if ev == "OFFERED":
            self._trace("AISLE_PASS_OFFERED", robot=r.id, token=r.aisle_pass.token, room_m=round(r.aisle_pass.room_m, 3))
            self._event("STATUS", msg, r.task, r, {"aisle_pass": r.aisle_pass.snapshot()})
        elif ev == "AUTO_GO":
            self._trace("AISLE_PASS_AUTO_GO", robot=r.id, token=r.aisle_pass.token, room_m=round(r.aisle_pass.room_m, 3))
            self._event("STATUS", msg, r.task, r, {"aisle_pass": r.aisle_pass.snapshot()})
        elif ev == "REJOIN_READY" and rem_poses:
            r.scan_waiting = False
            r.scan_reason = None
            r.scan_resume_poses = rem_poses
            self._trace("AISLE_PASS_REJOIN", robot=r.id, poses=len(rem_poses), message=msg)
            self._log("좁은길 비켜 가기 재합류", r, r.task, detail={"poses": len(rem_poses), "message": msg})
            self._event("STATUS", msg, r.task, r, {"rejoin_poses": len(rem_poses)})
            self._send_resume_poses(r, rem_poses)
        elif ev == "ABORTED":
            self._trace("AISLE_PASS_ABORT", robot=r.id, message=msg)
            self._event("ALERT", f"로봇 {r.id}번 좁은길 비켜 가기 중단: {msg}", r.task, r, {"reason": "aisle_pass_aborted", "message": msg})

    # ================= 배정 및 이동 계획 =================
    def _assign_direct(self, r: Robot, t: Task) -> None:
        t.status, t.robot_id, t.assigned_at, r.task = "ASSIGNED", r.id, self.clock(), t
        self._event("ASSIGNED", f"로봇 {r.id}번 배정", t, r, {})
        self._trace("ASSIGN", task=t.id, robot=r.id, direct=True)
        if t.requested_xy is not None:
            self._start_free_call(r, t)
        else:
            self._go(r, t.places()[0], MOVING[t.type])

    def _allocate(self):
        free = [r for r in self.robots.values() if r.state in ("INIT", "IDLE") and r.canceling_cmd is None and self._can_work(r)]
        deferred = {r.handoff[1] for r in self.robots.values() if r.handoff is not None}
        waiting = [t for t in self.tasks.values() if t.status == "WAITING" and t.id not in deferred]

        # 특정 로봇 지정 작업(target_robot_id) 우선 배정
        for t in list(waiting):
            if t.target_robot_id is not None:
                cand = next((r for r in free if r.id == t.target_robot_id), None)
                waiting.remove(t)
                if cand is not None:
                    free.remove(cand)
                    self._assign_direct(cand, t)

        while waiting and free:
            batch, waiting = waiting[:len(free)], waiting[len(free):]
            plan = allocate(
                self.g,
                [RobotView(r.id, r.node, r.battery, r.charger) for r in free],
                [TaskView(t.id, t.type, [self._node(p) for p in t.places()], t.requested_at) for t in batch],
            )
            for tid in sorted(plan):
                t, r = self.tasks[tid], self.robots[plan[tid]]
                t.status, t.robot_id, t.assigned_at, r.task = "ASSIGNED", r.id, self.clock(), t
                free.remove(r)
                self._event("ASSIGNED", f"로봇 {r.id}번 배정", t, r, {})
                if t.type == "patrol":
                    self._log("순찰 시작", r, t, detail={"points": len(t.points)})
                self._trace("ASSIGN", task=t.id, robot=r.id, distance=round(self.g.travel_cost(r.node, self._node(t.places()[0]), profile=self.g.profile_of(r.id)), 2))
                if t.requested_xy is not None:
                    self._start_free_call(r, t)
                else:
                    self._go(r, t.places()[0], MOVING[t.type])

    def _can_work(self, r):
        if not self._ready(r) or r.battery is None:
            return False
        if r.state == "IDLE":
            return True
        pose = self._live_pose(r)
        if not FM_REQUIRE_HOME and pose is not None:
            return True
        h = self.g.nodes[r.charger]
        return pose is not None and math.hypot(pose[0] - h.x, pose[1] - h.y) <= HOME_R

    def _node(self, loc):
        return self.places[loc].get("node", loc) if loc in self.places else loc

    def _start_free_call(self, r: Robot, t: Task) -> None:
        pose = self._live_pose(r)
        if pose is None:
            nd = self.g.nodes[r.node]
            pose = (nd.x, nd.y, self.g.home_yaw.get(r.node, 0.0))
        try:
            cplan = plan_free_call(
                self.g,
                r.id,
                pose,
                t.requested_xy,
                self.occ_map,
                r.nav_cfg,
                prev_entry_points=r.call_entry_points,
                graph_data=self.data,
            )
        except CallPlanError as exc:
            t.status, t.finished_at, t.wait_reason = "FAILED", self.clock(), str(exc)
            r.task = None
            self._set(r, "IDLE")
            self._event("ALERT", f"호출 경로 검증 거부: {exc}", t, r, {"reason": "call_rejected"})
            self._record_run_audit(r, t, outcome="CALL_REJECTED", error_msg=str(exc))
            return

        t.planned_xy = [round(cplan.planned_xy[0], 3), round(cplan.planned_xy[1], 3)]
        t.planned_yaw = round(cplan.planned_yaw, 4)
        t.stop_mode = cplan.stop_mode
        t.graph_wait_reason = cplan.graph_wait_reason
        t.click_distance_m = round(cplan.click_distance_m, 3)

        if cplan.stop_mode == "GRAPH_WAIT":
            notice = (
                f"{cplan.graph_wait_reason} · 그래프 연결선 ({t.planned_xy[0]:.3f}, {t.planned_xy[1]:.3f}) 대기 예정 "
                f"· 클릭 지점까지 {cplan.click_distance_m * 100:.1f}cm"
            )
            self._trace("CALL_WAIT_PLAN", robot=r.id, task=t.id, planned_xy=t.planned_xy, reason=cplan.graph_wait_reason, click_distance_m=t.click_distance_m)
            self._event("STATUS", notice, t, r, {"stop_mode": "GRAPH_WAIT", "planned_xy": t.planned_xy, "click_distance_m": t.click_distance_m})

        if cplan.no_move_needed:
            t.status = "IN_PROGRESS"
            t.started_at = self.clock()
            t.actual_xy = [round(pose[0], 3), round(pose[1], 3)]
            t.actual_yaw = round(pose[2], 4)
            r.node = cplan.anchor_node
            edge_z = self.g.zone_of_edge(*cplan.anchor_edge)
            pin_zones = {z for z in (edge_z, self.g.nodes[cplan.anchor_node].zone) if z}
            self.tm.pin_occupation(r.id, {cplan.anchor_node}, pin_zones, reason="그래프 대기 정차 중")
            if cplan.stop_mode == "GRAPH_WAIT":
                t.wait_reason = "graph_wait"
                self._set(r, "GRAPH_WAIT")
                self._show(r, "그래프 대기")
                self._event(
                    "STATUS",
                    f"그래프 연결선에서 대기 중(이미 대기 위치) · {cplan.graph_wait_reason} · 클릭 지점까지 {cplan.click_distance_m * 100:.1f}cm",
                    t,
                    r,
                    {"stop_mode": "GRAPH_WAIT", "actual_xy": t.actual_xy, "no_move": True},
                )
                self._record_run_audit(r, t, outcome="GRAPH_WAIT_NO_MOVE")
            else:
                self._set(r, "REGISTERING")
                self._show(r, "앞에 서세요")
                self._record_run_audit(r, t, outcome="CALL_ARRIVED_NO_MOVE")
            return

        self._set(r, "TO_CALL")
        r.goal = cplan.anchor_node
        r.path = [r.node, *[n for n in cplan.graph_nodes if n != r.node]]
        r.call_plan = cplan
        r.call_leg_idx = 0
        r.active_custom_leg = None
        r.retry_at = None
        self._advance_call_plan(r)

    def _advance_call_plan(self, r: Robot) -> None:
        if r.call_plan is None or not self._ready(r) or r.cmd is not None or r.canceling_cmd is not None:
            return
        if r.retry_at is not None:
            if self.clock() < r.retry_at:
                return
            r.retry_at = None
            # 재시도 시 현재 자세에서 재계획
            if r.task and r.task.requested_xy is not None:
                self._start_free_call(r, r.task)
                return

        if r.call_leg_idx >= len(r.call_plan.legs):
            return
        leg = r.call_plan.legs[r.call_leg_idx]
        wait = self._reserve_for_custom_leg(r, leg, r.call_plan)
        if wait is not None:
            if r.wait is None:
                self._trace("WAIT", robot=r.id, want=wait.want, blocker=wait.blocker, reason=wait.reason)
            r.wait = wait
            r.wait_since = self.clock() if r.wait_since is None else r.wait_since
            return

        r.wait = r.wait_since = None
        # 출발이 확정되면 이전 위치 고정 핀을 새 주행 구간으로 갱신
        req_nodes, req_zones = self._leg_nodes_and_zones(r, leg, r.call_plan)
        self.tm.clear_pins(r.id, keep_node=r.node)
        self.tm.pin_occupation(r.id, req_nodes, req_zones, reason=f"호출 구간({leg.kind}) 주행 중")
        r.active_custom_leg = leg
        self._cmd += 1
        r.cmd = self._cmd
        self._trace(
            "MN_CALL",
            robot=r.id,
            no=r.cmd,
            leg=leg.kind,
            reverse=leg.reverse,
            poses=len(leg.poses),
            target=list(leg.poses[-1][:2]),
        )
        self.driver.navigate(r.id, r.cmd, [], prebuilt_poses=leg.poses, reverse=leg.reverse)

    def _leg_nodes_and_zones(self, r: Robot, leg: MotionLeg, plan: CallPlan) -> tuple[set[str], set[str]]:
        seq = [r.node] + [n for n in leg.nodes if n in self.g.nodes]
        if leg.kind == "forward":
            for n in plan.anchor_edge:
                if n in self.g.nodes and n not in seq:
                    seq.append(n)
        nodes = set(seq)
        zones = {self.g.nodes[n].zone for n in nodes if self.g.nodes[n].zone}
        for a, b in zip(seq, seq[1:]):
            ez = self.g.zone_of_edge(a, b)
            if ez:
                zones.add(ez)
        if leg.kind == "forward":
            az = self.g.zone_of_edge(*plan.anchor_edge)
            if az:
                zones.add(az)
        return nodes, zones

    def _reserve_for_custom_leg(self, r: Robot, leg: MotionLeg, plan: CallPlan) -> Waiting | None:
        if not self.tm.enabled:
            return None
        nodes, zones = self._leg_nodes_and_zones(r, leg, plan)
        for z in sorted(zones):
            inside = self.tm.zone_holder.get(z, set())
            if r.id not in inside and len(inside) >= self.g.zone_capacity.get(z, 1):
                blk = min(inside)
                return Waiting(r.id, "zone:" + z, blk, self.tm._blocker_reason(blk, f"통로 구역({z}) 점유 중"))
        for n in sorted(nodes):
            h = self.tm.node_holder.get(n)
            if h is not None and h != r.id:
                return Waiting(r.id, n, h, self.tm._blocker_reason(h, f"노드({n}) 점유 중"))
        for n in nodes:
            self.tm.node_holder[n] = r.id
        for z in zones:
            self.tm.zone_holder.setdefault(z, set()).add(r.id)
        return None

    def _align_node_along_heading(self, r: Robot, pose: tuple[float, float, float], reason: str) -> None:
        """그래프 간선 중간에 정차한 로봇의 차체 방향과 일치하는 유향 간선(a -> b)을 찾아 출발 기준 노드(r.node)와 점유를 맞춘다."""
        prof = self.g.profile_of(r.id)
        best: tuple[float, str, str] | None = None
        for a, nbrs in self.g.adj.items():
            ax, ay = self.g.nodes[a].x, self.g.nodes[a].y
            for b in nbrs:
                if not self.g.edge_allowed(a, b, prof):
                    continue
                bx, by = self.g.nodes[b].x, self.g.nodes[b].y
                dx, dy = bx - ax, by - ay
                length = math.hypot(dx, dy)
                if length <= 0.0:
                    continue
                f = min(1.0, max(0.0, ((pose[0] - ax) * dx + (pose[1] - ay) * dy) / (length * length)))
                gap = math.hypot(pose[0] - (ax + f * dx), pose[1] - (ay + f * dy))
                ang = abs(math.remainder(math.atan2(dy, dx) - pose[2], math.tau))
                if gap <= 0.08 and ang <= HEADING_LIMIT_RAD:
                    score = gap + 0.05 * ang
                    if best is None or score < best[0]:
                        best = (score, a, b)
        if best is None:
            self._sync_stopped_node_and_pins(r, pose, reason=reason)
            return
        _, a, b = best
        chosen = b if math.hypot(pose[0] - self.g.nodes[b].x, pose[1] - self.g.nodes[b].y) <= PASS_R else a
        r.node = chosen
        self.tm.clear_pins(r.id, keep_node=chosen)
        self.tm.release_all(r.id, chosen)
        self.tm.place(r.id, chosen)
        zones = {z for z in (self.g.zone_of_edge(a, b), self.g.nodes[chosen].zone) if z}
        self.tm.pin_occupation(r.id, {a, b}, zones, reason=reason)

    def _go(self, r, place, state, rejoin=False, allow_escape=True):
        self._set(r, state)
        r.goal, r.gave_way, r.ai_no = self._node(place), 0, None
        prof = self.g.profile_of(r.id)
        pose = self._live_pose(r)

        # 오프그래프 호출 정차 후 복귀할 때 저장된 후진 복귀 경로가 있으면 먼저 되짚어 그래프로 합류
        if rejoin and r.call_entry_points and pose is not None and prof == "CARRIER_210":
            retrace_leg = basket_retrace_from_pose(r.call_entry_points, pose, self.occ_map, r.nav_cfg)
            if retrace_leg is not None:
                nd = self.g.nodes[r.goal]
                r.path = [r.node] + [n for n in self.g.astar(r.node, r.goal, profile=prof) if n != r.node]
                r.call_plan = CallPlan(
                    robot_id=r.id,
                    profile=prof,
                    requested_xy=(nd.x, nd.y),
                    planned_xy=(retrace_leg.poses[-1][0], retrace_leg.poses[-1][1]),
                    planned_yaw=retrace_leg.poses[-1][2],
                    stop_mode="NODE_GOAL",
                    graph_wait_reason=None,
                    click_distance_m=0.0,
                    no_move_needed=False,
                    graph_nodes=[r.node],
                    anchor_node=r.node,
                    anchor_edge=(r.node, r.path[1] if len(r.path) > 1 else r.node),
                    legs=[retrace_leg],
                )
                r.call_leg_idx = 0
                r.active_custom_leg = None
                self._advance_call_plan(r)
                return

        r.call_entry_points = None
        if prof == "CARRIER_210" and pose is not None:
            r.path = self.g.astar(r.node, r.goal, profile=prof, heading=pose[2])
            if not r.path and r.node != r.goal and allow_escape:
                rp = self.g.reverse_park.get(prof, {}).get(r.goal)
                fwd_goal = rp["approach_node"] if rp else r.goal
                tg_nd = self.g.nodes[fwd_goal]
                other_zones = {z for z, holders in self.tm.zone_holder.items() if holders - {r.id}}
                blk_nodes = (
                    {n for n, h in self.tm.node_holder.items() if h != r.id}
                    | {n for n, nd in self.g.nodes.items() if nd.zone in other_zones}
                ) - {r.node}
                # 바로 뒤의 목적지는 곧게 후진해 간다. 다른 로봇이 있거나 예약한 노드로는 들어가지 않는다.
                # 충전소는 제외한다 (H_G 에서 곧게 물러나면 주차 방향과 19도 어긋난다)
                back = None
                if rp is None and r.goal in self.g.adj[r.node] and r.goal not in blk_nodes:
                    back = plan_straight_back(pose, (tg_nd.x, tg_nd.y), self.occ_map, r.nav_cfg)
                if back is not None:
                    back.nodes.append(r.goal)
                esc = (back, None, None) if back is not None else _plan_reverse_escape(
                    self.g, prof, pose, (tg_nd.x, tg_nd.y), self.occ_map, r.nav_cfg, blocked_nodes=blk_nodes
                ) or _plan_reverse_escape(
                    self.g, prof, pose, (tg_nd.x, tg_nd.y), self.occ_map, r.nav_cfg
                )
                if esc is not None:
                    esc_leg, _, _ = esc
                    r.call_plan = CallPlan(
                        robot_id=r.id,
                        profile=prof,
                        requested_xy=(tg_nd.x, tg_nd.y),
                        planned_xy=(esc_leg.poses[-1][0], esc_leg.poses[-1][1]),
                        planned_yaw=esc_leg.poses[-1][2],
                        stop_mode="NODE_ESCAPE",
                        graph_wait_reason=None,
                        click_distance_m=0.0,
                        no_move_needed=False,
                        graph_nodes=[r.node, *esc_leg.nodes],
                        anchor_node=r.node,
                        anchor_edge=(r.node, esc_leg.nodes[0] if esc_leg.nodes else r.node),
                        legs=[esc_leg],
                    )
                    r.call_leg_idx = 0
                    r.active_custom_leg = None
                    self._advance_call_plan(r)
                    return
            if not r.path:
                r.path = self.g.astar(r.node, r.goal, profile=prof)
        else:
            r.path = self.g.astar(r.node, r.goal, profile=prof)
        if not r.path and not self.g.map_meta.get("field_validation"):
            r.path = self.g.astar(r.node, r.goal)
        self._trace("PATH", robot=r.id, state=state, path=list(r.path), length=round(self.g.path_length(r.path), 2))
        if rejoin and r.path and r.path[0] == r.node:
            pose_now = self._live_pose(r)
            nd_now = self.g.nodes[r.node]
            if pose_now and math.hypot(pose_now[0] - nd_now.x, pose_now[1] - nd_now.y) > ARRIVE_R:
                r.path = [r.node] + r.path
        if self.mapf is None:
            self._advance(r)

    # ---------- AI 에 묻기 ----------
    def _ask_ai(self, r):
        t, now = r.task, self.clock()
        if self.ai is None or t is None or not self._online(r):
            return
        if r.state == "INSPECTING":
            if r.answered and now - r.since >= INSPECT_DWELL:
                self._inspected(r)
                return
            if not r.answered and now - r.since >= AI_DOWN:
                if not r.ai_down:
                    r.ai_down = True
                    self._event("ALERT", "AI 응답 없음", t, r, {"reason": "ai_down"})
                self._inspected(r)
                return
        period = {"REGISTERING": AI_S, "FOLLOWING": AI_S, "FOLLOW_WAIT": AI_S, "INSPECTING": INSPECT_S, "TO_POINT": INSPECT_S}.get(r.state)
        if period is None or now - r.ai_at < (period if r.ai_no is None else AI_WAIT) - 1e-6:
            return
        if r.ai_no is not None and r.state in ("FOLLOWING", "FOLLOW_WAIT"):
            r.misses += 1
        self._cmd += 1
        r.ai_no, r.ai_at = self._cmd, now
        if r.state == "REGISTERING":
            self.ai.register(r.id, r.ai_no, t.id)
        elif r.state in ("INSPECTING", "TO_POINT"):
            r.ai_loc = t.points[t.current]
            self.ai.inspect(r.id, r.ai_no, r.ai_loc)
        else:
            self.ai.track(r.id, r.ai_no, t.person_id)

    def _inspected(self, r):
        t = r.task
        self._log("점검 완료", r, t, t.current + 1, t.points[t.current])
        if t.current + 1 < len(t.points):
            t.current += 1
            self._go(r, t.points[t.current], "TO_POINT")
        else:
            self._log("순찰 완료", r, t, detail={"anomalies": len(t.found)})
            self._complete(r, "순찰 완료", {})

    def _track_place(self, r):
        if r.state not in ("FOLLOWING", "FOLLOW_WAIT") or not self._ready(r):
            return
        pose = self._live_pose(r)
        if pose is None:
            return
        free = [n for n in self.g.nodes.values() if n.kind not in ("dock", "charger") and self.tm.node_holder.get(n.id) in (None, r.id)]
        n = min(free, key=lambda n: math.hypot(n.x - pose[0], n.y - pose[1]))
        if n.id != r.node:
            self.tm.arrive(r.id, r.node, n.id)
            r.node, r.path = n.id, [n.id]
            self.tm.place(r.id, n.id)

    def _check_pass(self, r):
        pose = self._live_pose(r)
        while r.segment and not r.docking and self._ready(r) and pose is not None:
            n = self.g.nodes[r.segment[0]]
            if math.hypot(pose[0] - n.x, pose[1] - n.y) > PASS_R:
                return
            if len(r.segment) == 1 and (
                n.id == r.goal
                or r.handoff is not None
                or len(r.path) < 3
                or self.g.is_dock_edge(r.path[1], r.path[2])
                or "reverse_park" in self.g.node_roles.get(n.id, ())
            ):
                return
            self._pass(r)

    def _pass(self, r):
        prev, r.node = r.node, r.segment.pop(0)
        r.path = r.path[1:]
        r.leaving.append((prev, r.node))
        self._trace("PASS", robot=r.id, node=r.node)
        if self.plan and r.id in self.plan_idx and r.id not in self.plan.fixed:
            i, seq = self.plan_idx[r.id], self.plan.seq[r.id]
            if i + 1 < len(seq) and seq[i + 1] == r.node:
                self.plan_idx[r.id] = i + 1
            else:
                self.plan_dirty = True

    def _release(self, r, all_=False):
        pose = self._live_pose(r)
        while r.leaving:
            prev, node = r.leaving[0]
            p = self.g.nodes[prev]
            if not all_ and not (
                self._ready(r)
                and pose is not None
                and math.hypot(pose[0] - p.x, pose[1] - p.y) >= min(self.g.dist(prev, node) - 0.02, LEAVE_R)
            ):
                return
            r.leaving.pop(0)
            self.tm.arrive(r.id, prev, node)
            way = [node] + [n for _, n in r.leaving] + r.segment
            if prev in way:
                self.tm.node_holder[prev] = r.id
            zones = {self.g.nodes[n].zone for n in way} | {self.g.zone_of_edge(a, b) for a, b in zip(way, way[1:])}
            for z in zones - {None}:
                self.tm.zone_holder.setdefault(z, set()).add(r.id)

    def _advance(self, r):
        if r.state not in ("TO_STOP", "TO_POINT", "TO_CALL", "DOCKING", "TO_CHARGER") or not self._ready(r):
            return
        if r.canceling_cmd is not None or r.scan_waiting or r.call_plan is not None:
            return
        if r.retry_at is not None:
            if self.clock() >= r.retry_at:
                r.retry_at = None
                if r.docking:
                    self._send_dock(r)
                else:
                    cursor = r.drive_cursor
                    remaining = cursor.remaining_poses() if cursor and cursor.matched and not cursor.lost else []
                    self._send_nav(r, prebuilt=remaining if len(remaining) > 1 else None, reverse=r.drive_reverse)
            return
        if r.handoff is not None and not r.segment and r.cmd is None:
            self._finish_handoff_at_node(r)
            return
        if r.segment or r.docking:
            return
        if r.node == r.goal and len(r.path) < 2:
            if r.cmd is None:
                self._arrived(r)
            return
        if len(r.path) < 2:
            prof = self.g.profile_of(r.id)
            r.path = self.g.astar(r.node, r.goal, profile=prof)
            if not r.path:
                if self.g.map_meta.get("field_validation"):
                    if not r.failed:
                        self._event("ALERT", f"로봇 {r.id}번 검증된 경로 없음", r.task, r, {"reason": "no_validated_route"})
                        r.failed = True
                    return
                r.path = self.g.astar(r.node, r.goal)
        seg, wait = [], None
        paths = {o.id: o.path for o in self.robots.values()}
        prof = self.g.profile_of(r.id)
        rp_nodes = set()
        for rp in self.g.reverse_park.get(prof, {}).values():
            rp_nodes |= set(rp.get("reverse_nodes", []))

        snap_nodes: list[dict[str, int]] = []
        snap_zones: list[dict[str, set[int]]] = []
        k = 0
        while k < len(r.path) - 1:
            if k >= LOOKAHEAD:
                if prof != "CARRIER_210" or not seg:
                    break
                prev_a = r.path[k - 1]
                cur_b = r.path[k]
                nxt_c = r.path[k + 1]
                pull_corner = (
                    self.g.turn_angle(prev_a, cur_b, nxt_c) > STRAIGHT_RAD
                    and "reverse_park" not in self.g.node_roles.get(cur_b, ())
                )
                pull_park = "reverse_park" in self.g.node_roles.get(nxt_c, ())
                if not (pull_corner or pull_park):
                    break
            a, b = r.path[k], r.path[k + 1]
            dock = self.g.is_dock_edge(a, b)
            # reverse_park 전환점(MATE2_PARK)에서는 전진 구간을 반드시 끊고 정차 후 후진 구간을 보낸다
            rev_split = ("reverse_park" in self.g.node_roles.get(a, ())) and bool(seg)
            if (dock and seg) or rev_split:
                break
            snap_nodes.append(dict(self.tm.node_holder))
            snap_zones.append({z: set(holders) for z, holders in self.tm.zone_holder.items()})
            wait = self._order(r, k, a, b) if self._planned(r) else self._queued(r, b)
            wait = wait or self.tm.request(r.id, a, b, paths, r.path[k + 2] if k + 2 < len(r.path) else None)
            if wait:
                snap_nodes.pop()
                snap_zones.pop()
                # 바구니형이 코너 정점 위에서 멈추지 않도록 막힌 코너 진입 직전 직선 노드까지 예약을 되돌린다
                if prof == "CARRIER_210":
                    while seg:
                        end_i = len(seg)
                        pa, cb = r.path[end_i - 1], r.path[end_i]
                        nc = r.path[end_i + 1] if end_i + 1 < len(r.path) else None
                        if nc and self.g.turn_angle(pa, cb, nc) > STRAIGHT_RAD and "reverse_park" not in self.g.node_roles.get(cb, ()):
                            seg.pop()
                            self.tm.node_holder = snap_nodes.pop()
                            self.tm.zone_holder = snap_zones.pop()
                        else:
                            break
                break
            seg.append(b)
            k += 1
            if dock or ("reverse_park" in self.g.node_roles.get(b, ())):
                break

        if not seg:
            if wait is not None:
                if r.wait is None:
                    self._trace("WAIT", robot=r.id, want=wait.want, blocker=wait.blocker, reason=getattr(wait, "reason", ""), order=getattr(wait, "order", False))
                r.wait, r.wait_since = wait, self.clock() if r.wait is None else r.wait_since
            return
        r.wait = r.wait_since = None
        occupied_path = [n for n, _ in r.leaving] + [r.node, *seg]
        self.tm.clear_pins(r.id, keep_path=occupied_path)
        if self.g.is_dock_edge(r.node, seg[0]):
            into = self.g.nodes[seg[0]].kind == "dock"
            r.docking = ("IN", seg[0]) if into else ("OUT", r.node)
            if into and r.state != "TO_CHARGER":
                self._set(r, "DOCKING")
            self._send_dock(r)
        else:
            r.segment = seg
            self._send_nav(r)

    # ---------- MAPF ----------
    def _mapf_update(self):
        if self.mapf is None:
            return
        rs = [r for r in self.robots.values() if self._ready(r)]
        going = sorted((r for r in rs if r.state in GOING and r.goal and r.call_plan is None), key=self._prio)
        still = [r for r in rs if r not in going]
        sig = (tuple((r.id, r.goal) for r in going), tuple(sorted((r.id, r.node) for r in still)))
        if sig == self.plan_sig and not self.plan_dirty:
            return
        self.plan_sig, self.plan_dirty = sig, False
        if not going or sig == self.plan_off:
            self.plan, self.plan_idx = None, {}
            return
        taken = {r.node for r in still}
        agents, solo = [], []
        for r in going:
            if r.goal in taken:
                solo.append(r.id)
                continue
            taken.add(r.goal)
            pre = list(r.segment) or ([r.path[1]] if r.docking and len(r.path) > 1 else [])
            agents.append(Agent(r.id, r.node, r.goal, pre))
        agents += [Agent(r.id, r.node, r.node, fixed=True) for r in still]
        if all(a.fixed for a in agents):
            self.plan, self.plan_idx = None, {}
            return
        paths, info = self.mapf.solve(agents)
        if paths is None:
            self.plan, self.plan_idx = None, {}
            self._trace("MAPF", ok=False, solo=solo, **info)
            return
        self.plan = Plan(self.g, paths, {a.rid for a in agents if a.fixed})
        self.plan_idx = {rid: 0 for rid in paths}
        for a in agents:
            if not a.fixed:
                r = self.robots[a.rid]
                r.path, r.wait, r.wait_since = list(self.plan.seq[a.rid]), None, None
                self.tm.retreating.pop(a.rid, None)
                self.tm.yield_to.pop(a.rid, None)
        self._trace("MAPF", ok=True, solo=solo, plan={rid: s for rid, s in self.plan.seq.items() if rid not in self.plan.fixed}, **info)

    def _planned(self, r):
        return self.plan is not None and r.id in self.plan_idx and r.id not in self.plan.fixed

    def _order(self, r, k, a, b):
        i = self.plan_idx[r.id] + k + 1
        seq = self.plan.seq[r.id]
        if i >= len(seq) or seq[i] != b:
            return None
        o = self.plan.order_block(r.id, i, a, b, self.plan_idx)
        if o is None:
            return None
        return Waiting(r.id, b, o, "통과 순서 대기", order=True)

    def _queued(self, r, node):
        for o in self.robots.values():
            if (
                o is not r
                and o.wait
                and o.wait.want == node
                and o.wait.blocker != r.id
                and self._ready(o)
                and o.id not in self.tm.yield_to
                and (r.wait is None or o.wait_since < r.wait_since)
            ):
                return Waiting(r.id, node, o.id, "선착 대기 로봇 우선")
        return None

    def _prio(self, r):
        return (0, r.task.id) if r.task else (9, r.id)

    def _unblock(self):
        held = [r for r in self.robots.values() if r.wait and self._ready(r) and r.call_plan is None]
        cyc = self.tm.find_cycle({r.id: r.wait for r in held})
        if cyc and self.plan is not None:
            key, now = frozenset(cyc), self.clock()
            if self._cyc is None or self._cyc[0] != key:
                self._cyc = (key, now)
            if now - self._cyc[1] < CYCLE_S:
                cyc = []
        else:
            self._cyc = None
        if cyc:
            rs = self.robots
            blocked = {rs[o].wait.blocker: o for o in cyc}
            prio = {i: (-(r.gave_way // 3), bool(r.wait and r.wait.want.startswith("zone:")), *self._prio(r)) for i, r in rs.items()}
            for v in sorted(cyc, key=prio.get, reverse=True):
                r = rs[v]
                if r.goal != r.charger and r.charger in self.g.adj[r.node] and self.tm.node_holder.get(r.charger) is None:
                    self.tm.stats["deadlocks"] += 1
                    self.tm.stats["retreats"] += 1
                    self.tm.yield_to.pop(v, None)
                    route, how = [r.node, r.charger], "retreat"
                    self.tm.last_cost, self.tm.last_options = None, [{"robot": v, "how": "own_charger", "to": r.charger, "cost": None}]
                    break
            else:
                v, route, how = self.tm.resolve(
                    cyc,
                    prio,
                    {i: r.node for i, r in rs.items()},
                    {i: r.goal or r.node for i, r in rs.items()},
                    {i: r.path for i, r in rs.items()},
                )
            if how == "retreat":
                self.tm.retreating[v] = (route[-1], blocked[v])
            rs[v].gave_way += 1
            if self.plan is not None:
                self.plan, self.plan_off = None, self.plan_sig
            self._trace("DEADLOCK", robots=list(cyc), victim=v, how=how, path=list(route), cost=getattr(self.tm, "last_cost", None), options=getattr(self.tm, "last_options", None))
            self._reroute(rs[v], route)
            return
        for r in held:
            b = self.robots[r.wait.blocker]
            parked = b.state in ("LOAD_WAIT", "IDLE", "CHARGING", "INIT", "REGISTERING", "GRAPH_WAIT", "FOLLOWING", "FOLLOW_WAIT") or not self._ready(b)
            if parked and not r.wait.want.startswith("zone:") and self.clock() - r.wait_since > DETOUR_S:
                alt = self.g.astar(r.node, r.goal, blocked={r.wait.want}, profile=self.g.profile_of(r.id))
                if len(alt) > 1 and alt != r.path and r.wait.want not in alt:
                    self._reroute(r, alt)
                else:
                    r.wait_since = self.clock()

    @staticmethod
    def _reroute(r, path):
        r.path, r.wait, r.wait_since = path, None, None

    def _near_drive_end(self, r: Robot) -> bool:
        """026: 칸 정면으로 옮긴 경로 끝 근처면 도착으로 본다 (접근 노드에서 최대 10cm 떨어짐)."""
        pose, cur = self._live_pose(r), r.drive_cursor
        return bool(pose and cur and cur.poses and math.dist(pose[:2], cur.poses[-1][:2]) <= PASS_R)

    def _track_drive_path(self, r: Robot, path: list[tuple[float, float, float]], reverse: bool) -> None:
        r.drive_cursor = RouteCursor(path)
        r.drive_reverse = reverse
        pose = self._live_pose(r)
        if pose is not None:
            r.drive_cursor.matched = r.drive_cursor.locate(pose[:2])

    def _send_nav(self, r, *, prebuilt=None, reverse=False):
        self._cmd += 1
        r.cmd = self._cmd
        pose = dict(zip(r.path, self.g.poses(r.path)))
        poses = [(n, *pose[n]) for n in r.segment]
        self._trace("MN", robot=r.id, no=r.cmd, poses=[[n, round(x, 3), round(y, 3), round(yaw, 3)] for n, x, y, yaw in poses])
        nd = self.g.nodes[r.node]
        prev = (r.node, nd.x, nd.y)
        if FM_NAV == "follow":
            if prebuilt is None:
                # 026: 칸에서 막 나온 로봇은 접근 노드로 되돌아가지 말고 지금 자세에서 다음 노드로 곧장 합류
                start_prev = None if r.after_undock else prev
                prebuilt, reverse = build_segment_poses(self.g, r.id, r.segment, self._live_pose(r), start_prev)
                if not reverse:
                    i = r.path.index(r.segment[-1]) if r.segment[-1] in r.path else -1
                    nxt = r.path[i + 1] if 0 <= i < len(r.path) - 1 else None
                    prebuilt = self._stage_for_dock(prebuilt, r.segment[-1], nxt)
            self._track_drive_path(r, prebuilt, reverse)
            self.driver.navigate(r.id, r.cmd, poses, prev=prev, prebuilt_poses=prebuilt, reverse=reverse)
        else:
            self.driver.navigate(r.id, r.cmd, poses, prev=prev)

    def _stage_for_dock(self, poses, last: str, nxt: str | None):
        """026: 다음이 칸 도킹이면 경로 끝을 접근 노드에서 칸 정면(칸 가운데를 통로 선에 내린 점)으로 옮긴다.

        접근 노드 하나를 칸 2~3개가 같이 써서 칸 정면과 -5.5 ~ +10cm 어긋난다. 통로를 따라 곧게 늘이거나 줄이기만 한다."""
        if not FM_DOCK_STAGE or not poses or nxt is None or self.g.nodes[nxt].kind != "dock":
            return poses
        a, s = self.g.nodes[last], self.g.nodes[nxt]
        fx, fy, fyaw = poses[-1]
        if math.hypot(fx - a.x, fy - a.y) > 0.02:
            return poses
        ux, uy = math.cos(fyaw), math.sin(fyaw)
        d = (s.x - fx) * ux + (s.y - fy) * uy
        if abs(d) < 0.005:
            return poses
        if d > 0:
            n = max(1, math.ceil(d / 0.02))
            return list(poses) + [(fx + ux * d * k / n, fy + uy * d * k / n, fyaw) for k in range(1, n + 1)]
        keep = [p for p in poses if (p[0] - fx) * ux + (p[1] - fy) * uy < d - 0.005]
        return keep + [(fx + ux * d, fy + uy * d, fyaw)]

    def _send_dock(self, r):
        self._cmd += 1
        r.cmd = self._cmd
        if r.docking[0] == "CHARGE":
            self._trace("MK", robot=r.id, no=r.cmd, direction="CHARGE", slot=r.docking[1])
            self.driver.charger_dock(r.id, r.cmd)
            return
        heading = self._undock_heading(r) if r.docking[0] == "OUT" else None
        self._trace("MK", robot=r.id, no=r.cmd, direction=r.docking[0], slot=r.docking[1], out_heading=heading)
        if heading is None:
            self.driver.dock(r.id, r.cmd, *r.docking)
        else:
            self.driver.dock(r.id, r.cmd, *r.docking, out_heading_deg=heading)

    def _undock_misaligned(self, r) -> str:
        """026: 칸 나오기 DONE 뒤 로봇이 다음 간선 방향으로 서 있는지. 안 맞으면(제자리 회전이 없는 바구니형이 출발 못 함) 이유를 돌려준다.

        다음 칸으로 바로 들어가는 경우(칸 → 접근 노드 → 칸)는 도킹 노드가 다시 맞추므로 보지 않는다."""
        if len(r.path) < 3 or r.path[0] != r.docking[1] or self.g.nodes[r.path[2]].kind == "dock":
            return ""
        pose = self._live_pose(r)
        if pose is None:
            return ""
        want = self.g.edge_heading(r.path[1], r.path[2])
        err = abs(math.degrees(math.remainder(pose[2] - want, math.tau)))
        if err <= UNDOCK_YAW_TOL_DEG:
            return ""
        return f"칸에서 나왔지만 통로 방향으로 못 섬 (방향 {math.degrees(pose[2]):.0f}°, 필요 {math.degrees(want):.0f}°)"

    def _undock_heading(self, r) -> float | None:
        """026: 칸에서 나와 볼 지도 방향(도). 칸 → 접근 노드 → 다음 노드 쪽. 다음 노드가 없으면 도킹 노드에 맡김."""
        if len(r.path) < 3 or r.path[0] != r.docking[1]:
            return None
        return round(math.degrees(self.g.edge_heading(r.path[1], r.path[2])), 1)

    def _start_charger_dock(self, r) -> bool:
        """026: 후진 주차가 끝난 뒤 운전팀 충전 V 라이다 도킹으로 충전 단자까지 붙인다."""
        if FM_CHARGER_DOCK != "lidar" or not hasattr(self.driver, "charger_dock"):
            return False
        r.docking = ("CHARGE", r.charger)
        self._set(r, "DOCKING")
        self._show(r, "충전 도킹")
        self._send_dock(r)
        return True

    def _arrived(self, r):
        r.goal = None
        if r.state == "TO_CHARGER":
            if self._start_charger_dock(r):
                return
            self._set(r, "CHARGING")
            self._log("충전 시작", r, detail={"battery": round(r.battery) if r.battery is not None else None})
            return
        t = r.task
        if t.status == "ASSIGNED":
            t.status, t.started_at = "IN_PROGRESS", self.clock()
        pose = self._live_pose(r)
        if pose is not None:
            t.actual_xy = [round(pose[0], 3), round(pose[1], 3)]
            t.actual_yaw = round(pose[2], 4)
        if t.type == "patrol":
            r.answered, r.ai_no, r.ai_at = False, None, -1e9
            self._set(r, "INSPECTING")
        elif t.type == "follow":
            t.stop_mode = "CALL_ARRIVED"
            r.hits, r.ai_at = (None, 0), -1e9
            self._set(r, "REGISTERING")
            self._show(r, "앞에 서세요")
            self._event("STATUS", "로봇 앞에 서세요", t, r, {"actual_xy": t.actual_xy})
            self._record_run_audit(r, t, outcome="CALL_NODE_ARRIVED")
        else:
            self._set(r, "LOAD_WAIT")
            s = t.stops[t.current]
            self._show(r, f"{KIND_KO[s['kind']]} 대기 #{r.id}")
            self._event("STATUS", "상하차 대기", t, r, {"location_id": s["location_id"], "kind": s["kind"]})

    def _fail(self, r, what, message=""):
        r.retry_at = self.clock() + RETRY_S
        if not r.failed:
            self._event("ALERT", f"로봇 {r.id}번 {what} 실패 · 다시 시도", r.task, r, {"reason": "nav_failed"} | ({"message": message} if message else {}))
            r.fail_what = what
        r.failed = True

    def _recovered(self, r):
        """026: 실패 알림 뒤 다시 시도해 성공하면 알린다 (빨간 알림만 남아 실패로 보이지 않게)."""
        if r.failed:
            self._event("ALERT", f"로봇 {r.id}번 {r.fail_what or '주행'} 다시 시도해 성공", r.task, r, {"reason": "recovered"})
        r.failed, r.fail_what = False, ""

    def _mine(self, rid, no):
        r = self.robots.get(rid)
        return r if r and r.cmd is not None and r.cmd == no else None

    def _near(self, r, node, dist):
        pose = self._live_pose(r)
        if pose is None:
            return False
        n = self.g.nodes[node]
        return math.hypot(pose[0] - n.x, pose[1] - n.y) <= dist

    def _heard(self, r):
        r.seen = self.clock()
        if r.online is None:
            r.online = True

    def _online(self, r):
        return r.seen is not None and self.clock() - r.seen <= OFFLINE_S

    def _ready(self, r):
        return self._online(r) and r.localized

    def _event(self, kind, text, t, r, data):
        self._seq += 1
        self._events.append({
            "seq": self._seq,
            "kind": kind,
            "task_id": t.id if t else None,
            "robot_id": r.id if r else None,
            "text": text,
            "data": data,
            "ts": self.clock(),
        })

    @staticmethod
    def _who(b, need_name=True):
        if type(b.get("user")) is not int or b.get("role") not in ("worker", "admin") or (need_name and not isinstance(b.get("user_name"), str)):
            raise FmError(400, "요청한 사람 정보가 없습니다")
        return b["user"], b.get("user_name"), b["role"]
