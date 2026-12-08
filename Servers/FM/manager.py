"""작업 진행: 요청 → 배정 → 이동 → 도킹 → 다음 지점 → 완료 → 충전소. 자세한 것은 README.md"""
from __future__ import annotations

import math
import os
import re
import threading
import time
from collections import deque
from dataclasses import dataclass, field

from allocator import RobotView, TaskView, allocate
from traffic import TrafficManager, Waiting
from mapf import CBS, Agent, Plan

PASS_R = 0.10         # 노드에서 이 거리(m) 안이면 지났다고 본다
LEAVE_R = 0.25        # 지나온 노드에서 이만큼(짧은 간선은 거의 끝까지) 떨어져야 그 노드를 놓는다
ARRIVE_R = 0.15       # Nav2 성공이어도 노드에서 이보다 멀면 도착 아님
HOME_R = 0.20         # 켤 때 충전소에서 이 거리(m) 안이어야 준비됨
LOOKAHEAD = 2         # 한 번에 예약 · 주행할 노드 수
OFFLINE_S = 3.0       # MB · MP 가 이 시간 넘게 없으면 끊김
RETRY_S = 2.0         # 실패한 구간을 다시 보내기까지
CYCLE_S = 1.0         # (MAPF) 서로 기다림이 이만큼 이어져야 교착
DETOUR_S = 4.0        # 서 있는 로봇에 막혀 이만큼 기다리면 돌아갈 길을 찾는다
BATTERY_OK = 80.0     # 이 이상이면 충전 → 작업 대기
KEEP_DONE_S = 600.0   # 끝난 작업을 ST 에 남겨 두는 시간
AI_S = 0.2            # AR · AT 주기
INSPECT_S = 1.0       # 순찰 중 AN 주기
INSPECT_DWELL = 2.0   # 포인트에 서서 점검하는 시간 (이 안에 AN 답을 받아야 다음으로)
AI_WAIT = 2.0         # AI 답을 이만큼 못 받으면 다시 묻는다
AI_DOWN = 10.0        # 순찰 점검에서 이만큼 답이 없으면 알리고 다음 포인트로
REGISTER_N, LOST_N = 3, 5        # AR 연속 찾음 · AT 연속 놓침
KIND_KO = {"load": "상차", "unload": "하차"}
TARGET_KO = {"crop": "작물", "facility": "시설물"}
ANOMALY_KO = {"disease": "병해", "pest": "해충", "wilting": "시듦", "crack": "벽 균열"}
PLANNER = os.environ.get("FM_PLANNER", "reserve")   # reserve = 노드 예약만 (원래) · mapf = CBS 로 통과 순서까지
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
    stops: list[dict] = field(default_factory=list)       # 상하차: {"location_id", "kind", "done"}
    route_id: str | None = None             # 순찰
    points: list[str] = field(default_factory=list)
    found: dict = field(default_factory=dict)             # 순찰에서 찾은 이상 (지점, 대상, 종류) → 확신도
    location_id: str | None = None          # 추종: 호출 위치
    person_id: str | None = None
    wait_reason: str | None = None
    status: str = "WAITING"                 # WAITING → ASSIGNED → IN_PROGRESS → COMPLETED
    robot_id: int | None = None
    assigned_at: float | None = None
    started_at: float | None = None
    finished_at: float | None = None
    current: int = 0

    def places(self):
        return [s["location_id"] for s in self.stops] or self.points or [self.location_id]

    def json(self):
        d = {k: getattr(self, k) for k in ("id", "type", "status", "user", "user_name", "robot_id", "requested_at", "assigned_at", "started_at", "finished_at")}
        if self.type == "load":
            return d | {"current": self.current, "stops": [dict(s) for s in self.stops]}
        if self.type == "patrol":
            return d | {"current": self.current, "route_id": self.route_id, "points": list(self.points), "anomalies": len(self.found)}
        return d | {"location_id": self.location_id, "person_id": self.person_id, "wait_reason": self.wait_reason}


@dataclass
class Robot:
    id: int
    charger: str
    node: str
    state: str = "INIT"
    task: Task | None = None
    goal: str | None = None                 # 지금 가는 목적지 노드
    path: list[str] = field(default_factory=list)      # 남은 길 (path[0] = 지금 노드)
    segment: list[str] = field(default_factory=list)   # 보낸 구간에서 아직 안 지난 노드 (예약됨)
    leaving: list = field(default_factory=list)        # 지났지만 아직 놓지 않은 (앞 노드, 지난 노드)
    docking: tuple | None = None            # 도킹 중: (IN | OUT, 칸, 끝나면 설 노드)
    cmd: int | None = None                  # 지금 도는 명령 번호
    retry_at: float | None = None
    wait: object = None                     # 교통 관제가 기다리라고 한 이유 (traffic.Waiting)
    wait_since: float | None = None
    gave_way: int = 0                       # 지금 목적지로 가면서 비킨 횟수
    failed: bool = False                    # 연속 실패 중 (알림을 한 번만)
    battery: float | None = None
    localized: bool = False
    x: float | None = None
    y: float | None = None
    yaw: float | None = None
    seen: float | None = None
    ai_no: int | None = None                # 답을 기다리는 AI 요청 번호
    ai_at: float = -1e9                     # 마지막으로 물은 때
    since: float = 0.0                      # 지금 상태가 된 때
    ai_loc: str | None = None               # AN 을 물은 포인트
    answered: bool = False                  # 이 포인트에서 AN 답을 받았나
    ai_down: bool = False
    hits: tuple = (None, 0)                 # AR 연속 찾음 (사람, 횟수)
    misses: int = 0                         # AT 연속 놓침
    online: bool | None = None              # 마지막으로 본 연결 상태 (None = 아직 한 번도 안 옴)


class Manager:
    def __init__(self, g, data: dict, driver, robots: dict[int, str], clock=time.time, ai=None):
        self.g, self.driver, self.clock, self.ai = g, driver, clock, ai
        self.routes = {r["id"]: r["points"] for r in data["routes"]}
        self.places = {l["id"]: l for l in data["locations"]}
        self.lock = threading.RLock()
        self.tm = TrafficManager(g)
        self.robots = {i: Robot(i, n, n, path=[n]) for i, n in robots.items()}
        for r in self.robots.values():
            self.tm.place(r.id, r.node)
        self.tasks: dict[int, Task] = {}
        self._events: deque = deque(maxlen=200)
        self.logs: deque = deque(maxlen=1000)           # RobotLog 자리 (DB 는 아직). 이상 감지는 알림이 아니라 여기에만 남긴다
        self.on_trace = None                             # 오간 것을 기록할 함수 (dict 하나). 설명 · 점검용
        self._seq = self._cmd = self._log_id = 0
        # MAPF 계획 상태
        self.mapf = CBS(g) if PLANNER == "mapf" else None
        self.plan: Plan | None = None
        self.plan_idx: dict[int, int] = {}
        self.plan_sig, self.plan_dirty, self.plan_off = None, False, None
        self._cyc = None

    # ================= 웹에서 온 것 =================
    def create_task(self, b: dict) -> dict:
        """TK 작업 요청."""
        user, name, role = self._who(b)
        make = {"load": self._load, "patrol": self._patrol, "follow": self._follow}.get(b.get("type") if isinstance(b.get("type"), str) else None)
        if make is None:
            raise FmError(400, "작업 종류는 load · patrol · follow 입니다")
        what = make(b, role)
        with self.lock:
            t = Task(len(self.tasks) + 1, b["type"], user, name, self.clock(), **what)
            self.tasks[t.id] = t
            self._trace("TK", task=t.id, type=t.type, user=name, places=t.places())
            self._allocate()
            return t.json()

    def _uses(self, loc):
        return self.places[loc].get("uses", []) if isinstance(loc, str) and loc in self.places and self._node(loc) in self.g.nodes else []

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
        loc = b.get("location_id")
        if "call" not in self._uses(loc):
            raise FmError(400, f"호출할 수 없는 지점입니다: {loc}")
        return {"location_id": loc}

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
            t.stops[t.current]["done"] = True
            self._trace("SD", task=t.id, robot=r.id, place=t.stops[t.current]["location_id"])
            self._log("상하차 완료", r, t, t.current + 1, t.stops[t.current]["location_id"], {"robot_no": r.id})
            self._show(r, "")
            if t.current + 1 < len(t.stops):
                t.current += 1
                loc = t.stops[t.current]["location_id"]
                self._event("STATUS", "다음 지점으로 이동", t, r, {"location_id": loc})
                self._go(r, loc, "TO_STOP")
            else:
                self._complete(r, "운반 완료", {})
            return t.json()

    def follow(self, tid: int, b: dict) -> dict:
        """FL 추종 중단 · 재개 · 완료."""
        user, _, role = self._who(b, need_name=False)
        if b.get("action") not in ("pause", "resume", "done"):
            raise FmError(400, "action 은 pause · resume · done 입니다")
        with self.lock:
            t = self._my_task(tid, user, role)
            r = self.robots.get(t.robot_id)
            ok = {"pause": t.wait_reason != "paused", "resume": t.wait_reason == "paused", "done": True}[b["action"]]
            if t.type != "follow" or t.status != "IN_PROGRESS" or r is None or r.state not in ("FOLLOWING", "FOLLOW_WAIT") or not ok:
                raise FmError(409, "지금은 할 수 없는 동작입니다")
            self._trace("FL", task=t.id, robot=r.id, action=b["action"])
            self._log({"pause": "추종 중단", "resume": "추종 재개", "done": "추종 종료"}[b["action"]], r, t)
            if b["action"] == "pause":
                self._follow_wait(r, "paused", "PAUSED", "추종 중단")
            elif b["action"] == "resume":
                self._follow_go(r, "RESUMED", 0.0, 0.0)
            else:
                self._mf(r, "STOP", "NONE")
                self._complete(r, "추종 완료", {}, rejoin=True)
            return t.json()

    def cancel(self, tid: int, b: dict) -> dict:
        """TC 작업 취소 (배정 전만)."""
        user, _, role = self._who(b, need_name=False)
        with self.lock:
            t = self._my_task(tid, user, role)
            if t.status != "WAITING":
                raise FmError(409, "로봇이 배정된 작업은 취소할 수 없습니다")
            t.status, t.finished_at = "CANCELED", self.clock()
            self._trace("TC", task=t.id)
            self._event("DONE", "작업 취소", t, None, {})
            return t.json()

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
        self._show(r, "")
        self._event("DONE", text, t, r, data)
        self._go(r, r.charger, "TO_CHARGER", rejoin)

    def state(self, after: int = 0) -> dict:
        """ST 상태 조회."""
        with self.lock:
            now = self.clock()
            robots = [{"id": r.id, "state": r.state, "x": r.x if r.localized else None, "y": r.y if r.localized else None,
                       "yaw": r.yaw if r.localized else None, "battery": None if r.battery is None else round(r.battery), "charging": r.state == "CHARGING",
                       "online": self._online(r), "task_id": r.task.id if r.task else None,
                       "path": [[self.g.nodes[n].x, self.g.nodes[n].y] for n in r.path[1:]] if r.goal else [],
                       # 화면 표시용: 기다림 · 비켜 섬
                       "wait": {"node": r.wait.want, "by": r.wait.blocker, "order": getattr(r.wait, "order", False)} if r.wait else None,
                       "giving_way": r.id in self.tm.retreating or r.id in self.tm.yield_to} for r in self.robots.values()]
            tasks = [t.json() for t in self.tasks.values() if t.finished_at is None or now - t.finished_at <= KEEP_DONE_S]
            return {"robots": robots, "tasks": tasks, "queue": [t.id for t in self.tasks.values() if t.status == "WAITING"], "farm": [],
                    "events": [dict(e) for e in self._events if e["seq"] > after], "last_seq": self._seq, "ts": now}

    def log_list(self, robot_id=None, task_id=None, event_type=None, since=None, until=None, before=None, limit=100) -> dict:
        """LQ 로그 조회 (최신순). since · until = 2026-11-29 또는 2026-11-29T14:00 (한국 시간)."""
        for d in (since, until):
            if d is not None and not re.fullmatch(r"\d{4}-\d\d-\d\d(T\d\d:\d\d)?", d):
                raise FmError(400, "날짜 형식은 2026-11-29 또는 2026-11-29T14:00 입니다")
        with self.lock:
            out = [dict(x) for x in reversed(self.logs) if (robot_id is None or x["robot_id"] == robot_id) and (task_id is None or x["task_id"] == task_id)
                   and (event_type is None or x["event_type"] == event_type) and (before is None or x["log_id"] < before)
                   and (since is None or x["logged_at"] >= since) and (until is None or x["logged_at"][:len(until)] <= until)]
        return {"logs": out[:limit], "next_before": out[limit - 1]["log_id"] if len(out) > limit else None}

    def _log(self, event_type, r, t=None, stop_order=None, point=None, detail=None):
        """RobotLog 한 줄 (DB 는 아직 메모리)."""
        self._log_id += 1
        at = time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(self.clock() + 9 * 3600))
        self.logs.append({"log_id": self._log_id, "logged_at": at, "robot_id": r.id, "task_id": t.id if t else None,
                          "stop_order": stop_order, "point_code": point, "event_type": event_type, "detail": detail})

    def _trace(self, what, **d):
        if self.on_trace is not None:
            try:
                self.on_trace({"t": self.clock(), "what": what, **d})
            except Exception:                           # 기록이 안 돼도 관제는 계속
                pass

    def _show(self, r, text):
        self._trace("MD", robot=r.id, text=text)
        self.driver.display(r.id, text)

    # ================= 로봇에서 온 것 =================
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

    def on_robot_event(self, rid: int, event: str, battery: float) -> None:
        """ME (실제 로봇만). 지금은 기록 + 비상 정지 알림만 한다 (정의서의 취소 · 충전 처리는 아직)."""
        with self.lock:
            r = self.robots.get(rid)
            if r is None:
                return
            self._heard(r)
            self._trace("ME", robot=rid, event=event, battery=round(float(battery), 1))
            if event in ("ESTOP_ON", "ESTOP_OFF"):
                self._event("ALERT", f"로봇 {rid}번 " + ("비상 정지" if event == "ESTOP_ON" else "비상 정지 풀림"), r.task, r, {"reason": "estop"})

    def robot_heard(self, rid: int, kind: str, data: dict) -> None:
        """로봇이 보낸 MB · MP 를 처음 받았을 때 한 번 기록 (연결 확인용)."""
        with self.lock:
            self._trace("HEARD", robot=rid, kind=kind, data=data)

    def robot_sent(self, rid: int, kind: str, data: dict) -> None:
        with self.lock:
            self._trace(kind, robot=rid, **data)

    def nav_accepted(self, rid: int, no: int) -> None:
        self._accepted(rid, no)

    def dock_accepted(self, rid: int, no: int) -> None:
        self._accepted(rid, no)

    def _accepted(self, rid, no):
        with self.lock:
            r = self._mine(rid, no)
            if r and r.task and r.task.status == "ASSIGNED":
                r.task.status, r.task.started_at = "IN_PROGRESS", self.clock()

    def nav_result(self, rid: int, no: int, ok: bool) -> None:
        with self.lock:
            r = self._mine(rid, no)
            if r is None or r.docking:
                return                                  # 옛 명령의 결과
            r.cmd = None
            self._trace("MN_OK" if ok else "MN_FAIL", robot=r.id, no=no, at=[round(r.x, 3), round(r.y, 3)] if r.x is not None else None)
            if ok and r.segment and not self._near(r, r.segment[-1], ARRIVE_R):
                r.retry_at = self.clock() + 0.5         # 남은 구간을 다시 보낸다
                return
            if ok:
                r.failed = False
                while r.segment:
                    self._pass(r)
                self._release(r, all_=True)
                self._advance(r)
            elif r.segment:
                self._fail(r, "주행")

    def dock_result(self, rid: int, no: int, ok: bool, message: str = "") -> None:
        with self.lock:
            r = self._mine(rid, no)
            if r is None or not r.docking:
                return
            r.cmd = None
            self._trace("MK_OK" if ok else "MK_FAIL", robot=r.id, no=no, message=message)
            if not ok:
                self._fail(r, "도킹", message)
                return
            way, r.failed, r.docking = r.docking, False, None
            if way[0] == "IN" and r.task:
                self._log("도킹 완료", r, r.task, r.task.current + 1, r.task.stops[r.task.current]["location_id"])
            r.segment = [r.path[1]]
            self._pass(r)
            self._release(r, all_=True)
            self._advance(r)

    # ================= AI 에서 온 것 =================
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
                return                                  # 모양이 틀린 답은 못 받은 것과 같다
            r.ai_down = False
            t, loc = r.task, r.ai_loc
            if r.state == "INSPECTING" and loc == t.points[t.current]:
                r.answered = True
            for d in dets:
                target, kind, score = (d.get("target"), d.get("kind"), d.get("score")) if isinstance(d, dict) else (None, None, None)
                if not isinstance(target, str) or target not in TARGET_KO or not isinstance(kind, str) or not isinstance(score, (int, float)) or not math.isfinite(score):
                    continue
                key = (loc, target, kind)               # 같은 포인트의 같은 이상은 한 번만 남긴다
                if key not in t.found:
                    t.found[key] = score
                    self._log("이상 감지", r, t, t.points.index(loc) + 1, loc,
                              {"target": target, "kind": kind, "score": score, "text": f"{loc} {TARGET_KO[target]} {ANOMALY_KO.get(kind, kind)}"})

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

    # ================= 시간 (0.1 ~ 0.2초마다) =================
    def tick(self) -> None:
        with self.lock:
            for r in self.robots.values():
                on = self._online(r)
                if r.online is not None and on != r.online:
                    self._event("ALERT", f"로봇 {r.id}번 " + ("다시 연결" if on else "통신 끊김"), r.task, r, {"reason": "online" if on else "offline"})
                    r.online = on
                if r.state == "INIT" and self._ready(r) and r.battery is not None:
                    h = self.g.nodes[r.charger]
                    if math.hypot(r.x - h.x, r.y - h.y) <= HOME_R:          # 충전소에 있는 것을 확인한 뒤에만
                        r.state = "IDLE"
                if r.state == "CHARGING" and r.battery is not None and r.battery >= BATTERY_OK:
                    r.state = "IDLE"
                    self._log("충전 완료", r, detail={"battery": round(r.battery)})
            self._allocate()
            self._mapf_update()
            for r in sorted(self.robots.values(), key=self._prio):      # 먼저 온 작업이 먼저 예약
                self._check_pass(r)
                self._release(r)
                self._advance(r)
            self._unblock()
            for r in self.robots.values():
                self._ask_ai(r)
                self._track_place(r)

    # ================= 안쪽 =================
    def _allocate(self):
        """큐에 들어온 순서대로. 쉬는 로봇이 여럿이면 앞의 작업들을 놓고 어느 로봇이 갈지만 거리로 정한다 (헝가리안).
        맨 앞 작업을 할 배터리가 되는 로봇이 없으면 그 작업은 남겨 두고 다음 작업을 본다."""
        free = [r for r in self.robots.values() if r.state in ("INIT", "IDLE") and self._can_work(r)]
        waiting = [t for t in self.tasks.values() if t.status == "WAITING"]
        while waiting and free:
            batch, waiting = waiting[:len(free)], waiting[len(free):]
            plan = allocate(self.g, [RobotView(r.id, r.node, r.battery, r.charger) for r in free],
                            [TaskView(t.id, t.type, [self._node(p) for p in t.places()], t.requested_at) for t in batch])
            for tid in sorted(plan):
                t, r = self.tasks[tid], self.robots[plan[tid]]
                t.status, t.robot_id, t.assigned_at, r.task = "ASSIGNED", r.id, self.clock(), t
                free.remove(r)
                self._event("ASSIGNED", f"로봇 {r.id}번 배정", t, r, {})
                if t.type == "patrol":
                    self._log("순찰 시작", r, t, detail={"points": len(t.points)})
                self._trace("ASSIGN", task=t.id, robot=r.id, distance=round(self.g.travel_cost(r.node, self._node(t.places()[0])), 2))
                self._go(r, t.places()[0], MOVING[t.type])

    def _can_work(self, r):
        if not self._ready(r) or r.battery is None:
            return False
        if r.state == "IDLE":
            return True
        h = self.g.nodes[r.charger]                     # INIT: 충전소에 있으면 준비된 것
        return math.hypot(r.x - h.x, r.y - h.y) <= HOME_R

    def _node(self, loc):
        """지점 → 그래프 노드 (순찰 포인트는 노드 이름이 따로 있다)."""
        return self.places[loc].get("node", loc) if loc in self.places else loc

    def _go(self, r, place, state, rejoin=False):
        self._set(r, state)
        r.goal, r.gave_way, r.ai_no = self._node(place), 0, None
        r.path = self.g.astar(r.node, r.goal)
        self._trace("PATH", robot=r.id, state=state, path=list(r.path), length=round(self.g.path_length(r.path), 2))
        if rejoin:                                      # 추종 뒤: 길에서 벗어나 있으니 먼저 지금 노드 위로
            r.path = [r.node] + r.path
        if self.mapf is None:
            self._advance(r)                            # MAPF 면 다음 tick 에 계획을 세운 뒤 보낸다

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
            r.misses += 1                               # 답이 안 온 것도 못 본 것으로 친다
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
        """추종 중에는 로봇이 길을 벗어나 사람을 따라간다 → 가장 가까운 빈 노드를 '지금 노드'로 잡아 둔다."""
        if r.state not in ("FOLLOWING", "FOLLOW_WAIT") or not self._ready(r):
            return
        free = [n for n in self.g.nodes.values() if n.kind not in ("dock", "charger") and self.tm.node_holder.get(n.id) in (None, r.id)]
        n = min(free, key=lambda n: math.hypot(n.x - r.x, n.y - r.y))
        if n.id != r.node:
            self.tm.arrive(r.id, r.node, n.id)
            r.node, r.path = n.id, [n.id]
            self.tm.place(r.id, n.id)

    def _check_pass(self, r):
        """보낸 구간의 노드를 지났나. 목적지와 칸 앞 노드는 로봇이 다 왔다고 할 때(nav_result)만 지난 것으로 본다."""
        while r.segment and not r.docking and self._ready(r):
            n = self.g.nodes[r.segment[0]]
            if math.hypot(r.x - n.x, r.y - n.y) > PASS_R:
                return
            if len(r.segment) == 1 and (n.id == r.goal or len(r.path) < 3 or self.g.is_dock_edge(r.path[1], r.path[2])):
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
            else:                                       # 계획에서 벗어남 → 다시 계획
                self.plan_dirty = True

    def _release(self, r, all_=False):
        """지나온 노드를 놓는다. 0.10 m 앞에서 '지남'이 되므로, 몸이 실제로 앞 노드에서 떨어진 뒤에 놓는다."""
        while r.leaving:
            prev, node = r.leaving[0]
            p = self.g.nodes[prev]
            if not all_ and not (self._ready(r) and math.hypot(r.x - p.x, r.y - p.y) >= min(self.g.dist(prev, node) - 0.02, LEAVE_R)):
                return
            r.leaving.pop(0)
            self.tm.arrive(r.id, prev, node)
            # 앞 노드를 놓은 뒤 갈 길을 다시 잡는다
            way = [node] + [n for _, n in r.leaving] + r.segment
            if prev in way:
                self.tm.node_holder[prev] = r.id
            zones = {self.g.nodes[n].zone for n in way} | {self.g.zone_of_edge(a, b) for a, b in zip(way, way[1:])}
            for z in zones - {None}:
                self.tm.zone_holder.setdefault(z, set()).add(r.id)

    def _advance(self, r):
        """다음에 할 일이 있으면 시킨다."""
        if r.state not in ("TO_STOP", "TO_POINT", "TO_CALL", "DOCKING", "TO_CHARGER") or not self._ready(r):
            return
        if r.retry_at is not None:                      # 실패한 명령을 다시
            if self.clock() >= r.retry_at:
                r.retry_at = None
                self._send_dock(r) if r.docking else self._send_nav(r)
            return
        if r.segment or r.docking:
            return                                      # 가는 중
        if r.node == r.goal and len(r.path) < 2:
            if r.cmd is None:
                self._arrived(r)
            return
        if len(r.path) < 2:                             # 비켜 선 뒤: 원래 목적지로 다시 계획
            r.path = self.g.astar(r.node, r.goal)
        seg, wait = [], None
        paths = {o.id: o.path for o in self.robots.values()}
        for k in range(min(LOOKAHEAD, len(r.path) - 1)):
            a, b = r.path[k], r.path[k + 1]
            dock = self.g.is_dock_edge(a, b)
            if dock and seg:
                break                                   # 칸 한 칸은 따로
            wait = self._order(r, k, a, b) if self._planned(r) else self._queued(r, b)
            wait = wait or self.tm.request(r.id, a, b, paths, r.path[k + 2] if k + 2 < len(r.path) else None)
            if wait:
                break                                   # 예약 안 됨 → 다음 tick 에 다시
            seg.append(b)
            if dock:
                break
        if not seg:
            if r.wait is None:
                self._trace("WAIT", robot=r.id, want=wait.want, blocker=wait.blocker, order=getattr(wait, "order", False))
            r.wait, r.wait_since = wait, self.clock() if r.wait is None else r.wait_since
            return
        r.wait = r.wait_since = None
        if self.g.is_dock_edge(r.node, seg[0]):
            into = self.g.nodes[seg[0]].kind == "dock"
            r.docking = ("IN", seg[0]) if into else ("OUT", r.node)
            if into and r.state != "TO_CHARGER":        # 충전 칸 도킹은 "충전소 가는 중" 그대로 (도착하면 충전 시작)
                self._set(r, "DOCKING")
            self._send_dock(r)
        else:
            r.segment = seg
            self._send_nav(r)

    # ---------- MAPF ----------
    def _mapf_update(self):
        """가는 로봇 · 서 있는 로봇이 바뀌면 (새 작업 · 도착 · 출발) CBS 로 다시 계획 → 로봇마다 노드 순서 + 통과 순서."""
        if self.mapf is None:
            return
        rs = [r for r in self.robots.values() if self._ready(r)]
        going = sorted((r for r in rs if r.state in GOING and r.goal), key=self._prio)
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
            if r.goal in taken:                         # 목적지에 다른 로봇이 있음 (예: 같은 창고) → 이 로봇은 예약 방식으로
                solo.append(r.id)
                continue
            taken.add(r.goal)
            pre = list(r.segment) or ([r.path[1]] if r.docking and len(r.path) > 1 else [])
            agents.append(Agent(r.id, r.node, r.goal, pre))
        agents += [Agent(r.id, r.node, r.node, fixed=True) for r in still]
        if all(a.fixed for a in agents):                # 가는 로봇이 모두 예약 방식 (목적지에 다른 로봇)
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
        """계획상 b 를 나보다 먼저 지나갈 로봇이 아직 안 지났으면 기다림 (통과 순서, ADG)"""
        i = self.plan_idx[r.id] + k + 1
        seq = self.plan.seq[r.id]
        if i >= len(seq) or seq[i] != b:
            return None                                 # 계획 밖 (계획이 다시 세워질 때까지 예약만)
        o = self.plan.order_block(r.id, i, a, b, self.plan_idx)
        if o is None:
            return None
        w = Waiting(r.id, b, o)
        w.order = True
        return w

    def _queued(self, r, node):
        """먼저 기다린 로봇이 먼저: 나보다 먼저 이 노드를 기다린 로봇이 있으면 새치기하지 않는다 (나 때문에 기다리거나 양보 중인 로봇은 빼고)."""
        for o in self.robots.values():
            if o is not r and o.wait and o.wait.want == node and o.wait.blocker != r.id and self._ready(o) \
                    and o.id not in self.tm.yield_to \
                    and (r.wait is None or o.wait_since < r.wait_since):
                return Waiting(r.id, node, o.id)
        return None

    def _prio(self, r):
        return (0, r.task.id) if r.task else (9, r.id)          # 먼저 온 작업이 먼저 (작업 없는 로봇은 맨 뒤)

    def _unblock(self):
        """기다리는 로봇들을 푼다: 서로 기다리면(교착) 한 대를 돌리거나 비키게, 서 있는 로봇에 막혔으면 돌아가게."""
        held = [r for r in self.robots.values() if r.wait and self._ready(r)]
        cyc = self.tm.find_cycle({r.id: r.wait for r in held})
        if cyc and self.plan is not None:
            # 계획 중에는 잠깐의 순환 대기를 교착으로 보지 않는다
            # 계획이 있을 때는 같은 원이 CYCLE_S 넘게 이어질 때만 교착으로 본다.
            key, now = frozenset(cyc), self.clock()
            if self._cyc is None or self._cyc[0] != key:
                self._cyc = (key, now)
            if now - self._cyc[1] < CYCLE_S:
                cyc = []
        else:
            self._cyc = None
        if cyc:
            rs = self.robots
            blocked = {rs[o].wait.blocker: o for o in cyc}              # 로봇 → 그 로봇에 막힌 로봇
            # 꽉 찬 구역 앞에서 기다리는 로봇이 먼저 비킨다
            # 여러 번 비킨 로봇은 덜 고른다 (같은 로봇만 끝없이 비키지 않게)
            prio = {i: (-(r.gave_way // 3), bool(r.wait and r.wait.want.startswith("zone:")), *self._prio(r)) for i, r in rs.items()}
            for v in sorted(cyc, key=prio.get, reverse=True):           # 바로 옆이 자기 충전 칸이면 거기로 비킨다
                r = rs[v]
                if r.goal != r.charger and r.charger in self.g.adj[r.node] and self.tm.node_holder.get(r.charger) is None:
                    self.tm.stats["deadlocks"] += 1
                    self.tm.stats["retreats"] += 1
                    self.tm.yield_to.pop(v, None)
                    route, how = [r.node, r.charger], "retreat"
                    self.tm.last_cost, self.tm.last_options = None, [{"robot": v, "how": "own_charger", "to": r.charger, "cost": None}]
                    break
            else:
                v, route, how = self.tm.resolve(cyc, prio, {i: r.node for i, r in rs.items()},
                                                {i: r.goal or r.node for i, r in rs.items()}, {i: r.path for i, r in rs.items()})
            if how == "retreat":                                        # 내가 막은 로봇이 지나갈 때까지 양보
                self.tm.retreating[v] = (route[-1], blocked[v])
            rs[v].gave_way += 1
            if self.plan is not None:                   # 계획이 있는데 교착: 이 상황에서는 계획 없이 (예약 방식으로)
                self.plan, self.plan_off = None, self.plan_sig
            self._trace("DEADLOCK", robots=list(cyc), victim=v, how=how, path=list(route), cost=getattr(self.tm, "last_cost", None), options=getattr(self.tm, "last_options", None))
            self._reroute(rs[v], route)
            return
        for r in held:
            b = self.robots[r.wait.blocker]
            parked = b.state in ("LOAD_WAIT", "IDLE", "CHARGING", "INIT", "REGISTERING", "FOLLOWING", "FOLLOW_WAIT") or not self._ready(b)
            if parked and not r.wait.want.startswith("zone:") and self.clock() - r.wait_since > DETOUR_S:
                alt = self.g.astar(r.node, r.goal, blocked={r.wait.want})
                if len(alt) > 1 and alt != r.path and r.wait.want not in alt:
                    self._reroute(r, alt)
                else:
                    r.wait_since = self.clock()

    @staticmethod
    def _reroute(r, path):
        r.path, r.wait, r.wait_since = path, None, None   # (MAPF 면 _unblock 이 이미 계획을 껐다)

    def _send_nav(self, r):
        self._cmd += 1
        r.cmd = self._cmd
        pose = dict(zip(r.path, self.g.poses(r.path)))
        poses = [(n, *pose[n]) for n in r.segment]
        self._trace("MN", robot=r.id, no=r.cmd, poses=[[n, round(x, 3), round(y, 3), round(yaw, 3)] for n, x, y, yaw in poses])
        nd = self.g.nodes[r.node]
        self.driver.navigate(r.id, r.cmd, poses, prev=(r.node, nd.x, nd.y))

    def _send_dock(self, r):
        self._cmd += 1
        r.cmd = self._cmd
        self._trace("MK", robot=r.id, no=r.cmd, direction=r.docking[0], slot=r.docking[1])
        self.driver.dock(r.id, r.cmd, *r.docking)

    def _arrived(self, r):
        r.goal = None
        if r.state == "TO_CHARGER":
            self._set(r, "CHARGING")
            self._log("충전 시작", r, detail={"battery": round(r.battery)})
            return
        t = r.task
        if t.status == "ASSIGNED":                      # 이미 그 자리에 있었음
            t.status, t.started_at = "IN_PROGRESS", self.clock()
        if t.type == "patrol":
            r.answered, r.ai_no, r.ai_at = False, None, -1e9
            self._set(r, "INSPECTING")
        elif t.type == "follow":
            r.hits, r.ai_at = (None, 0), -1e9
            self._set(r, "REGISTERING")
            self._show(r, "앞에 서세요")
            self._event("STATUS", "로봇 앞에 서세요", t, r, {})
        else:
            self._set(r, "LOAD_WAIT")
            s = t.stops[t.current]
            self._show(r, f"{KIND_KO[s['kind']]} 대기 #{r.id}")
            self._event("STATUS", "상하차 대기", t, r, {"location_id": s["location_id"], "kind": s["kind"]})

    def _fail(self, r, what, message=""):
        r.retry_at = self.clock() + RETRY_S
        if not r.failed:
            self._event("ALERT", f"로봇 {r.id}번 {what} 실패", r.task, r, {"reason": "nav_failed"} | ({"message": message} if message else {}))
        r.failed = True

    def _mine(self, rid, no):
        r = self.robots.get(rid)
        return r if r and r.cmd is not None and r.cmd == no else None

    def _near(self, r, node, dist):
        n = self.g.nodes[node]
        return math.hypot(r.x - n.x, r.y - n.y) <= dist

    def _heard(self, r):
        r.seen = self.clock()
        if r.online is None:                            # 처음 연결은 알리지 않는다
            r.online = True

    def _online(self, r):
        return r.seen is not None and self.clock() - r.seen <= OFFLINE_S

    def _ready(self, r):
        return self._online(r) and r.localized

    def _event(self, kind, text, t, r, data):
        self._seq += 1
        self._events.append({"seq": self._seq, "kind": kind, "task_id": t.id if t else None, "robot_id": r.id if r else None,
                             "text": text, "data": data, "ts": self.clock()})

    @staticmethod
    def _who(b, need_name=True):
        """Web 이 로그인을 확인하고 붙인 사람 (user · user_name · role)."""
        if type(b.get("user")) is not int or b.get("role") not in ("worker", "admin") or (need_name and not isinstance(b.get("user_name"), str)):
            raise FmError(400, "요청한 사람 정보가 없습니다")
        return b["user"], b.get("user_name"), b["role"]
