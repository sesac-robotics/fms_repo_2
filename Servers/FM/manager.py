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
import aisle

PASS_R = 0.10         # 노드에서 이 거리(m) 안이면 지났다고 본다
LEAVE_R = 0.25        # 지나온 노드에서 이만큼(짧은 간선은 거의 끝까지) 떨어져야 그 노드를 놓는다
ARRIVE_R = 0.15       # Nav2 성공이어도 노드에서 이보다 멀면 도착 아님
MOVED_R = 0.30        # (FM_HOME_ANY) 쉬는 로봇이 지금 노드에서 이만큼 벗어나면 가장 가까운 노드로 다시 잡음
HOME_R = 0.20         # 켤 때 충전소에서 이 거리(m) 안이어야 준비됨
HOME_ANY = os.environ.get("FM_HOME_ANY") == "1"   # 시험용: 충전소가 아니어도 준비됨. 충전소에서 멀면 지금 자리에서 가장 가까운 노드에서 시작 (12-09)
LOOKAHEAD = int(os.environ.get("FM_LOOKAHEAD", "2"))   # 한 번에 예약 · 주행할 노드 수
DOCK_SIDE = os.environ.get("FM_DOCK_SIDE", "1") != "0"   # 통로 규칙 2 (도킹 방향: 옆 칸 로봇 반대쪽에서 들어옴, aisle.entry_bans). 0 = 끔 (12-15 실험)
SLOW_NEAR_DOCK = os.environ.get("FM_SLOW_NEAR_DOCK", "0") == "1"   # 1 = 예전처럼 칸 5 노드 앞부터 다 서서 다음 명령 (12-15 전)
OFFLINE_S = 3.0       # MB · MP 가 이 시간 넘게 없으면 끊김
RETRY_S = 2.0         # 실패한 구간을 다시 보내기까지
RETRY_MAX = int(os.environ.get("FM_RETRY_MAX", "0"))   # 연속 실패 뒤 다시 보내는 횟수, 넘으면 멈추고 관리자 알림. 0 = 제한 없음 (12-11 사용자: 제한 풀기, 기본 0)
SLOT_BACK = 0.20      # 칸에 들어간 로봇: ROS 위치(base_link, 칸 밖을 봄)에서 뒤로 이만큼 = 칸 가운데쯤
SLOT_TOL = 0.08       # 그 점이 다른 칸 가운데에서 이 안이면 그 칸에 들어간 것 (칸 간격 14.5 cm)
ACK_S = 5.0           # (cmd) 명령을 보내고 이만큼 로봇 답(ACCEPTED)이 없으면 실패로 보고 다시 보냄 (12-11 mate5: 임무 노드가 꺼져 답 없음)
CYCLE_S = 1.0         # (MAPF) 서로 기다림이 이만큼 이어져야 교착
SLOT_NEIGHBOR_WAIT = os.environ.get("FM_SLOT_NEIGHBOR_WAIT", "1") == "1"   # 041: 같은 줄 옆 칸에 로봇이 들어가 있으면 그 로봇이 나갈 때까지 도킹하러 안 감 (12-16 mate2 3-2 · mate4 3-3)
ORDER_SKIP_PARKED = os.environ.get("FM_ORDER_SKIP_PARKED", "1") == "1"   # 041: 계획 순서상 먼저인 로봇이 칸에서 일하는 중(서 있음)이고 내 남은 길이 그 로봇의 나올 길과 안 겹치면 순서를 기다리지 않고 감
SCAN_DEADLOCK_S = float(os.environ.get("FM_SCAN_DEADLOCK_S", "5"))       # 041: 라이다 장애물로 선 로봇을 이만큼 기다리는 로봇이 있으면 앞 예약을 양보
SCAN_ALERT_S = float(os.environ.get("FM_SCAN_ALERT_S", "60"))            # 041: 라이다 정지가 이만큼 이어지면 관리자 알림
DETOUR_S = 4.0        # 서 있는 로봇에 막혀 이만큼 기다리면 돌아갈 길을 찾는다
BATTERY_OK = 80.0     # 이 이상이면 충전 → 작업 대기
AUTO_DONE_S = float(os.environ.get("FM_AUTO_DONE_S", "0"))   # 시험용: 작업 칸 도킹 성공 후 상하차 자동 완료 시간 (0 = 끔)
REASSIGN = os.environ.get("FM_REASSIGN", "1") == "1"   # 충전소로 돌아가는 중인 로봇도 작업 후보 (배터리 조건은 할당 규칙 그대로) (12-12 사용자)
KEEP_DONE_S = 600.0   # 끝난 작업을 ST 에 남겨 두는 시간
AI_S = 0.2            # AR · AT 주기
# 순찰 중 AN 은 주기 없이 FM 이 받은 로봇 사진을 모두 보낸다 (ai_client.stream)
INSPECT_DWELL = 2.0   # 포인트에 서서 점검하는 시간 (이 안에 AN 답을 받아야 다음으로)
AI_WAIT = 2.0         # AI 답을 이만큼 못 받으면 다시 묻는다
AI_DOWN = 10.0        # 순찰 점검에서 이만큼 답이 없으면 알리고 다음 포인트로
REGISTER_N, LOST_N = 3, 5        # AR 연속 찾음 · AT 연속 놓침
KIND_KO = {"load": "상차", "unload": "하차"}
TARGET_KO = {"crop": "작물", "facility": "시설물"}
ANOMALY_KO = {"disease": "병해", "pest": "해충", "wilting": "시듦", "crack": "벽 균열"}
YIELD_R = 0.9        # (비전 구역) 운반 로봇이 추종 로봇에 이만큼 가까워지고, 추종 로봇이 그 길 위(LANE_R 안)에 있으면 추종 로봇을 비켜 세운다
LANE_R = 0.20        # 길에서 이 거리 안에 있으면 '길 위'
PASSED_R = 0.45      # 운반 로봇이 추종 로봇을 지나 이만큼 멀어지면 (두 로봇 길이 반씩 + 여유) (그리고 추종 로봇이 남은 길 위에 없으면) 다시 따라가게 한다
STOP_AT = {n for n in os.environ.get("FM_STOP_AT", "EB").split(",") if n}   # 좁은 모퉁이: 지나가지 않고 여기서 섰다가 꺾는다 (12-11: 로봇이 15 cm 앞에서 '지남' 처리하고 질러가다 EB 옆 블록 모서리에 낌)
# 12-14 실물 mate1: T1 → TM → M1 을 이어서 받고 TM 앞에서 질러 들어가다 가운데 통로(폭 17 cm) 입구에 비스듬히(-41°) 걸려 Nav2 ABORTED 반복 → TM · MB 추가
STOP_AT |= {"TM", "MB"} if "FM_STOP_AT" not in os.environ else set()
LINK_CMD = os.environ.get("FM_LINK", "cmd") == "cmd"   # 로봇이 주행 · 도킹을 함 → 마지막 구간에 접근 노드 + 칸을 한 명령으로 (12-09)
DIRECT_FOLLOW = not LINK_CMD and (os.environ.get("FM_NAV", "poses") == "follow" or os.environ.get("FM_LINK") == "follow")   # 035: FM_LINK=follow 도 FollowPath
PLANNER = os.environ.get("FM_PLANNER", "mapf")
from navgraph import NO_ROTATE                                # noqa: E402  032: 회전 못 하는 로봇 (FM_NO_ROTATE, 비우면 main 그대로)
CORNER_PASS_ALL = os.environ.get("FM_CORNER_PASS", "all") == "all"     # 041: 모든 모퉁이(중앙통로 포함)에서 구간을 끊지 않음 → 서지 않고 호로 지나감
STOP_TURN = math.radians(45)                                 # 032: 이보다 크게 꺾는 창고 · 재배지 노드에는 세우지 않음   # mapf = CBS 로 통과 순서까지 (기본) · reserve = 노드 예약만
GOING = ("TO_STOP", "TO_POINT", "TO_CALL", "DOCKING", "TO_CHARGER")
# 우선순위 (12-14 사용자: 통일) — ① 이미 잡은 노드는 뺏지 않음 ② 작업 종류 ③ 먼저 온 작업 ④ (같은 노드 기다림) 먼저 기다린 로봇
PRIO_RANK = {"follow": 0, "load": 1, "patrol": 2}     # 작업 없음(복귀 · 대기) = 3
PRIO_W = {0: 3.0, 1: 2.0, 2: 1.0, 3: 0.5}               # CBS 비용 무게 (mapf.Agent.w)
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
    found: list = field(default_factory=list)             # 순찰에서 찾은 이상 (AI 가 새로 확정한 것마다 하나)
    counts: dict | None = None                            # 순찰에서 AI 가 센 딸기 (fruits · ripe · half_ripe · unripe, 작업마다 누적)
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
            return d | {"current": self.current, "route_id": self.route_id, "points": list(self.points), "anomalies": len(self.found), "counts": self.counts}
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
    fails: int = 0                          # 연속 실패 수 (성공하면 0)
    stuck: bool = False                     # RETRY_MAX 넘게 실패 → 멈춤. 관리자가 '취소·복귀' 하면 풀림
    cmd_at: float = 0.0                     # 지금 명령을 보낸 때
    acked: bool = False                     # 지금 명령에 로봇이 답(ACCEPTED · PASSED)했나
    scan_cmd: int | None = None             # 라이다 감시 중인 논리적 주행 명령
    scan_reason: str | None = None
    scan_trigger: str | None = None         # 041: obstacle · path_tracking · sensor · map
    scan_since: float | None = None         # 041: 라이다 정지 시작 (알림용)
    scan_alerted: bool = False
    scan_released: list = field(default_factory=list)   # 041: 교착이라 다른 로봇에게 양보한 (아직 안 간) 노드 → 다시 가기 전에 다시 잡음
    battery: float | None = None
    localized: bool = False
    x: float | None = None
    y: float | None = None
    yaw: float | None = None
    seen: float | None = None
    ai_no: int | None = None                # 답을 기다리는 AI 요청 번호
    ai_at: float = -1e9                     # 마지막으로 물은 때
    since: float = 0.0                      # 지금 상태가 된 때
    auto_done_at: float | None = None       # 현재 작업 칸 도킹 성공 후 자동 완료할 시각
    ai_loc: str | None = None               # AN 을 보내는 포인트 (ai_stream 으로 알려 준 값)
    ai_stream: tuple | None = None          # AN: (작업 번호, 포인트) — 바뀔 때만 ai.stream 을 부른다
    answered: bool = False                  # 이 포인트에서 AN 답을 받았나
    ai_down: bool = False
    hits: tuple = (None, 0)                 # AR 연속 찾음 (사람, 횟수)
    misses: int = 0                         # AT 연속 놓침
    online: bool | None = None              # 마지막으로 본 연결 상태 (None = 아직 한 번도 안 옴)
    yield_for: int | None = None            # (추종) 이 로봇이 지나가도록 비켜 서 있음


class Manager:
    def __init__(self, g, data: dict, driver, robots: dict[int, str], clock=time.time, ai=None):
        self.g, self.driver, self.clock, self.ai = g, driver, clock, ai
        self.scan_guard_enabled = getattr(driver, "scan_guard_enabled", False)
        self.routes = {r["id"]: r["points"] for r in data["routes"]}
        self.places = {l["id"]: l for l in data["locations"]}
        # 작업 번호: 마지막 번호를 FM_TASK_FILE 에 남겨 다시 켜도 이어 붙인다 (DB 가 생기기 전까지).
        # 다시 켜면 1 부터 시작해 AI 서버가 같은 task_id 에 딸기 수를 이어 셌다 (12-08)
        self.task_file = os.environ.get("FM_TASK_FILE")
        try:
            self.task_base = int(open(self.task_file).read().strip()) if self.task_file else 0
        except (OSError, ValueError):
            self.task_base = 0
        self.lock = threading.RLock()
        self.tm = TrafficManager(g)
        self.nbrs = aisle.row_neighbors(g)              # 선반 칸 → 같은 줄 옆 칸 (창고 통로 규칙, aisle.py)
        self.robots = {i: Robot(i, n, n, path=[n]) for i, n in robots.items()}
        for r in self.robots.values():
            self.tm.place(r.id, r.node)
        self.tasks: dict[int, Task] = {}
        self._events: deque = deque(maxlen=200)
        self.logs: deque = deque(maxlen=1000)           # RobotLog 자리 (DB 는 아직). 이상 감지는 알림이 아니라 여기에만 남긴다
        self.on_trace = None                             # 오간 것을 기록할 함수 (dict 하나). 설명 · 점검용
        self._seq = self._cmd = self._log_id = 0
        # MAPF 계획 상태
        self.mapf = CBS(g, trace=os.environ.get("FM_MAPF_TRACE", "1") == "1") if PLANNER == "mapf" else None   # trace = CBS 과정 기록 (RViz /fm/mapf · 검증 화면)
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
            t = Task(self.task_base + len(self.tasks) + 1, b["type"], user, name, self.clock(), **what)
            self.tasks[t.id] = t
            if self.task_file:
                try:
                    with open(self.task_file + ".tmp", "w") as f:
                        f.write(str(t.id))
                    os.replace(self.task_file + ".tmp", self.task_file)
                except OSError as e:
                    print("작업 번호 파일을 못 씀:", e, flush=True)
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
            self._finish_stop(t, r)
            return t.json()

    def _finish_stop(self, t, r, auto=False):
        stop = t.stops[t.current]
        stop["done"] = True
        self._trace("SD", task=t.id, robot=r.id, place=stop["location_id"], auto=auto)
        self._log("상하차 완료", r, t, t.current + 1, stop["location_id"], {"robot_no": r.id, "auto": auto})
        self._show(r, "")
        if t.current + 1 < len(t.stops):
            t.current += 1
            loc = t.stops[t.current]["location_id"]
            self._event("STATUS", "다음 지점으로 이동", t, r, {"location_id": loc})
            self._go(r, loc, "TO_STOP")
        else:
            self._complete(r, "운반 완료", {})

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

    def recall(self, rid: int, b: dict) -> dict:
        """[시험용 TEST-RECALL, 시험 끝나면 지우기] RC 충전소로 복귀 (관리자): 하던 작업을 멈추고(중단) 로봇을 자기 충전소로 보낸다. 칸에 들어가 있으면 칸에서 나와서 간다."""
        _, _, role = self._who(b, need_name=False)
        if role != "admin":
            raise FmError(403, "충전소 복귀는 관리자만 할 수 있습니다")
        with self.lock:
            r = self.robots.get(rid)
            if r is None:
                raise FmError(404, "없는 로봇입니다")
            if not self._online(r) or not self._ready(r):
                raise FmError(409, "로봇이 연결 · 위치 준비가 안 되었습니다")
            if r.state in ("FOLLOWING", "FOLLOW_WAIT", "REGISTERING"):
                raise FmError(409, "추종 중입니다. 추종을 먼저 끝내세요")
            if r.state in ("CHARGING", "TO_CHARGER") or (r.node == r.charger and not r.task):
                raise FmError(409, "이미 충전소에 있거나 가는 중입니다")
            if self.scan_guard_enabled and r.cmd is not None:
                raise FmError(409, "현재 예약 구간의 주행·도킹이 끝난 뒤 복귀하세요")
            return self._recall(r)

    def _recall(self, r):
        t = r.task
        if t is not None:
            r.task = None
            t.status, t.finished_at, t.wait_reason = "CANCELED", self.clock(), None
            self._show(r, "")
            self._event("DONE", "관리자가 충전소로 복귀시킴 (작업 중단)", t, r, {})
        r.docking, r.segment, r.retry_at, r.failed, r.cmd, r.wait, r.wait_since = None, [], None, False, None, None, None
        r.fails, r.stuck = 0, False
        self._release(r, all_=True)
        self._trace("RC", robot=r.id, node=r.node, task=t.id if t else None)
        self._go(r, r.charger, "TO_CHARGER")
        return {"robot_id": r.id, "state": r.state, "goal": r.charger, "canceled_task": t.id if t else None}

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
            robots = [{"id": r.id, "state": r.state, "node": r.node, "home": r.charger, "x": r.x if r.localized else None, "y": r.y if r.localized else None,
                       "yaw": r.yaw if r.localized else None, "battery": None if r.battery is None else round(r.battery), "charging": r.state == "CHARGING",
                       "online": self._online(r), "task_id": r.task.id if r.task else None, "scan_wait": r.scan_reason,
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

    def scan_started(self, rid, no):
        with self.lock:
            r = self._mine(rid, no)
            if r is None:
                return False
            r.scan_cmd = no
            return True

    def scan_wait(self, rid, no, reason, hit=None, *, trigger="action", tracking=None):
        with self.lock:
            r = self._mine(rid, no)
            if r is not None and r.scan_reason is None:
                r.scan_since, r.scan_alerted = self.clock(), False
            if r is not None:
                r.scan_trigger = trigger
            if r is not None and r.scan_reason != reason:
                r.scan_reason = reason
                self._trace("SCAN_PAUSE", robot=rid, no=no, reason=reason, hit=hit, trigger=trigger, tracking=tracking)

    def scan_running(self, rid, no):
        with self.lock:
            r = self._mine(rid, no)
            if r is not None:
                if r.scan_reason is not None:
                    self._trace("SCAN_RESUME", robot=rid, no=no, previous_reason=r.scan_reason)
                r.scan_reason, r.scan_trigger, r.scan_since = None, None, None
                self._accepted(rid, no)

    def scan_finished(self, rid, no, ok):
        with self.lock:
            r = self._mine(rid, no)
            if r is None:
                return
            r.scan_cmd, r.scan_reason, r.scan_trigger, r.scan_since = None, None, None, None
            r.scan_released = []
            self.nav_result(rid, no, ok)

    def scan_may_resume(self, rid, no) -> bool:
        """041: 교착이라 양보했던 노드를 다시 잡을 수 있어야 다시 간다 (다른 로봇이 지나간 뒤)"""
        with self.lock:
            r = self._mine(rid, no)
            if r is None or not r.scan_released:
                return True
            for n in r.scan_released:
                h = self.tm.node_holder.get(n)
                if h not in (None, r.id) or any(self.tm.node_holder.get(d) not in (None, r.id) for d in self.g.near.get(n, ())):
                    return False
            for n in r.scan_released:
                self.tm.node_holder[n] = r.id
            self._trace("SCAN_REHOLD", robot=rid, no=no, nodes=list(r.scan_released))
            r.scan_released = []
            return True

    def _scan_deadlock(self):
        """041: A 가 라이다 장애물로 서 있고, B 가 A 의 예약 때문에 기다림 → A 가 아직 안 간 앞 노드 예약을 풀어 B 를 먼저 보냄.
        (12-16: mate4 가 3-2 칸 mate2 꼬리 앞에서 정지 · mate2 는 mate4 의 E3 예약(가까운 노드) 때문에 E2 로 못 나옴)"""
        now = self.clock()
        for a in self.robots.values():
            if a.scan_trigger != "obstacle" or a.scan_reason is None or a.scan_released:
                continue
            waiters = [b for b in self.robots.values() if b.id != a.id and b.wait is not None and b.wait.blocker == a.id
                       and b.wait_since is not None and now - b.wait_since >= SCAN_DEADLOCK_S]
            if not waiters or a.x is None:
                continue
            free = [n for n in a.segment if self.tm.node_holder.get(n) == a.id
                    and math.hypot(self.g.nodes[n].x - a.x, self.g.nodes[n].y - a.y) > 0.15]
            if not free:
                continue
            for n in free:
                del self.tm.node_holder[n]
            a.scan_released = free
            self._trace("SCAN_DEADLOCK", robot=a.id, waiting=[b.id for b in waiters], released=free, reason=a.scan_reason)

    def _scan_alert(self):
        now = self.clock()
        for r in self.robots.values():
            if r.scan_reason is not None and r.scan_since is not None and not r.scan_alerted and now - r.scan_since >= SCAN_ALERT_S:
                r.scan_alerted = True
                self._trace("SCAN_LONG", robot=r.id, sec=round(now - r.scan_since), reason=r.scan_reason, trigger=r.scan_trigger)
                self._event("ALERT", f"로봇 {r.id}번 라이다 정지 {SCAN_ALERT_S:.0f}초 넘음 ({r.scan_reason}). 현장 확인", r.task, r,
                            {"reason": "scan_long", "message": r.scan_reason})

    def dock_accepted(self, rid: int, no: int) -> None:
        self._accepted(rid, no)

    def _accepted(self, rid, no):
        with self.lock:
            r = self._mine(rid, no)
            if r:
                r.acked = True
            if r and r.task and r.task.status == "ASSIGNED":
                r.task.status, r.task.started_at = "IN_PROGRESS", self.clock()

    def nav_result(self, rid: int, no: int, ok: bool, trust: bool = False) -> None:
        """trust = 로봇이 '마지막 노드에 섰다'(MS ARRIVED)고 한 것 → 위치(MP)가 늦게 와도 도착으로 본다"""
        with self.lock:
            r = self._mine(rid, no)
            if r is None or r.docking:
                return                                  # 옛 명령의 결과
            r.cmd = None
            self._trace("MN_OK" if ok else "MN_FAIL", robot=r.id, no=no, at=[round(r.x, 3), round(r.y, 3)] if r.x is not None else None)
            if ok and not trust and r.segment and not self._near(r, r.segment[-1], ARRIVE_R):
                r.retry_at = self.clock() + 0.5         # 남은 구간을 다시 보낸다
                return
            if ok:
                r.failed, r.fails = False, 0
                while r.segment:
                    self._pass(r, "robot" if trust else "pose")
                self._release(r, all_=True)
                self._advance(r)
            elif r.segment:
                self._fail(r, "주행")

    def node_passed(self, rid: int, no: int, node: str) -> None:
        """MS PASSED: 로봇이 노드를 지났다고 알림 (FM_LINK=cmd). 위치(MP)로 보는 _check_pass 보다 먼저 오면 이것으로 지난다."""
        with self.lock:
            r = self._mine(rid, no)
            if r is not None:
                r.acked = True
            if r is None or node not in r.segment:      # (도킹 중에도: 접근 노드 + 칸 명령의 접근 노드)
                return
            while r.segment and r.segment[0] != node:      # 앞 노드 보고를 못 받았으면 같이 지남
                self._pass(r, "robot")
            self._pass(r, "robot")

    def dock_result(self, rid: int, no: int, ok: bool, message: str = "") -> None:
        with self.lock:
            r = self._mine(rid, no)
            if r is None or not r.docking:
                return
            r.cmd = None
            self._trace("MK_OK" if ok else "MK_FAIL", robot=r.id, no=no, message=message)
            if not ok:
                if r.docking[0] == "OUT":
                    real = self._real_slot(r, r.docking[1])
                    if real != r.docking[1]:                # 다른 칸에서 나오려 했음 → 실제 칸에서 나오게
                        self._wrong_slot(r, r.docking[1], real)
                        r.docking = ("OUT", real)
                        r.path = self._astar(r, real) if r.goal else [real]
                        self.plan_dirty = True
                self._fail(r, "도킹", message)
                return
            way, r.failed, r.fails, r.docking = r.docking, False, 0, None
            if way[0] == "IN" and r.task and r.task.current < len(r.task.stops):     # 작업 끝난 뒤 충전소로 들어간 도킹은 단계 없음
                self._log("도킹 완료", r, r.task, r.task.current + 1, r.task.stops[r.task.current]["location_id"])
            while r.segment:                            # (접근 노드 + 칸) 접근 노드 지남 보고를 못 받았으면 같이
                self._pass(r, "robot")
            r.segment = [r.path[1]]
            self._pass(r, "robot")
            if way[0] == "IN":
                real = self._real_slot(r, r.node)
                if real != r.node:                      # 로봇이 옆 칸으로 들어감 → 실제 칸을 지금 노드로 (12-11 mate5: 2-2 대신 2-1)
                    self._wrong_slot(r, r.node, real)
                    r.goal, r.path = real, [real]
                elif AUTO_DONE_S > 0 and r.task is not None and r.task.type == "load" and r.node == r.goal:
                    r.auto_done_at = self.clock() + AUTO_DONE_S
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
            if r is None or r.state not in ("FOLLOWING", "FOLLOW_WAIT") or r.task.wait_reason in ("paused", "yield"):
                return
            found, theta, dist = self._seen_person(res)
            if not found:
                r.misses += 1
                if r.misses >= LOST_N and r.state == "FOLLOWING":
                    self._log("추종자 놓침", r, r.task, detail={"frames": LOST_N})
                    self._follow_wait(r, "lost", "LOST", "추종자 찾는 중")
                return
            r.misses = 0
            if r.state == "FOLLOW_WAIT":            # (비켜 서는 중은 위에서 돌려보냄)
                self._log("추종자 찾음", r, r.task)
                self._follow_go(r, "FOUND", theta, dist)
            else:
                self._mf(r, "UPDATE", "NONE", theta, dist)

    def inspect_result(self, rid: int, task_id, loc, res) -> None:
        """AN 답 (사진마다). 그 순찰 작업이 아직 그 로봇에 있을 때만 쓴다."""
        with self.lock:
            r = self.robots.get(rid)
            if r is None or r.task is None or r.task.type != "patrol" or r.task.id != task_id or loc not in r.task.points:
                return
            dets = res.get("detections") if isinstance(res, dict) else None
            if not isinstance(dets, list):
                return                                  # 모양이 틀린 답은 못 받은 것과 같다
            r.ai_down = False
            t = r.task
            c = res.get("counts")
            if isinstance(c, dict):                     # AI 가 작업(task_id)마다 누적해 세므로 마지막 값을 둔다
                new = {k: c.get(k) for k in ("fruits", "ripe", "half_ripe", "unripe") if isinstance(c.get(k), int)}
                if new != t.counts:                     # 바뀔 때마다 기록 (AI 팀과 맞춰 보기, 12-08)
                    self._trace("COUNTS", robot=rid, task=t.id, loc=loc, prev=t.counts, counts=new,
                                raw={k: c.get(k) for k in ("fruits", "ripe", "half_ripe", "unripe")})
                t.counts = new
            if r.state == "INSPECTING" and loc == t.points[t.current]:
                r.answered = True
            for d in dets:
                target, kind, score = (d.get("target"), d.get("kind"), d.get("score")) if isinstance(d, dict) else (None, None, None)
                if not isinstance(target, str) or target not in TARGET_KO or not isinstance(kind, str):
                    continue
                if not isinstance(score, (int, float)) or not math.isfinite(score):
                    score = None                        # AI 서버는 score 없이 보낸다 (12-08)
                disease = d.get("disease") if isinstance(d.get("disease"), str) else None   # 병 이름 (예: 잿빛곰팡이병)
                on_fruit = d.get("on_fruit") if isinstance(d.get("on_fruit"), bool) else None   # true 딸기 · false 잎 · 기타
                t.found.append((loc, target, kind, disease, on_fruit))   # AI 가 새로 확정한 것만 보내므로 FM 은 거르지 않는다 (12-08)
                name = disease or ANOMALY_KO.get(kind, kind)
                where = "" if on_fruit is None else (" (딸기)" if on_fruit else " (잎 · 기타)")
                self._log("이상 감지", r, t, t.points.index(loc) + 1, loc,
                          {"target": target, "kind": kind, "score": score, "disease": disease, "on_fruit": on_fruit,
                           "text": f"{loc} {TARGET_KO[target]} {name}{where}"})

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
                    if math.hypot(r.x - h.x, r.y - h.y) <= HOME_R:       # 충전소에 있는 것을 확인한 뒤에만
                        r.state = "IDLE"
                        self._trace("READY_AT", **self._where(r))
                    elif HOME_ANY:                                       # 충전소 밖: 가장 가까운 노드에서 시작 (도킹 OUT 없이)
                        self._snap(r)
                        self._trace("START", **self._where(r))
                        r.state = "IDLE"
                if r.state == "CHARGING" and r.battery is not None and r.battery >= BATTERY_OK:
                    r.state = "IDLE"
                    self._log("충전 완료", r, detail={"battery": round(r.battery)})
                if (r.state == "LOAD_WAIT" and r.auto_done_at is not None
                        and r.task is not None and r.task.status == "IN_PROGRESS"
                        and on and r.localized and self.clock() >= r.auto_done_at):
                    self._finish_stop(r.task, r, auto=True)
            if HOME_ANY:                                # 쉬는 로봇을 손으로 옮기거나 위치를 다시 잡으면 (RViz) 지금 노드도 따라감
                for r in self.robots.values():
                    if r.state == "IDLE" and not r.task and self._ready(r):
                        n = self.g.nodes[r.node]
                        if math.hypot(r.x - n.x, r.y - n.y) > MOVED_R:
                            old = r.node
                            self._snap(r)
                            if r.node != old:
                                self._trace("MOVED", old=old, **self._where(r))
            self._allocate()
            self._mapf_update()
            for r in sorted(self.robots.values(), key=self._prio):      # 먼저 온 작업이 먼저 예약
                self._check_pass(r)
                self._release(r)
                self._advance(r)
            self._unblock()
            if self.scan_guard_enabled:
                self._scan_deadlock()
                self._scan_alert()
            self._give_way_follow()
            for r in self.robots.values():
                self._ask_ai(r)
                self._track_place(r)

    # ================= 안쪽 =================
    def _allocate(self):
        """큐에 들어온 순서대로. 쉬는 로봇이 여럿이면 앞의 작업들을 놓고 어느 로봇이 갈지만 거리로 정한다 (헝가리안).
        맨 앞 작업을 할 배터리가 되는 로봇이 없으면 그 작업은 남겨 두고 다음 작업을 본다."""
        free = [r for r in self.robots.values() if r.state in ("INIT", "IDLE") and self._can_work(r)
                or REASSIGN and r.state == "TO_CHARGER" and not r.docking and self._ready(r) and r.battery is not None
                and (not self.scan_guard_enabled or r.cmd is None)]
        waiting = [t for t in self.tasks.values() if t.status == "WAITING"]
        while waiting and free:
            batch, waiting = waiting[:len(free)], waiting[len(free):]
            plan = allocate(self.g, [RobotView(r.id, r.node, r.battery, r.charger) for r in free],
                            [TaskView(t.id, t.type, [self._node(p) for p in t.places()], t.requested_at) for t in batch])
            for tid in sorted(plan):
                t, r = self.tasks[tid], self.robots[plan[tid]]
                t.status, t.robot_id, t.assigned_at, r.task = "ASSIGNED", r.id, self.clock(), t
                free.remove(r)
                if r.state == "TO_CHARGER":             # 돌아가던 길을 버리고 지금 노드에서 작업 쪽으로 (recall 과 같은 방법)
                    r.segment, r.retry_at, r.failed, r.cmd, r.wait, r.wait_since, r.fails, r.stuck = [], None, False, None, None, None, 0, False
                    self._release(r, all_=True)
                    self._trace("REASSIGN", robot=r.id, node=r.node, battery=round(r.battery), task=t.id)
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
        r.auto_done_at = None
        r.goal, r.gave_way, r.ai_no = self._node(place), 0, None
        r.path = self._astar(r, r.node)
        self._trace("PATH", robot=r.id, state=state, path=list(r.path), length=round(self.g.path_length(r.path), 2))
        if rejoin:                                      # 추종 뒤: 길에서 벗어나 있으니 먼저 지금 노드 위로
            r.path = [r.node] + r.path
        if self.mapf is None:
            self._advance(r)                            # MAPF 면 다음 tick 에 계획을 세운 뒤 보낸다

    # ---------- AI 에 묻기 ----------
    def _ask_ai(self, r):
        t, now = r.task, self.clock()
        if self.ai is None:                             # AI 없이 켬 (AI_URL=): 순찰 점검은 서 있는 시간만 채우고 다음으로 (12-12: 없으면 첫 포인트에서 영원히 멈춤)
            if t is not None and r.state == "INSPECTING" and now - r.since >= INSPECT_DWELL:
                self._inspected(r)
            return
        want = (t.id, t.points[t.current]) if t is not None and t.type == "patrol" and r.state in ("INSPECTING", "TO_POINT") else None
        if want != r.ai_stream:                         # AN: 포인트가 바뀔 때만 알려 주면 ai_client 가 새 사진마다 보낸다
            r.ai_stream, r.ai_loc = want, want[1] if want else None
            if want:
                self.ai.stream(r.id, want[1], t.id, self.places.get(want[1], {}).get("area"))
            else:
                self.ai.stream(r.id, None)
        if t is None or not self._online(r):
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
        period = {"REGISTERING": AI_S, "FOLLOWING": AI_S, "FOLLOW_WAIT": AI_S}.get(r.state)
        if period is None or now - r.ai_at < (period if r.ai_no is None else AI_WAIT) - 1e-6:
            return
        if r.ai_no is not None and r.state in ("FOLLOWING", "FOLLOW_WAIT"):
            r.misses += 1                               # 답이 안 온 것도 못 본 것으로 친다
        self._cmd += 1
        r.ai_no, r.ai_at = self._cmd, now
        if r.state == "REGISTERING":
            self.ai.register(r.id, r.ai_no, t.id)
        else:
            self.ai.track(r.id, r.ai_no, t.person_id)

    def _inspected(self, r):
        t = r.task
        self._log("점검 완료", r, t, t.current + 1, t.points[t.current])
        if t.current + 1 < len(t.points):
            t.current += 1
            self._go(r, t.points[t.current], "TO_POINT")
        else:
            self._log("순찰 완료", r, t, detail={"anomalies": len(t.found), "counts": t.counts})
            self._complete(r, "순찰 완료", {})

    def _track_place(self, r):
        """추종 중에는 로봇이 길을 벗어나 사람을 따라간다 → 가장 가까운 빈 노드를 '지금 노드'로 잡아 둔다."""
        if r.state not in ("FOLLOWING", "FOLLOW_WAIT") or not self._ready(r):
            return
        if self.g.is_free(r.node):                      # 비전 구역에서 따라다니는 중: 자리(노드)를 잡지 않음 → 지나가는 로봇은 관제가 이 로봇을 비켜 세움
            self.tm.release_all(r.id, None)
        self._snap(r)

    def _snap(self, r):
        """로봇 위치에서 가장 가까운 빈 길 노드(칸 · 충전소 제외)를 '지금 노드'로 잡는다."""
        h = self.g.nodes[r.charger]
        slot = self._real_slot(r, None)
        if math.hypot(r.x - h.x, r.y - h.y) <= HOME_R:  # 집 충전소 안이면 충전소 노드 → 나갈 때 DOCK_OUT 부터 (12-11: C1 안의 mate5 를 CA1 로 잡아 바로 N1 로 보냄)
            n = h
        elif slot:                                      # 선반 칸 안이면 그 칸 → 나갈 때 DOCK_OUT 부터
            n = self.g.nodes[slot]
        else:
            free = [n for n in self.g.nodes.values() if n.kind not in ("dock", "charger") and self.tm.node_holder.get(n.id) in (None, r.id)]
            n = min(free, key=lambda n: math.hypot(n.x - r.x, n.y - r.y))
        if n.id != r.node:
            self.tm.arrive(r.id, r.node, n.id)
            r.node, r.path = n.id, [n.id]
            self.tm.place(r.id, n.id)

    # ---------- 비전 구역: 추종 로봇 비켜 세우기 (12-10) ----------
    def _ahead(self, r):
        """가는 로봇의 지금 자리 → 남은 노드들 (비전 구역 안 부분만) 꺾은선"""
        pts = [(r.x, r.y)]
        for n in r.path[1:]:
            if not self.g.is_free(n):
                break
            pts.append((self.g.nodes[n].x, self.g.nodes[n].y))
        return pts

    @staticmethod
    def _dist_line(p, pts):
        best = math.inf
        for (ax, ay), (bx, by) in zip(pts, pts[1:]):
            dx, dy = bx - ax, by - ay
            L = dx * dx + dy * dy
            t = 0.0 if L == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L))
            best = min(best, math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy))
        return best

    def _give_way_follow(self):
        """재배지(비전 구역) 안 추종 로봇 앞으로 운반 · 순찰 로봇이 지나가야 하면 추종 로봇을 줄 한쪽으로 비켜 세운다 (MF PAUSE, 이유 YIELD).
        지나간 뒤 다시 따라가게 한다 (MF START, 이유 YIELD). 비켜 지나가는 주행은 로봇이 비전으로 한다."""
        for f in self.robots.values():
            if f.state not in ("FOLLOWING", "FOLLOW_WAIT") or not f.task or not self._ready(f) or not self.g.is_free(f.node):
                continue
            t = f.task
            if t.wait_reason == "yield":
                m = self.robots.get(f.yield_for)
                gone = m is None or m.goal is None or not self._ready(m)
                if not gone:                            # 지나감 = 멀어졌고, 남은 길(비전 구역 안)에 추종 로봇이 없음
                    ahead = self._ahead(m)
                    gone = math.hypot(m.x - f.x, m.y - f.y) > PASSED_R and (len(ahead) < 2 or self._dist_line((f.x, f.y), ahead) > LANE_R)
                if gone:
                    f.yield_for = None
                    self._log("추종 재개 (비켜 섬 끝)", f, t)
                    self._follow_go(f, "YIELD", 0.0, 0.0)
                continue
            if t.wait_reason is not None:               # 작업자 멈춤 · 놓침 중이면 그대로 (이미 서 있음)
                continue
            for m in self.robots.values():
                if m is f or m.state not in GOING or m.goal is None or not self._ready(m) or not self.g.is_free(m.node) and not (m.segment and self.g.is_free(m.segment[0])):
                    continue
                if math.hypot(m.x - f.x, m.y - f.y) > YIELD_R:
                    continue
                ahead = self._ahead(m)
                if len(ahead) >= 2 and self._dist_line((f.x, f.y), ahead) <= LANE_R:
                    f.yield_for = m.id
                    self._trace("YIELD", robot=f.id, for_robot=m.id)
                    self._log("추종 로봇 비켜 섬", f, t, detail={"for_robot": m.id})
                    self._follow_wait(f, "yield", "YIELD", f"로봇 {m.id}번 지나감 · 비켜 섬")
                    break

    def _check_pass(self, r):
        """보낸 구간의 노드를 지났나. 목적지와 칸 앞 노드는 로봇이 다 왔다고 할 때(nav_result)만 지난 것으로 본다."""
        while r.segment and self._ready(r):
            n = self.g.nodes[r.segment[0]]
            if math.hypot(r.x - n.x, r.y - n.y) > PASS_R:
                return
            if len(r.segment) == 1 and (n.id == r.goal or len(r.path) < 3 or self.g.is_dock_edge(r.path[1], r.path[2])):
                return
            self._pass(r)

    def _pass(self, r, by="pose"):
        prev, r.node = r.node, r.segment.pop(0)
        r.path = r.path[1:]
        r.leaving.append((prev, r.node))
        self._trace("PASS", robot=r.id, node=r.node, by=by)
        if self.plan and r.id in self.plan_idx and r.id not in self.plan.fixed:
            i, seq = self.plan_idx[r.id], self.plan.seq[r.id]
            if i + 1 < len(seq) and seq[i + 1] == r.node:
                self.plan_idx[r.id] = i + 1
            else:                                       # 계획에서 벗어남 → 다시 계획
                self.plan_dirty = True

    def _release(self, r, all_=False):
        """지나온 노드를 놓는다. 0.10 m 앞에서 '지남'이 되므로, 몸이 실제로 앞 노드에서 떨어진 뒤에 놓는다."""
        if r.scan_reason is not None:
            return
        while r.leaving:
            prev, node = r.leaving[0]
            p = self.g.nodes[prev]
            if not all_ and not (self._ready(r) and math.hypot(r.x - p.x, r.y - p.y) >= min(self.g.dist(prev, node) - 0.02, LEAVE_R)):
                return
            r.leaving.pop(0)
            self.tm.arrive(r.id, prev, node)
            # 앞 노드를 놓은 뒤 갈 길을 다시 잡는다
            way = [node] + [n for _, n in r.leaving] + r.segment
            if prev in way and (not self.g.is_free(prev) or prev == way[-1]):   # 다시 지나갈 노드 · (비전 구역) 다시 가서 설 노드는 계속 잡음
                self.tm.node_holder[prev] = r.id
            zones = {self.g.nodes[n].zone for n in way} | {self.g.zone_of_edge(a, b) for a, b in zip(way, way[1:])}
            for z in zones - {None}:
                self.tm.zone_holder.setdefault(z, set()).add(r.id)

    def _advance(self, r):
        """다음에 할 일이 있으면 시킨다."""
        if r.state not in ("TO_STOP", "TO_POINT", "TO_CALL", "DOCKING", "TO_CHARGER") or not self._ready(r):
            return
        if r.stuck or (self.scan_guard_enabled and r.cmd is not None):
            return                                      # 멈춤: 관리자가 '취소·복귀' 할 때까지
        if r.retry_at is not None:                      # 실패한 명령을 다시
            if self.clock() >= r.retry_at:
                r.retry_at = None
                self._send_dock(r) if r.docking else self._send_nav(r)
            return
        if LINK_CMD and r.cmd is not None:
            if not r.acked:
                if self.clock() - r.cmd_at > ACK_S:
                    self._trace("NO_ACK", robot=r.id, no=r.cmd, sec=ACK_S)
                    r.cmd = None
                    self._fail(r, "명령 응답 없음", f"{ACK_S:.0f}초 동안 로봇 답 없음 (임무 노드 · 도메인 확인)")
                return
            # 도킹이 끼면(지금 도킹 중 · 다음 명령에 칸) 앞 명령이 끝날 때(ARRIVED · DONE · FAILED)까지 기다린다
            # (12-11 14:37: 이동 중에 DOCK_IN 을 보내 Nav2 ABORTED). 이동 → 이동은 앞 구간을 지나면(위치) 바로 이어서 → 노드마다 서지 않고 부드럽게
            # 12-15: 다음 '명령'에 칸이 들어갈 때만 기다림 (전에는 5 노드 앞까지 봐서 창고 안에서는 노드 2개마다 섰다 감)
            nxt = r.path[:LOOKAHEAD + (3 if SLOW_NEAR_DOCK else 2)]
            if r.docking or any(self.g.is_dock_edge(a, b) for a, b in zip(nxt, nxt[1:])):
                return
            if r.node in STOP_AT:
                return                                  # 좁은 모퉁이: 다 와서 설 때(ARRIVED)까지 다음 명령 안 보냄
        if r.segment or r.docking:
            return                                      # 가는 중
        if r.node == r.goal and len(r.path) < 2:
            if r.cmd is None:
                self._arrived(r)
            return
        if len(r.path) < 2:                             # 비켜 선 뒤: 원래 목적지로 다시 계획
            r.path = self._astar(r, r.node)
        seg, wait = [], None
        paths = {o.id: o.path for o in self.robots.values()}
        ahead = LOOKAHEAD
        if LINK_CMD and len(r.path) > LOOKAHEAD + 1 and self.g.nodes[r.path[LOOKAHEAD + 1]].kind == "dock":
            ahead += 1                                  # (cmd) 창 바로 뒤가 칸: [앞 노드, 접근 노드, 칸] 을 DOCK_IN 하나로 → 접근 노드(CA · W · E)에서 따로 서지 않음 (로봇 파트 12-11)
        for k in range(min(ahead, len(r.path) - 1)):
            a, b = r.path[k], r.path[k + 1]
            dock = self.g.is_dock_edge(a, b)
            if dock and seg and not (LINK_CMD and self.g.nodes[b].kind == "dock"):
                break                                   # 칸 한 칸은 따로 (cmd: 칸에 들어가는 것은 접근 노드와 같이 보냄)
            wait = self._order(r, k, a, b) if self._planned(r) else self._queued(r, b)
            wait = wait or self._aisle_wait(r, a, b, r.path[k + 2] if k + 2 < len(r.path) else None)
            wait = wait or self.tm.request(r.id, a, b, paths, r.path[k + 2] if k + 2 < len(r.path) else None)
            if wait:
                break                                   # 예약 안 됨 → 다음 tick 에 다시
            seg.append(b)
            if dock:
                break
            if b in STOP_AT and k + 2 < len(r.path):
                break                                   # 좁은 모퉁이: 이번 명령은 여기서 선다
        # 032: 회전 못 하는 곳(창고 · 재배지)의 모퉁이에는 세우지 않는다 — 선 자리에서는 못 돎.
        # 다음 노드까지 예약되면 이어 붙여 지나가며 꺾고, 안 되면 모퉁이 앞에서 기다린다.
        while r.id in NO_ROTATE and seg and not wait and len(r.path) > len(seg) + 1 and self._stop_corner(r.path[len(seg) - 1], seg[-1], r.path[len(seg) + 1]):
            k = len(seg)
            a, b = r.path[k], r.path[k + 1]
            w2 = self._order(r, k, a, b) if self._planned(r) else self._queued(r, b)
            w2 = w2 or self._aisle_wait(r, a, b, r.path[k + 2] if k + 2 < len(r.path) else None)
            w2 = w2 or self.tm.request(r.id, a, b, paths, r.path[k + 2] if k + 2 < len(r.path) else None)
            if w2 or self.g.is_dock_edge(a, b):
                wait = wait or w2
                break
            seg.append(b)
        while r.id in NO_ROTATE and seg and len(r.path) > len(seg) + 1 and self._stop_corner(r.path[len(seg) - 1], seg[-1], r.path[len(seg) + 1]):
            self._trace("CORNER_HOLD", robot=r.id, node=seg[-1])
            seg.pop()
        # 비전 구역: 이번에 보내는 마지막 노드에서 로봇이 선다. 거기 다른 로봇이 서 있거나(일 · 기다림) 설 예정이면 그 앞까지만 (12-10)
        while seg and self.g.is_free(seg[-1]) and self.tm.node_holder.get(seg[-1]) not in (None, r.id):
            wait = Waiting(r.id, seg[-1], self.tm.node_holder[seg[-1]])
            seg.pop()
        if seg and self.g.is_free(seg[-1]):
            self.tm.node_holder[seg[-1]] = r.id         # 거기서 일단 선다 = 잡음 (지나가는 로봇은 되고, 서려는 로봇은 안 됨)
        if not seg:
            if self.g.is_free(r.node) and self.tm.node_holder.get(r.node) is None:
                self.tm.node_holder[r.node] = r.id      # 비전 구역에서 서서 기다리는 자리 = 잡음 (다른 로봇이 여기로 와서 서지 않게)
            if r.wait is None:
                self._trace("WAIT", robot=r.id, want=wait.want, blocker=wait.blocker, order=getattr(wait, "order", False))
            r.wait, r.wait_since = wait, self.clock() if r.wait is None else r.wait_since
            return
        r.wait = r.wait_since = None
        if len(seg) > 1 and self.g.is_dock_edge(seg[-2], seg[-1]):     # (cmd) 접근 노드 + 칸: [SA_M, S10] → DOCK_IN 하나
            r.segment, r.docking = seg[:-1], ("IN", seg[-1])
            if r.state != "TO_CHARGER":
                self._set(r, "DOCKING")
            self._send_dock(r)
        elif self.g.is_dock_edge(r.node, seg[0]):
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
        rs = [r for r in self.robots.values() if self._ready(r)
              and not (r.state in ("FOLLOWING", "FOLLOW_WAIT", "REGISTERING") and self.g.is_free(r.node))]   # 재배지 안 추종 = 계획 밖 (비켜 서기로)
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
            if r.docking and r.docking[0] == "IN":      # 이미 보낸 것: (접근 노드 +) 칸
                pre = list(r.segment) + [r.docking[1]]
            else:
                pre = list(r.segment) or ([r.path[1]] if r.docking and len(r.path) > 1 else [])
            agents.append(Agent(r.id, r.node, r.goal, pre, ban=frozenset(self._bans(r)), w=PRIO_W[self._prio(r)[0]],
                                yaw=r.yaw if r.localized else None, no_rotate=r.id in NO_ROTATE))   # 032: 보는 방향 (꺾임 제한)
        agents += [Agent(r.id, r.node, r.node, fixed=True) for r in still]
        if all(a.fixed for a in agents):                # 가는 로봇이 모두 예약 방식 (목적지에 다른 로봇)
            self.plan, self.plan_idx = None, {}
            return
        paths, info = self.mapf.solve(agents)
        if paths is None:
            self.plan, self.plan_idx = None, {}
            self._trace("MAPF", ok=False, solo=solo, cbs=self.mapf.last_trace, **info)
            return
        self.plan = Plan(self.g, paths, {a.rid for a in agents if a.fixed})
        self.plan_idx = {rid: 0 for rid in paths}
        for a in agents:
            if not a.fixed:
                r = self.robots[a.rid]
                r.path, r.wait, r.wait_since = list(self.plan.seq[a.rid]), None, None
                self.tm.retreating.pop(a.rid, None)
                self.tm.yield_to.pop(a.rid, None)
        self._trace("MAPF", ok=True, solo=solo, plan={rid: s for rid, s in self.plan.seq.items() if rid not in self.plan.fixed},
                    cbs=self.mapf.last_trace, **info)
        if self.mapf.last_trace and hasattr(self.driver, "show_mapf"):
            self.driver.show_mapf(self.mapf.last_trace)       # RViz: A* 경로 · 충돌 · 최종 경로 · 통과 순서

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
        if ORDER_SKIP_PARKED and self._order_skip(r, i, o):
            return None
        w = Waiting(r.id, b, o)
        w.order = True
        return w

    PARKED = ("LOAD_WAIT", "INSPECTING", "CHARGING")

    def _order_skip(self, r, i, oid) -> bool:
        """041: 순서 대기를 건너뛰어도 되나. 상대(o)가 칸 · 충전소에서 일하는 중(명령 없음, 움직이지 않음)이면 언제 나올지 모름
        → 그동안 계속 기다리지 않는다. 단, 내 남은 길(목적지까지)이 o 가 나올 길(지금 구역을 벗어날 때까지 + 가까운 노드)에 닿으면 기다림
        (거기서 서로 막을 수 있음). 지나가는 동안의 충돌은 노드 예약 · 가까운 노드 규칙이 그대로 막는다."""
        o = self.robots.get(oid)
        if o is None or o.state not in self.PARKED or o.cmd is not None or o.segment or o.docking is not None or o.wait is not None:
            return False
        if oid not in self.plan_idx or oid not in self.plan.seq:
            return False
        rest = self.plan.seq[oid][self.plan_idx[oid]:]
        here = self.g.area.get(o.node) if o.node in self.g.area else None
        exit_path = [o.node]
        for n in rest[1:]:
            exit_path.append(n)
            if (here is None and len(exit_path) >= 3) or (here is not None and self.g.area.get(n) != here):
                break                                   # 구역(창고 등) 밖으로 나온 첫 노드까지
        exit_path += [d for d in self.g.adj[o.node] if self.g.nodes[d].kind != "dock"]   # 칸 앞 접근 노드 (그림자)
        block = set(exit_path) | {d for n in exit_path for d in self.g.near.get(n, ())}
        mine = self.plan.seq[r.id][i:]
        if block & set(mine):
            return False
        if not getattr(r, "_order_skip_logged", None) == (oid, i):
            r._order_skip_logged = (oid, i)
            self._trace("ORDER_SKIP", robot=r.id, want=self.plan.seq[r.id][i], blocker=oid, blocker_state=o.state,
                        blocker_exit=exit_path)
        return True

    def _queued(self, r, node):
        """같은 노드를 기다리는 로봇이 있으면 우선순위(작업 종류 → 먼저 온 작업)가 높은 로봇이 먼저, 같으면 먼저 기다린 로봇이 먼저
        (나 때문에 기다리거나 양보 중인 로봇은 빼고). 이미 잡힌 노드는 tm.request 가 막음 (뺏지 않음)."""
        mine = self._prio(r)
        for o in self.robots.values():
            if o is not r and o.wait and o.wait.want == node and o.wait.blocker != r.id and self._ready(o) \
                    and o.id not in self.tm.yield_to \
                    and (self._prio(o)[:2] < mine[:2] or self._prio(o)[:2] == mine[:2] and (r.wait is None or o.wait_since < r.wait_since)):
                return Waiting(r.id, node, o.id)
        return None

    def _prio(self, r):
        """우선순위 키 (작을수록 먼저): (작업 종류, 작업 번호, 로봇 번호). 할당 · 예약 순서 · CBS 무게 · 같은 노드 기다림 · 교착 모두 이것"""
        if r.task:
            return (PRIO_RANK.get(r.task.type, 2), r.task.id, r.id)
        return (3, 10 ** 9, r.id)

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
                alt = self._astar(r, r.node, blocked={r.wait.want})
                turn_ok = (r.id not in NO_ROTATE or not r.localized or len(alt) < 2
                           or self.g.start_turn_ok(alt[0], alt[1], r.yaw))   # 041: 선 자리에서 못 꺾는 우회는 안 함 (12-16 MB → M1)
                if len(alt) > 1 and alt != r.path and r.wait.want not in alt and turn_ok:
                    self._reroute(r, alt)
                else:
                    r.wait_since = self.clock()

    @staticmethod
    def _reroute(r, path):
        r.path, r.wait, r.wait_since = path, None, None   # (MAPF 면 _unblock 이 이미 계획을 껐다)

    def _send_nav(self, r):
        if not r.segment:                               # (다시 보내기 전에 다 지남) 빈 명령은 안 보낸다
            return
        self._cmd += 1
        r.cmd, r.cmd_at, r.acked = self._cmd, self.clock(), False
        pose = dict(zip(r.path, self.g.poses(r.path)))
        poses = self._shift([(n, *pose[n]) for n in r.segment], r)
        end = r.segment[-1]
        i = r.path.index(end) if end in r.path else 0
        if end in STOP_AT and i > 0:                    # 좁은 모퉁이에 설 때는 들어오던 방향 그대로 (거기서 돌면 꼬리가 벽 · 모서리에 닿음)
            n, x, y, _ = poses[-1]
            pa = self.g.nodes[r.path[i - 1]]
            poses[-1] = (n, x, y, math.atan2(y - pa.y, x - pa.x))
        # FollowPath는 전송 노드로 경로를 직접 만든다. 모퉁이 노드를 빼면 그래프에 없는 대각선이 생긴다.
        if not DIRECT_FOLLOW and self.g.fit is not None and len(poses) > 1 and os.environ.get("FM_SKIP_CORNER", "1") != "0":
            # 지나가는 모퉁이에서 다음 노드 쪽을 보면 꼬리(바구니)가 벽에 닿는 노드는 로봇에 안 보냄 → Nav2 가 그 앞에서부터 둥글게 꺾음
            # (12-14 실물 mate2: C2 → CA2 → N3(동쪽 벽 10 cm) 에서 서쪽으로 못 돌아 N3 를 남쪽 보고 지난 뒤 R4 까지 앞뒤로 와리가리)
            # 관제 그래프 · 예약은 그대로. 로봇이 뒤 노드를 지났다고 하면 node_passed 가 이 노드도 같이 지난 것으로 함
            keep = []
            for k, (n, x, y, yaw) in enumerate(poses):
                j = r.path.index(n) if n in r.path else -1
                if k + 1 < len(poses) and 0 <= j and j + 1 < len(r.path) and n not in STOP_AT:
                    q = self.g.nodes[r.path[j + 1]]
                    if not self.g.fit.fits(x, y, math.atan2(q.y - y, q.x - x)):
                        self._trace("SKIP_CORNER", robot=r.id, node=n)
                        continue
                keep.append((n, x, y, yaw))
            poses = keep
        self._trace("MN", robot=r.id, no=r.cmd, poses=[[n, round(x, 3), round(y, 3), round(yaw, 3)] for n, x, y, yaw in poses])
        nd = self.g.nodes[r.node]
        self.driver.navigate(r.id, r.cmd, poses, prev=(r.node, nd.x, nd.y))

    def _send_dock(self, r):
        self._cmd += 1
        r.cmd, r.cmd_at, r.acked = self._cmd, self.clock(), False
        # 보낼 노드: IN = (아직 안 지난 접근 노드들 +) 칸, OUT = 칸 앞 길 노드
        way = r.segment + [r.docking[1]] if r.docking[0] == "IN" else [r.path[1]]
        if r.docking[0] == "IN" and not r.segment and self.g.nodes[r.node].kind != "dock":
            # 이미 접근 노드에 있음 (도킹 재시도 등): 칸만 보내지 않고 접근 노드도 같이 [E2, 4-2]
            # (12-14 시뮬: 로봇 move_core._plan 이 칸만 받으면 'stage' UnboundLocalError 로 move_node 가 죽음 → 이후 명령 무응답)
            way = [r.node] + way
            pose = self.g.poses(way)
            if r.yaw is not None:                       # 지금 방향 그대로 (12-14 t3: 접근 노드에서 다음 노드 쪽으로 돌다가 바구니가 옆 칸 로봇을 침)
                pose[0] = (pose[0][0], pose[0][1], r.yaw)
        elif r.docking[0] == "OUT":
            # 나와서 설 노드의 방향 = 그다음 갈 노드 쪽 (12-14 실물 mate1: 1-1 에서 나와 남쪽을 보고 서서, 북쪽 G1 으로 못 돌아 Nav2 ABORTED 반복)
            # 로봇이 이 yaw 를 도킹 노드에 '<칸>@out:<각도>' 로 넘겨야 효과 있음 (로봇 파트 확인 필요)
            pose = self.g.poses([r.node] + way + r.path[2:3])[1:2]
        else:
            pose = self.g.poses([r.node] + way)[1:]
        self._trace("MK", robot=r.id, no=r.cmd, direction=r.docking[0], slot=r.docking[1], via=list(r.segment))
        near = set(self.g.adj[r.docking[1]])            # 칸 바로 앞(접근 노드)은 도킹 시작 자리라 그대로
        self.driver.dock(r.id, r.cmd, *r.docking, self._shift([(n, *p) for n, p in zip(way, pose)], r, skip=near))

    def _stop_corner(self, p, n, m) -> bool:
        """032: n 에 서면 다음(m)으로 가려고 제자리에서 돌아야 하는가 (창고 · 재배지 안, 45° 넘는 꺾임). 칸 출입은 dock.py 가 돌아서 제외."""
        g = self.g
        if (n not in g.area and not CORNER_PASS_ALL) or any(g.nodes[x].kind == "dock" for x in (p, n, m)):
            return False
        came = math.atan2(g.nodes[n].y - g.nodes[p].y, g.nodes[n].x - g.nodes[p].x)
        go = math.atan2(g.nodes[m].y - g.nodes[n].y, g.nodes[m].x - g.nodes[n].x)
        return abs(math.remainder(go - came, math.tau)) > STOP_TURN

    # ---------- 창고 통로 (aisle.py, 12-14) ----------
    def _astar(self, r, start, blocked=None):
        """r.goal 까지 A*. 도킹하러 가는 칸 옆에 로봇이 있으면 그 반대쪽으로 들어오는 길 (없으면 그냥 최단)"""
        bans = self._bans(r)
        nr = r.id in NO_ROTATE                                           # 032: 회전 못 하는 로봇만 꺾임 제한
        yaw = r.yaw if (nr and start == r.node and r.localized) else None   # 지금 보는 방향 → 창고 · 재배지 안 U턴 금지
        p = self.g.astar(start, r.goal, blocked=blocked, ban=bans, yaw=yaw, no_rotate=nr) if bans else []
        p = p or self.g.astar(start, r.goal, blocked=blocked, yaw=yaw, no_rotate=nr)
        if not p and nr:
            p = self.g.astar(start, r.goal, blocked=blocked)
            if p:
                self._trace("HEADING_FALLBACK", robot=r.id, path=p)        # 꺾임 제한으로는 길 없음 → 제한 없이 (로봇이 후진으로 처리)
        return p

    def _bans(self, r):
        if not DOCK_SIDE:                               # FM_DOCK_SIDE=0: 옆 칸에 로봇이 있어도 들어오는 방향을 안 정함 (최단 길)
            return set()
        if not r.goal or r.goal not in self.nbrs:
            return set()
        taken = {n for n, h in self.tm.node_holder.items() if h != r.id}
        return aisle.entry_bans(self.g, r.goal, taken, self.nbrs)

    def _slot_robots(self, r, x0):
        """선반 칸에 서 있는(도킹한) 다른 로봇 자세 — 통로 노드 x0 근처만"""
        return [(o.id, (o.x, o.y, o.yaw or 0.0)) for o in self.robots.values()
                if o is not r and o.x is not None and o.node in self.nbrs and abs(o.x - x0) < 0.35]

    def _is_aisle(self, n):
        return self.g.nodes[n].kind != "dock" and any(d in self.nbrs for d in self.g.adj[n])

    def _shift(self, poses, r, skip=()):
        """비켜 지나가기: 통로 노드 옆 칸에 로봇이 서 있으면 경유점만 반대쪽으로 (그래프 노드는 그대로)"""
        out = []
        for n, x, y, yaw in poses:
            if n not in skip and self._is_aisle(n):
                nx_, _ = aisle.pass_x((x, y), self._slot_robots(r, x), self.g.fit, yaw)
                if nx_ is not None and abs(nx_ - x) > 1e-3:
                    self._trace("AISLE_SHIFT", robot=r.id, node=n, dx=round(nx_ - x, 3))
                    x = nx_
            out.append((n, x, y, yaw))
        return out

    def _aisle_wait(self, r, a, b, nxt):
        """창고 통로에서 b 로 들어가면 안 되면 Waiting.
        - b 를 지나갈 몸 자리가 없음 (양쪽 칸 로봇 사이가 좁음)
        - 도킹할 칸(nxt 또는 b) 옆 칸이 도킹 · 나오는 중이거나, 양쪽 옆 칸이 다 차 있음 (돌 자리 없음)"""
        if self._is_aisle(b) and a not in self.nbrs:     # (칸에서 나오는 건 빼고)
            nd = self.g.nodes[b]
            yaw = math.atan2(nd.y - self.g.nodes[a].y, nd.x - self.g.nodes[a].x)
            x, who = aisle.pass_x((nd.x, nd.y), self._slot_robots(r, nd.x), self.g.fit, yaw)
            if x is None and who is not None:
                return Waiting(r.id, b, who)
        slot = b if b in self.nbrs else (nxt if nxt in self.nbrs and b in self.g.adj.get(nxt, {}) else None)
        if slot is None:
            return None
        hs = [(n, self.tm.node_holder.get(n)) for n in self.nbrs[slot]]
        hs = [(n, h) for n, h in hs if h is not None and h != r.id]
        for n, h in hs:
            if self.robots[h].docking:
                return Waiting(r.id, b, h)
        if SLOT_NEIGHBOR_WAIT and hs and slot not in (a, r.node):
            return Waiting(r.id, b, hs[0][1])           # 041: 옆 칸 로봇이 나갈 자리(접근 노드)와 내 접근 노드가 붙어 있어 서로 막힘
        if len({math.copysign(1, self.g.nodes[n].y - self.g.nodes[slot].y) for n, _ in hs}) > 1:
            return Waiting(r.id, b, hs[0][1])
        return None

    def _arrived(self, r):
        r.goal = None
        if self.g.is_free(r.node):                      # 비전 구역: 지나가는 건 예약 없이, 서서 일하는 자리는 잡아 둠 (같은 자리로 다른 로봇을 안 보냄)
            self.tm.node_holder[r.node] = r.id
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
        r.fails += 1
        if RETRY_MAX and r.fails > RETRY_MAX:           # 다시 보내도 계속 실패 → 멈추고 관리자에게 (FM_RETRY_MAX 줄 때만)
            r.stuck, r.retry_at = True, None
            self._trace("STUCK", robot=r.id, why=what, fails=r.fails, message=message)
            self._event("ALERT", f"로봇 {r.id}번 {what} {RETRY_MAX}번 다시 해도 실패 → 멈춤. 확인 뒤 '취소·복귀'", r.task, r,
                        {"reason": "stuck"} | ({"message": message} if message else {}))
            return
        r.retry_at = self.clock() + RETRY_S
        self._trace("RETRY", robot=r.id, why=what, n=r.fails, max=RETRY_MAX, sec=RETRY_S)
        if not r.failed:
            self._event("ALERT", f"로봇 {r.id}번 {what} 실패", r.task, r, {"reason": "nav_failed"} | ({"message": message} if message else {}))
        r.failed = True

    def _where(self, r):
        """로그용: 로봇이 알린 좌표 · 방향 · 지금 노드까지 · 집 충전소까지 거리"""
        h, n = self.g.nodes[r.charger], self.g.nodes[r.node]
        return {"robot": r.id, "node": r.node, "at": [round(r.x, 3), round(r.y, 3)], "yaw_deg": round(math.degrees(r.yaw or 0.0)),
                "node_cm": round(math.hypot(r.x - n.x, r.y - n.y) * 100), "home": r.charger,
                "home_cm": round(math.hypot(r.x - h.x, r.y - h.y) * 100), "home_r_cm": round(HOME_R * 100)}

    def _real_slot(self, r, want):
        """선반 칸에 들어간 로봇이 실제로 어느 칸에 있나 (로봇 좌표 · 방향으로). 모르면 want 그대로. want=None: 칸 안이면 그 칸, 아니면 None"""
        if r.x is None or r.yaw is None or (want is not None and (want not in self.g.nodes or "charger" in self._uses(want))):
            return want
        px, py = r.x - SLOT_BACK * math.cos(r.yaw), r.y - SLOT_BACK * math.sin(r.yaw)
        d = {n.id: math.hypot(n.x - px, n.y - py) for n in self.g.nodes.values() if n.kind == "dock" and "charger" not in self._uses(n.id)}
        best = min(d, key=d.get)
        if want is None:                                # 어느 칸 안인지만 (없으면 None)
            return best if d[best] <= SLOT_TOL else None
        return best if best != want and d[best] <= SLOT_TOL and d[best] < d[want] - 0.05 else want

    def _wrong_slot(self, r, want, real):
        self._trace("WRONG_SLOT", robot=r.id, want=want, real=real, at=[round(r.x, 3), round(r.y, 3)], yaw_deg=round(math.degrees(r.yaw)))
        self._event("ALERT", f"로봇 {r.id}번이 {want} 대신 {real} 칸에 있음 (로봇 좌표 {r.x:.2f}, {r.y:.2f}) → {real} 로 봄", r.task, r,
                    {"reason": "wrong_slot", "want": want, "real": real})
        self.tm.arrive(r.id, want, real)
        self.tm.place(r.id, real)
        r.node = real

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
