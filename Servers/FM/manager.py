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
# TEST-ROLL (12-15): FM_ROLL=1 이면 보낸 구간에 노드가 1개만 남았을 때(앞 노드를 지나자마자) 다음 노드를 예약해 덧붙여 다시 보낸다
#   → 로봇 목적지가 늘 1 노드 이상 앞이라 구간 끝마다 감속했다 다시 가는 것이 줄어듦. 끄면(기본) 전과 같음: 마지막 노드 10 cm 앞에서 다음 구간
ROLL = os.environ.get("FM_ROLL", "0") == "1"
DOCK_SIDE = os.environ.get("FM_DOCK_SIDE", "1") != "0"   # 통로 규칙 2 (도킹 방향: 옆 칸 로봇 반대쪽에서 들어옴, aisle.entry_bans). 0 = 끔 (12-15 실험)
UTURN_BAN = os.environ.get("FM_UTURN_BAN", "1") != "0"   # (044 시험 패치 12-16) 제자리 U턴이 지도상 안 되는 노드에서 로봇 뒤쪽 간선으로 길을 내지 않음
TURN_OK_DEG = 100.0   # 첫 간선이 로봇 방향과 이보다 크게 다르고 그 노드에서 그만큼 돌 자리가 없으면 금지 (90° 모퉁이는 허용)
SLOW_NEAR_DOCK = os.environ.get("FM_SLOW_NEAR_DOCK", "0") == "1"   # 1 = 예전처럼 칸 5 노드 앞부터 다 서서 다음 명령 (12-15 전)
OFFLINE_S = 3.0       # MB · MP 가 이 시간 넘게 없으면 끊김
RETRY_S = 2.0         # 실패한 구간을 다시 보내기까지
RETRY_MAX = int(os.environ.get("FM_RETRY_MAX", "5"))   # 연속 실패 뒤 다시 보내는 횟수, 넘으면 멈추고 관리자 알림 ('충전소로' 로 풂). 0 = 제한 없음 (12-16: 기본 5, 22번 · 87번 무한 반복 막기)
SLOT_BACK = 0.20      # 칸에 들어간 로봇: ROS 위치(base_link, 칸 밖을 봄)에서 뒤로 이만큼 = 칸 가운데쯤
SLOT_TOL = 0.08       # 그 점이 다른 칸 가운데에서 이 안이면 그 칸에 들어간 것 (칸 간격 14.5 cm)
ACK_S = 5.0           # (cmd) 명령을 보내고 이만큼 로봇 답(ACCEPTED)이 없으면 실패로 보고 다시 보냄 (12-11 mate5: 임무 노드가 꺼져 답 없음)
CYCLE_S = 1.0         # (MAPF) 서로 기다림이 이만큼 이어져야 교착
DETOUR_S = 4.0        # 서 있는 로봇에 막혀 이만큼 기다리면 돌아갈 길을 찾는다
BATTERY_OK = float(os.environ.get("FM_BATTERY_OK", "80"))   # 이 이상이면 충전 → 작업 대기 (실물 시험 때 낮춤: FM_BATTERY_OK=50, 12-15)
REASSIGN = os.environ.get("FM_REASSIGN", "1") == "1"   # 충전소로 돌아가는 중인 로봇도 작업 후보 (배터리 조건은 할당 규칙 그대로) (12-12 사용자)
KEEP_DONE_S = 600.0   # 끝난 작업을 ST 에 남겨 두는 시간
AI_S = 0.2            # AR · AT 주기
# 순찰 중 AN 은 주기 없이 FM 이 받은 로봇 사진을 모두 보낸다 (ai_client.stream)
INSPECT_DWELL = 2.0   # 포인트에 서서 점검하는 시간 (이 안에 AN 답을 받아야 다음으로)
AI_WAIT = 2.0         # AI 답을 이만큼 못 받으면 다시 묻는다
AI_DOWN = 10.0        # 순찰 점검에서 이만큼 답이 없으면 알리고 다음 포인트로
PATROL_FLOW = os.environ.get("FM_PATROL_FLOW", "1") != "0"   # 순찰: 지점에서 서지 않고 이어 감 (12-17). 0 = 예전처럼 지점마다 서서 AI 점검
FLOW_AHEAD = 6        # 이어 갈 때 목적지를 최대 몇 지점 앞까지 당기나
REGISTER_N = 3        # AR 연속 찾음
# 추종 (12-16): FM 은 스스로 놓침을 정하지 않는다. AI 답을 그대로 로봇에 전한다 (0.2초마다)
#   보임 → UPDATE + NONE (θ · 거리) · 안 보임 → UPDATE + LOST (마지막으로 본 θ · 거리)
# 따라가기 · 찾기 · 멈추기는 로봇이 정하고 follow_status 로 알린다 → 화면에는 로봇이 보낸 상태 그대로 (state() 의 follow)
# 작업자가 푸는 대기 (blocked · depth) 만 FM 상태 FOLLOW_WAIT 로 바꾼다 ([다시 따라오기] 버튼)
OPERATOR_WAIT = ("paused", "blocked", "depth")    # 작업자가 [다시 따라오기] 로 푸는 대기
WAIT_TEXT = {"paused": "추종 중단", "blocked": "길이 막혀 멈춤 · 다시 따라오기를 눌러 주세요",
             "depth": "위험 감지로 멈춤 · 다시 따라오기를 눌러 주세요"}
KIND_KO = {"load": "상차", "unload": "하차"}
TARGET_KO = {"crop": "작물", "facility": "시설물"}
ANOMALY_KO = {"disease": "병해", "pest": "해충", "wilting": "시듦", "crack": "벽 균열"}
FOLLOW_STOP_S = float(os.environ.get("FM_FOLLOW_STOP_S", "2"))      # 추종 끝: STOP 뒤 로봇이 WAIT(stopped) 를 알리거나 이만큼 지나면 복귀 이동
FOLLOW_NOLINK_S = float(os.environ.get("FM_FOLLOW_NOLINK_S", "3"))  # START 뒤 이만큼 follow_status 가 안 오면 '추종 연결 없음' 알림 (표시만)
FOLLOW_YIELD = os.environ.get("FM_FOLLOW_YIELD", "1") != "0"   # 0 = 추종 로봇 비켜 세우기 끔 (12-16 추종 단독 시험)
YIELD_R = 0.9        # (비전 구역) 운반 로봇이 추종 로봇에 이만큼 가까워지고, 추종 로봇이 그 길 위(LANE_R 안)에 있으면 추종 로봇을 비켜 세운다
LANE_R = 0.20        # 길에서 이 거리 안에 있으면 '길 위'
PASSED_R = 0.45      # 운반 로봇이 추종 로봇을 지나 이만큼 멀어지면 (두 로봇 길이 반씩 + 여유) (그리고 추종 로봇이 남은 길 위에 없으면) 다시 따라가게 한다
STOP_AT = {n for n in os.environ.get("FM_STOP_AT", "EB").split(",") if n}   # 좁은 모퉁이: 지나가지 않고 여기서 섰다가 꺾는다 (12-11: 로봇이 15 cm 앞에서 '지남' 처리하고 질러가다 EB 옆 블록 모서리에 낌)
# 12-14 실물 mate1: T1 → TM → M1 을 이어서 받고 TM 앞에서 질러 들어가다 가운데 통로(폭 17 cm) 입구에 비스듬히(-41°) 걸려 Nav2 ABORTED 반복 → TM · MB 추가
STOP_AT |= {"TM", "MB"} if "FM_STOP_AT" not in os.environ else set()
LINK_CMD = os.environ.get("FM_LINK", "cmd") == "cmd"   # 로봇이 주행 · 도킹을 함 → 마지막 구간에 접근 노드 + 칸을 한 명령으로 (12-09)
PLANNER = os.environ.get("FM_PLANNER", "mapf")   # mapf = CBS 로 통과 순서까지 (기본) · reserve = 노드 예약만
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
    end_reason: str | None = None           # 끝난 이유: 완료 · 작업자 취소 · 관리자 복귀 · 관제 중단 (DB TaskInfo.end_reason)
    robot_id: int | None = None
    assigned_at: float | None = None
    started_at: float | None = None
    finished_at: float | None = None
    current: int = 0

    def places(self):
        return [s["location_id"] for s in self.stops] or self.points or [self.location_id]

    def json(self):
        d = {k: getattr(self, k) for k in ("id", "type", "status", "user", "user_name", "robot_id", "requested_at", "assigned_at", "started_at", "finished_at", "end_reason")}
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
    fail_why: str | None = None             # 마지막 이동 · 도킹 실패 이유 (로봇 MS FAILED message). 성공 · 복귀하면 None (12-17)
    obstacle: str | None = None             # 로봇이 알린 장애물 정지 (ACCEPTED message 'OBSTACLE <이유>' 의 이유 그대로). RESUME · 구간 끝이면 None
    cmd_at: float = 0.0                     # 지금 명령을 보낸 때
    acked: bool = False                     # 지금 명령에 로봇이 답(ACCEPTED · PASSED)했나
    battery: float | None = None
    localized: bool = False
    x: float | None = None
    y: float | None = None
    yaw: float | None = None
    seen: float | None = None
    ai_no: int | None = None                # 답을 기다리는 AI 요청 번호
    ai_at: float = -1e9                     # 마지막으로 물은 때
    since: float = 0.0                      # 지금 상태가 된 때
    ai_loc: str | None = None               # AN 을 보내는 포인트 (ai_stream 으로 알려 준 값)
    ai_stream: tuple | None = None          # AN: (작업 번호, 포인트) — 바뀔 때만 ai.stream 을 부른다
    answered: bool = False                  # 이 포인트에서 AN 답을 받았나
    ai_down: bool = False
    flow_i: int | None = None               # (순찰 이어 가기) 지금 목적지가 순찰 몇 번째 지점인가
    hits: tuple = (None, 0)                 # AR 연속 찾음 (사람, 횟수)
    online: bool | None = None              # 마지막으로 본 연결 상태 (None = 아직 한 번도 안 옴)
    yield_for: int | None = None            # (추종) 이 로봇이 지나가도록 비켜 서 있음
    last_seen: tuple | None = None          # (추종) 마지막으로 찾았을 때 (θ, 거리) — 못 찾는 동안 UPDATE(LOST) 에 넣음
    follow_state: str | None = None         # (추종) 로봇이 알린 상태 (follow_status: FOLLOW · PURSUE · SEARCH · WAIT)
    fs: dict | None = None                  # (추종) 로봇이 보낸 follow_status 그대로 {state, wait, reason} — 화면 표시
    ai_seen: bool | None = None             # (추종) AI 마지막 답: 추종자 보임 True · 안 보임 False — 화면 표시
    fs_at: float | None = None              # (추종) 마지막 follow_status 받은 때
    start_at: float | None = None           # (추종) 마지막 START 보낸 때 · nolink: 그 뒤 연결 없음 알림을 보냈나
    nolink: bool = False
    resume_at: float | None = None          # (추종) 재개 · 양보 끝 시각: 이 뒤에 받은 사진으로 같은 추종자인지 확인될 때까지


class Manager:
    def __init__(self, g, data: dict, driver, robots: dict[int, str], clock=time.time, ai=None, db=None):
        self.g, self.driver, self.clock, self.ai, self.db = g, driver, clock, ai, db   # db = db.Db (SQLite) 또는 None (메모리만, 시뮬)
        self.routes = {r["id"]: r["points"] for r in data["routes"]}
        self.places = {l["id"]: l for l in data["locations"]}
        # 작업 번호: 마지막 번호를 FM_TASK_FILE 에 남겨 다시 켜도 이어 붙인다 (DB 가 생기기 전까지).
        # 다시 켜면 1 부터 시작해 AI 서버가 같은 task_id 에 딸기 수를 이어 셌다 (12-08)
        self.task_file = os.environ.get("FM_TASK_FILE")
        try:
            self.task_base = int(open(self.task_file).read().strip()) if self.task_file else 0
        except (OSError, ValueError):
            self.task_base = 0
        if db is not None:                              # DB 가 있으면 DB 의 마지막 번호 뒤로
            self.task_base = max(self.task_base, db.last_task_id())
        self._saved: dict = {}                          # DB 에 마지막으로 쓴 작업 · 로봇 모양 (바뀔 때만 다시 씀)
        self._lcd_last = {}
        self.lock = threading.RLock()
        self.tm = TrafficManager(g)
        self.nbrs = aisle.row_neighbors(g)              # 선반 칸 → 같은 줄 옆 칸 (창고 통로 규칙, aisle.py)
        self.robots = {i: Robot(i, n, n, path=[n]) for i, n in robots.items()}
        for r in self.robots.values():
            self.tm.place(r.id, r.node)
        self.tasks: dict[int, Task] = {}
        self._events: deque = deque(maxlen=200)
        self.logs: deque = deque(maxlen=1000)           # RobotLog 최근 것 (DB 없을 때 조회용, DB 가 있으면 DB 에도 씀). 이상 감지는 알림이 아니라 여기에만 남긴다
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
            self._db("add_task", t)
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
            ok = {"pause": t.wait_reason != "paused", "resume": t.wait_reason in OPERATOR_WAIT, "done": True}[b["action"]]
            if t.type != "follow" or t.status != "IN_PROGRESS" or r is None or r.state not in ("FOLLOWING", "FOLLOW_WAIT") or not ok:
                raise FmError(409, "지금은 할 수 없는 동작입니다")
            self._trace("FL", task=t.id, robot=r.id, action=b["action"])
            self._log({"pause": "추종 중단", "resume": "추종 재개", "done": "추종 종료"}[b["action"]], r, t)
            if b["action"] == "pause":
                self._follow_wait(r, "paused", "PAUSED", "추종 중단")
            elif b["action"] == "resume":
                self._follow_resume(r, "RESUMED")
            else:
                self._mf(r, "STOP", "NONE")
                self._complete(r, "추종 완료", {}, go=False)
                self._set(r, "FOLLOW_END")              # 로봇이 멈췄다고 알리면 (없으면 FOLLOW_STOP_S 뒤) 충전소로 (_follow_timers)
            return t.json()

    def cancel(self, tid: int, b: dict) -> dict:
        """TC 작업 취소 (배정 전만)."""
        user, _, role = self._who(b, need_name=False)
        with self.lock:
            t = self._my_task(tid, user, role)
            if t.status != "WAITING":
                raise FmError(409, "로봇이 배정된 작업은 취소할 수 없습니다")
            t.status, t.finished_at, t.end_reason = "CANCELED", self.clock(), "작업자 취소"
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
            if r.state in ("FOLLOWING", "FOLLOW_WAIT", "REGISTERING", "FOLLOW_END"):
                raise FmError(409, "추종 중입니다. 추종을 먼저 끝내세요")
            if not r.stuck and (r.state in ("CHARGING", "TO_CHARGER") or (r.node == r.charger and not r.task)):   # 멈춤(stuck)이면 충전소 가던 길도 다시 계획
                raise FmError(409, "이미 충전소에 있거나 가는 중입니다")
            t = r.task
            if t is not None:
                r.task = None
                # 로봇이 실패로 멈춘 상태(RETRY_MAX 넘게 실패)에서 복귀 = 실패, 그 밖(배터리 · 잘못된 요청 · 현장 사정 · 시험) = 취소 (12-16)
                t.status, t.finished_at, t.wait_reason, t.end_reason = "FAILED" if r.stuck else "CANCELED", self.clock(), None, "관리자 복귀"
                self._show(r, "")
                self._event("DONE", "관리자가 충전소로 복귀시킴 (" + ("이동 실패로 작업 실패" if r.stuck else "작업 중단") + ")", t, r, {})
            # 하던 명령 · 재시도 · 기다림을 버리고 지금 노드에서 다시 계획 (새 move_cmd 가 앞 명령을 덮는다)
            r.docking, r.segment, r.retry_at, r.failed, r.cmd, r.wait, r.wait_since = None, [], None, False, None, None, None
            r.fails, r.stuck = 0, False
            self._release(r, all_=True)
            self._drop_ahead(r)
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

    def _complete(self, r, text, data, rejoin=False, go=True):
        t, r.task = r.task, None
        t.status, t.finished_at, t.wait_reason, t.end_reason = "COMPLETED", self.clock(), None, "완료"
        self._show(r, "")
        self._event("DONE", text, t, r, data)
        if go:
            self._go(r, r.charger, "TO_CHARGER", rejoin)

    def state(self, after: int = 0) -> dict:
        """ST 상태 조회."""
        with self.lock:
            now = self.clock()
            robots = [{"id": r.id, "state": r.state, "node": r.node, "home": r.charger, "x": r.x if r.localized else None, "y": r.y if r.localized else None,
                       "yaw": r.yaw if r.localized else None, "battery": None if r.battery is None else round(r.battery), "charging": r.state == "CHARGING",
                       "online": self._online(r), "task_id": r.task.id if r.task else None,
                       "path": [[self.g.nodes[n].x, self.g.nodes[n].y] for n in r.path[1:]] if r.goal else [],
                       # 화면 표시용: 기다림 · 비켜 섬
                       "wait": {"node": r.wait.want, "by": r.wait.blocker, "order": getattr(r.wait, "order", False)} if r.wait else None,
                       "giving_way": r.id in self.tm.retreating or r.id in self.tm.yield_to,
                       # 추종 중 표시용: 로봇이 보낸 follow_status 그대로 · AI 마지막 답 (보임 · 안 보임)
                       "follow": r.fs if r.task is not None and r.task.type == "follow" else None,
                       "ai_seen": r.ai_seen if r.task is not None and r.task.type == "follow" else None,
                       "fail_why": r.fail_why if (r.failed or r.stuck) else None,   # 실패 이유 (실패 · 멈춤일 때만)
                       "obstacle": r.obstacle,          # 로봇이 알린 장애물 정지 이유 그대로 (없으면 None)
                       "stuck": r.stuck} for r in self.robots.values()]     # 실패가 이어져 멈춤 ([충전소로 복귀] 로 풂)
            tasks = [t.json() for t in self.tasks.values() if t.finished_at is None or now - t.finished_at <= KEEP_DONE_S]
            return {"robots": robots, "tasks": tasks, "queue": [t.id for t in self.tasks.values() if t.status == "WAITING"], "farm": [],
                    "events": [dict(e) for e in self._events if e["seq"] > after], "last_seq": self._seq, "ts": now}

    def log_list(self, robot_id=None, task_id=None, event_type=None, since=None, until=None, before=None, limit=100) -> dict:
        """LQ 로그 조회 (최신순). since · until = 2026-11-29 또는 2026-11-29T14:00 (한국 시간)."""
        for d in (since, until):
            if d is not None and not re.fullmatch(r"\d{4}-\d\d-\d\d(T\d\d:\d\d)?", d):
                raise FmError(400, "날짜 형식은 2026-11-29 또는 2026-11-29T14:00 입니다")
        if self.db is not None:
            out = self.db.logs(robot_id, task_id, event_type, since, until, before, limit)
            return {"logs": out[:limit], "next_before": out[limit - 1]["log_id"] if len(out) > limit else None}
        with self.lock:
            out = [dict(x) for x in reversed(self.logs) if (robot_id is None or x["robot_id"] == robot_id) and (task_id is None or x["task_id"] == task_id)
                   and (event_type is None or x["event_type"] == event_type) and (before is None or x["log_id"] < before)
                   and (since is None or x["logged_at"] >= since) and (until is None or x["logged_at"][:len(until)] <= until)]
        return {"logs": out[:limit], "next_before": out[limit - 1]["log_id"] if len(out) > limit else None}

    def _log(self, event_type, r, t=None, stop_order=None, point=None, detail=None):
        """RobotLog 한 줄 (DB + 최근 1000개는 메모리)."""
        self._log_id += 1
        at = time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(self.clock() + 9 * 3600))
        lid = self._db("add_log", r.id, t.id if t else None, stop_order, point, event_type, at + f".{int(self.clock() * 1000) % 1000:03d}", detail)
        if lid:
            self._log_id = lid
        self.logs.append({"log_id": self._log_id, "logged_at": at, "robot_id": r.id, "task_id": t.id if t else None,
                          "stop_order": stop_order, "point_code": point, "event_type": event_type, "detail": detail})

    def _db(self, fn, *a):
        """DB 에 쓰기. 잘못돼도 관제는 계속 (화면에 한 줄)"""
        if self.db is None:
            return None
        try:
            return getattr(self.db, fn)(*a)
        except Exception as e:
            print(f"DB {fn} 실패: {e}", flush=True)
            return None

    def _persist(self):
        """작업 · 로봇이 바뀌었으면 DB 에 (0.1초마다 비교, 바뀐 것만)"""
        if self.db is None:
            return
        for t in self.tasks.values():
            sig = (t.status, t.end_reason, t.robot_id, t.assigned_at, t.started_at, t.finished_at, t.person_id, len(t.found), str(t.counts))
            if self._saved.get(("t", t.id)) != sig:
                self._saved[("t", t.id)] = sig
                self._db("save_task", t)
        for r in self.robots.values():
            if self._saved.get(("r", r.id)) != r.state:                 # 상태가 바뀔 때만 (배터리 · 위치는 저장 안 함)
                self._saved[("r", r.id)] = r.state
                self._db("save_robot", r.id, r.state)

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
                self._log("비상 정지" if event == "ESTOP_ON" else "비상 정지 풀림", r, r.task, point=r.node)
                self._event("ALERT", f"로봇 {rid}번 " + ("비상 정지" if event == "ESTOP_ON" else "비상 정지 풀림"), r.task, r, {"reason": "estop"})

    def robot_heard(self, rid: int, kind: str, data: dict) -> None:
        """로봇이 보낸 MB · MP 를 처음 받았을 때 한 번 기록 (연결 확인용)."""
        with self.lock:
            self._trace("HEARD", robot=rid, kind=kind, data=data)

    def robot_sent(self, rid: int, kind: str, data: dict) -> None:
        with self.lock:
            self._trace(kind, robot=rid, **data)

    def nav_accepted(self, rid: int, no: int, message: str = "") -> None:
        self._accepted(rid, no, message)

    def dock_accepted(self, rid: int, no: int, message: str = "") -> None:
        self._accepted(rid, no, message)

    def _accepted(self, rid, no, message=""):
        with self.lock:
            r = self._mine(rid, no)
            if r:
                r.acked = True
                msg = (message or "").strip()
                if msg.startswith("OBSTACLE"):          # 로봇이 라이다로 장애물을 보고 섬 (FollowPath 로봇, README_followpath 2절)
                    why = msg[len("OBSTACLE"):].strip() or "장애물"
                    if r.obstacle is None:
                        self._log("장애물 정지 (로봇)", r, r.task, point=r.node, detail={"reason": why})
                    r.obstacle = why
                elif msg == "RESUME":
                    self._obstacle_clear(r, "RESUME")
            if r and r.task and r.task.status == "ASSIGNED":
                r.task.status, r.task.started_at = "IN_PROGRESS", self.clock()


    def _obstacle_clear(self, r, why):
        if r.obstacle is not None:
            r.obstacle = None
            self._log("장애물 정지 풀림 (로봇)", r, r.task, point=r.node, detail={"by": why})

    def nav_result(self, rid: int, no: int, ok: bool, trust: bool = False, message: str = "") -> None:
        """trust = 로봇이 '마지막 노드에 섰다'(MS ARRIVED)고 한 것 → 위치(MP)가 늦게 와도 도착으로 본다. message = 로봇이 보낸 실패 이유"""
        with self.lock:
            r = self._mine(rid, no)
            if r is None or r.docking:
                return                                  # 옛 명령의 결과
            self._obstacle_clear(r, "ARRIVED" if ok else "FAILED")   # 구간이 끝나면 RESUME 없이 결과가 대신함
            r.cmd = None
            self._trace("MN_OK" if ok else "MN_FAIL", robot=r.id, no=no, at=[round(r.x, 3), round(r.y, 3)] if r.x is not None else None, **({"message": message} if message else {}))
            if ok and not trust and r.segment and not self._near(r, r.segment[-1], ARRIVE_R):
                r.retry_at = self.clock() + 0.5         # 남은 구간을 다시 보낸다
                return
            if ok:
                r.failed, r.fails, r.fail_why = False, 0, None
                while r.segment:
                    self._pass(r, "robot" if trust else "pose")
                self._release(r, all_=True)
                self._advance(r)
            elif r.segment:
                self._fail(r, "주행", (message or "").strip())

    def node_passed(self, rid: int, no: int, node: str) -> None:
        """MS PASSED: 로봇이 노드를 지났다고 알림 (FM_LINK=cmd). 위치(MP)로 보는 _check_pass 보다 먼저 오면 이것으로 지난다."""
        with self.lock:
            r = self._mine(rid, no)
            if r is not None:
                r.acked = True
                self._obstacle_clear(r, "PASSED")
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
            self._obstacle_clear(r, "DONE" if ok else "FAILED")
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
            self._release(r, all_=True)
            self._advance(r)

    # ================= AI 에서 온 것 =================
    def register_result(self, rid: int, no: int, res) -> None:
        with self.lock:
            r = self._asked(rid, no)
            if r is None or r.state != "REGISTERING":
                return
            seen, theta, dist = self._seen_person(res)
            pid = res.get("person_id") if seen == "found" else None
            if not isinstance(pid, str) or not pid:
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
            if r is None or r.state not in ("FOLLOWING", "FOLLOW_WAIT") or r.task.wait_reason in OPERATOR_WAIT + ("yield",):
                return
            seen, theta, dist = self._seen_person(res, r.task.person_id)
            if seen == "bad":                           # 모양이 틀린 답 · 거리 0 이하: 못 찾음으로 꾸며 보내지 않음 (로봇은 0.6초 뒤 섬)
                self._trace("AI_BAD", robot=r.id, res=str(res)[:120])
                return
            confirm = r.task.wait_reason == "confirm"
            r.ai_seen = seen == "found"
            if seen == "missing":                       # AI 는 답했고 안 보임 → 그대로 전함. 찾기 · 멈추기는 로봇이 정함
                th, d = r.last_seen or (0.0, 0.0)
                self._mf(r, "UPDATE", "LOST", th, d)
                return
            r.last_seen = (theta, dist)
            self._mf(r, "UPDATE", "NONE", theta, dist)
            if confirm:                                 # 재개 뒤 새 사진에서 같은 추종자 확인 → UPDATE(NONE) 보냄. 로봇이 FOLLOW 를 알리면 '추종 중'
                r.resume_at = None
                if r.follow_state is None:              # 상태 보고를 안 하는 로봇: 기다리지 않음
                    self._follow_confirmed(r)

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
    def _seen_person(res, pid=None):
        """AI 답 → ("found" · "missing" · "bad", θ, 거리). found = 찾았고 θ 유한 · 거리 > 0 · (pid 를 주면) 같은 추종자.
        missing = AI 가 found false 라고 함 · 다른 사람 ID. bad = 모양이 틀림 · 숫자가 아님 · 거리 0 이하 (못 찾음으로 치지 않음)"""
        if not isinstance(res, dict) or not isinstance(res.get("found"), bool):
            return "bad", 0.0, 0.0
        if res["found"] is False:
            return "missing", 0.0, 0.0
        v = res.get("theta_deg"), res.get("distance_m")
        if not all(isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x) for x in v) or v[1] <= 0:
            return "bad", 0.0, 0.0
        other = res.get("person_id")
        if pid and isinstance(other, str) and other and other != pid:
            return "missing", 0.0, 0.0                  # 다른 사람: 기존 ID 를 붙여 보내지 않음
        return "found", float(v[0]), float(v[1])

    def _mf(self, r, action, reason, theta=0.0, dist=0.0):
        if action != "UPDATE":
            self._trace("MF", robot=r.id, action=action, reason=reason, person=r.task.person_id)
        self.driver.follow(r.id, action, reason, r.task.person_id, theta, dist)

    def _follow_mark(self, r, why):
        """로봇이 스스로 선 대기 (follow_status) → 상태만 바꿈. 로봇은 이미 섰으므로 PAUSE 를 되보내지 않음"""
        r.task.wait_reason, r.resume_at = why, None
        self._set(r, "FOLLOW_WAIT")
        self._event("STATUS", WAIT_TEXT.get(why, why), r.task, r, {"wait_reason": why})

    def _follow_resume(self, r, reason):
        """[다시 따라오기] (RESUMED) · 양보 끝 (YIELD): START 를 보내고 '추종자 확인 중'.
        이 뒤에 받은 사진으로 같은 추종자가 확인되면 UPDATE(NONE), 로봇이 FOLLOW 를 알리면 '추종 중'. 처리 중이던 예전 AI 답은 버림"""
        r.task.wait_reason = "confirm"
        r.resume_at, r.ai_no, r.ai_at = self.clock(), None, -1e9
        self._set(r, "FOLLOWING")
        self._mf(r, "START", reason)
        r.start_at, r.nolink = self.clock(), False
        self._event("STATUS", "추종자 확인 중", r.task, r, {"wait_reason": "confirm"})

    def _follow_confirmed(self, r):
        r.task.wait_reason, r.resume_at = None, None
        self._trace("FOLLOW_CONFIRMED", robot=r.id)
        self._event("STATUS", "추종 중", r.task, r, {"wait_reason": None})

    def on_follow_status(self, rid: int, d: dict) -> None:
        """로봇 → FM 추종 상태 (/mate{N}/follow_status, 바뀔 때만). state: FOLLOW · PURSUE · SEARCH · WAIT, wait: WAIT 이유"""
        with self.lock:
            r = self.robots.get(rid)
            if r is None:
                return
            state, wait = d.get("state"), d.get("wait")
            changed = (state, wait) != getattr(r, "fs_last", None)   # 로봇은 초당 ~10번 보냄 → 상태가 바뀔 때만 기록
            r.fs_last = (state, wait)
            if changed:
                self._trace("FS", robot=rid, state=state, wait=wait, reason=d.get("reason"))
            was = r.fs
            r.fs = {"state": state, "wait": wait, "reason": d.get("reason")}
            r.follow_state = state if isinstance(state, str) else None
            r.fs_at = self.clock()
            if r.state == "FOLLOW_END" and state == "WAIT" and wait == "stopped":
                self._follow_end_go(r, "stopped")
                return
            t = r.task
            if t is None or t.type != "follow" or r.state not in ("FOLLOWING", "FOLLOW_WAIT"):
                return
            if state == "FOLLOW":
                if t.wait_reason == "confirm" and r.resume_at is None:   # FM 이 확인 UPDATE 를 보낸 뒤 로봇이 따라가기 시작
                    self._follow_confirmed(r)
            elif state == "WAIT" and wait in OPERATOR_WAIT:
                if t.wait_reason not in OPERATOR_WAIT:  # 이미 작업자 대기면 그대로 (FM 이 보낸 PAUSE(PAUSED) 의 보고)
                    self._log("추종 멈춤 (로봇)", r, t, detail={"wait": wait, "reason": d.get("reason")})
                    self._follow_mark(r, wait)
            elif state == "WAIT" and wait == "lost":    # 로봇이 찾다 못 찾음: 기록만 (FM 상태는 그대로, 화면은 로봇 상태)
                if changed:
                    self._log("추종자 놓침 (로봇)", r, t, detail={"reason": d.get("reason")})
            if state == "FOLLOW" and changed and was and was.get("wait") == "lost":
                self._log("추종자 찾음 (로봇)", r, t)
            elif state == "WAIT" and wait == "stale" and changed:
                self._trace("FOLLOW_STALE", robot=rid)  # 로봇이 0.6초 넘게 follow_cmd 를 못 받음 (와이파이 · AI 느림)

    def _follow_go(self, r, reason, theta, dist):
        """처음 등록 (NONE)"""
        r.task.wait_reason, r.resume_at = None, None
        r.fs, r.ai_seen = None, None                # 지난 추종의 로봇 상태 · AI 답은 지움
        if dist:
            r.last_seen = (theta, dist)
        self._set(r, "FOLLOWING")
        self._mf(r, "START", reason, theta, dist)
        r.start_at, r.nolink = self.clock(), False
        self._event("STATUS", "추종 중", r.task, r, {"wait_reason": None})

    def _follow_wait(self, r, why, reason, text):
        r.task.wait_reason, r.resume_at = why, None
        self._set(r, "FOLLOW_WAIT")
        self._mf(r, "PAUSE", reason)
        self._event("STATUS", text, r.task, r, {"wait_reason": why})

    def _follow_end_go(self, r, why):
        self._trace("FOLLOW_END", robot=r.id, why=why)
        self._go(r, r.charger, "TO_CHARGER", rejoin=True)   # 추종 뒤: 길에서 벗어나 있으니 먼저 지금 노드 위로

    def _follow_timers(self):
        now = self.clock()
        for r in self.robots.values():
            if r.state == "FOLLOW_END" and now - r.since >= FOLLOW_STOP_S:
                self._follow_end_go(r, "timeout")       # 상태 보고가 없는 로봇
            elif (r.state in ("FOLLOWING", "FOLLOW_WAIT") and r.start_at is not None and not r.nolink
                  and (r.fs_at is None or r.fs_at < r.start_at) and now - r.start_at >= FOLLOW_NOLINK_S):
                r.nolink = True                         # 표시만 (작업은 그대로)
                self._log("추종 연결 없음", r, r.task, detail={"after_s": FOLLOW_NOLINK_S})
                self._event("ALERT", f"로봇 {r.id}번 추종 연결 없음 (추종 프로그램 응답이 없어요)", r.task, r, {"reason": "follow_nolink"})

    def _set(self, r, state):
        if r.state != state:
            r.state, r.since = state, self.clock()

    def _lcd_status(self, r):
        if r.stuck or r.failed:
            return '주행 실패'
        if r.obstacle:
            return '장애물 대기'
        if not self._online(r):
            return '차량 연결 대기'
        if not r.localized:
            return '위치 확인 중'
        if r.wait:
            return '이동 권한 대기'
        labels = {'INIT': '준비 중', 'IDLE': '대기 중', 'TO_STOP': '작업지 이동 중',
                  'TO_POINT': '순찰 이동 중', 'TO_CALL': '호출 위치 이동 중',
                  'TO_CHARGER': '충전소 복귀 중', 'DOCKING': '도킹 중',
                  'CHARGING': '충전소 대기', 'INSPECTING': '작업 확인 중',
                  'LOAD_WAIT': '상하차 대기', 'REGISTERING': '등록 중',
                  'FOLLOWING': '추종 중', 'FOLLOW_WAIT': '추종 대기',
                  'FOLLOW_END': '추종 종료 중', 'FOLLOW_STOP_PENDING': '정지 확인 중'}
        return labels.get(r.state, '상태 확인 중')

    def _publish_lcd(self, r):
        send = getattr(self.driver, 'display_state', None)
        if send is None:
            return
        now, text = self.clock(), self._lcd_status(r)
        previous = self._lcd_last.get(r.id)
        if previous is None or previous[0] != text or now - previous[1] >= 2 or now < previous[1]:
            send(r.id, text)
            self._lcd_last[r.id] = (text, now)

    # ================= 시간 (0.1 ~ 0.2초마다) =================
    def tick(self) -> None:
        with self.lock:
            for r in self.robots.values():
                on = self._online(r)
                if r.online is not None and on != r.online:
                    self._log("다시 연결" if on else "통신 끊김", r, r.task, point=r.node)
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
            self._follow_timers()
            if FOLLOW_YIELD:
                self._give_way_follow()
            for r in self.robots.values():
                self._ask_ai(r)
                self._track_place(r)
                self._publish_lcd(r)
            self._persist()

    # ================= 안쪽 =================
    def _allocate(self):
        """큐에 들어온 순서대로. 쉬는 로봇이 여럿이면 앞의 작업들을 놓고 어느 로봇이 갈지만 거리로 정한다 (헝가리안).
        맨 앞 작업을 할 배터리가 되는 로봇이 없으면 그 작업은 남겨 두고 다음 작업을 본다."""
        free = [r for r in self.robots.values() if r.state in ("INIT", "IDLE") and self._can_work(r)
                or REASSIGN and r.state == "TO_CHARGER" and not r.docking and self._ready(r) and r.battery is not None]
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
                    self._drop_ahead(r)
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
        r.goal, r.gave_way, r.ai_no = self._node(place), 0, None
        r.flow_i = None
        r.path = self._astar(r, r.node)
        if state == "TO_POINT" and PATROL_FLOW and r.task is not None and r.task.type == "patrol":
            self._flow(r)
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
        strawberry_point = want and (self.g.area.get(self._node(want[1])) == "farm"
                                     or self.places.get(want[1], {}).get("area") == "crop")
        if strawberry_point or (want and self.g.area.get(r.node) == "farm"):
            want = None                               # 딸기는 전용 UDP 검사 세션에서 처리
        if want != r.ai_stream:                         # AN: 포인트가 바뀔 때만 알려 주면 ai_client 가 새 사진마다 보낸다
            r.ai_stream, r.ai_loc = want, want[1] if want else None
            if want:
                self.ai.stream(r.id, want[1], t.id, self.places.get(want[1], {}).get("area"))
            else:
                self.ai.stream(r.id, None)
        if t is None or not self._online(r):
            return
        if r.state == "INSPECTING":
            if (r.answered or strawberry_point) and now - r.since >= INSPECT_DWELL:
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
        if r.state in ("FOLLOWING", "FOLLOW_WAIT") and t.wait_reason in OPERATOR_WAIT + ("yield",):
            return                                      # 작업자 대기 · 비켜 서는 중: 답을 버리므로 AI 에 묻지 않음 (재개하면 다시)
        self._cmd += 1
        r.ai_no, r.ai_at = self._cmd, now
        if r.state == "REGISTERING":
            self.ai.register(r.id, r.ai_no, t.id)
        else:
            # 재개 · 양보 끝 뒤에는 그 뒤에 받은 사진만 (예전 사진으로 재개하지 않음)
            self.ai.track(r.id, r.ai_no, t.person_id, max_age=None if r.resume_at is None else max(0.0, now - r.resume_at))

    def _planned_path(self, r, start, goal, bans):
        """경로 계획이 실제로 고를 길 (MAPF 면 그 시공간 A*, 아니면 A*). 다른 로봇이 없을 때 기준"""
        if self.mapf is not None:
            from mapf import Agent
            return self.mapf._search(Agent(r.id, start, goal, ban=bans), set()) or []
        return (self.g.astar(start, goal, ban=bans) if bans else []) or self.g.astar(start, goal)

    def _flow(self, r):
        """순찰 이어 가기: 계획이 고를 길이 순찰 순서와 같은 데까지 목적지를 앞 지점으로 당긴다
        → 로봇은 그 사이 지점에서 서지 않고 지나감 (지난 지점은 _flow_pass 가 '점검 완료' 로 남김)."""
        t = r.task
        pts = [self._node(p) for p in t.points]
        k = t.current
        bans = frozenset(self._bans(r))                 # 한 번만 (UTURN_BAN 기록이 매번 남지 않게)
        cand = self._planned_path(r, r.node, pts[k], bans)
        if not cand:
            return
        best, best_path = k, cand
        for j in range(k + 1, min(len(pts), k + 1 + FLOW_AHEAD)):
            nxt = self._planned_path(r, pts[j - 1], pts[j], bans)
            if len(nxt) < 2:
                break
            cand = cand + nxt[1:]
            if len(set(cand)) != len(cand) or self._planned_path(r, r.node, pts[j], bans) != cand:
                break                                   # 되돌아가는 길 · 계획이 다른 길로 감 → 여기까지
            best, best_path = j, list(cand)
        if r.segment and best_path[1:len(r.segment) + 1] != list(r.segment):
            return                                      # 이미 보낸 구간과 안 맞으면 그대로
        if (pts[best], best) != (r.goal, r.flow_i):
            r.goal, r.flow_i, r.path = pts[best], best, best_path
            self.plan_dirty = True
            self._trace("FLOW", robot=r.id, task=t.id, current=k, goal=r.goal, to=best, path=list(best_path))

    def _flow_pass(self, r):
        """순찰 이어 가기: 지난 노드가 순찰 지점이면 '점검 완료' 로 남기고 목적지를 더 앞으로."""
        t = r.task
        if r.flow_i is None or t is None or t.type != "patrol" or r.state != "TO_POINT":
            return
        pts = [self._node(p) for p in t.points]
        hit = next((i for i in range(t.current, r.flow_i) if pts[i] == r.node), None)
        if hit is None:
            return
        for i in range(t.current, hit + 1):
            self._log("점검 완료", r, t, i + 1, t.points[i])
        t.current = hit + 1
        self._flow(r)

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
                    self._follow_resume(f, "YIELD")
                continue
            if t.wait_reason not in (None, "confirm"):  # 작업자 대기 · 놓침 중이면 그대로 (이미 서 있음)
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
        if PATROL_FLOW:
            self._flow_pass(r)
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
            if prev in way and (not self.g.is_free(prev) or prev == way[-1]):   # 다시 지나갈 노드 · (비전 구역) 다시 가서 설 노드는 계속 잡음
                self.tm.node_holder[prev] = r.id
            zones = {self.g.nodes[n].zone for n in way} | {self.g.zone_of_edge(a, b) for a, b in zip(way, way[1:])}
            for z in zones - {None}:
                self.tm.zone_holder.setdefault(z, set()).add(r.id)

    def _advance(self, r):
        """다음에 할 일이 있으면 시킨다."""
        if r.state not in ("TO_STOP", "TO_POINT", "TO_CALL", "DOCKING", "TO_CHARGER") or not self._ready(r):
            return
        if r.stuck:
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
        if ROLL and len(r.segment) == 1 and not r.docking and r.cmd is not None and r.acked:   # TEST-ROLL
            self._roll(r)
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
              and not (r.state in ("FOLLOWING", "FOLLOW_WAIT", "REGISTERING", "FOLLOW_END") and self.g.is_free(r.node))]   # 재배지 안 추종 = 계획 밖 (비켜 서기로)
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
            agents.append(Agent(r.id, r.node, r.goal, pre, ban=frozenset(self._bans(r)), w=PRIO_W[self._prio(r)[0]]))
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
        w = Waiting(r.id, b, o)
        w.order = True
        return w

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
            parked = b.state in ("LOAD_WAIT", "IDLE", "CHARGING", "INIT", "REGISTERING", "FOLLOWING", "FOLLOW_WAIT", "FOLLOW_END") or not self._ready(b)
            if parked and not r.wait.want.startswith("zone:") and self.clock() - r.wait_since > DETOUR_S:
                alt = self._astar(r, r.node, blocked={r.wait.want})
                if len(alt) > 1 and alt != r.path and r.wait.want not in alt:
                    self._reroute(r, alt)
                else:
                    r.wait_since = self.clock()

    @staticmethod
    def _reroute(r, path):
        r.path, r.wait, r.wait_since = path, None, None   # (MAPF 면 _unblock 이 이미 계획을 껐다)

    def _roll(self, r):   # TEST-ROLL
        """가는 중인 구간 끝 노드 뒤로 노드를 예약해 덧붙이고 다시 보낸다 (로봇은 앞 명령을 버리고 이어서 감).
        안 하는 곳: 목적지 · 좁은 모퉁이(STOP_AT) · 칸 들어가고 나오는 길 · 비전 구역(재배지) 노드 · 예약이 안 될 때 → 전처럼 끝까지 가서 다음 구간"""
        last = r.segment[-1]
        if last == r.goal or last in STOP_AT or last not in r.path or self.g.is_free(last):
            return
        i = r.path.index(last)
        add, paths = [], {o.id: o.path for o in self.robots.values()}
        for k in range(i, min(i + LOOKAHEAD - len(r.segment), len(r.path) - 1)):
            a, b = r.path[k], r.path[k + 1]
            if self.g.is_dock_edge(a, b) or self.g.is_free(b) or (k + 2 < len(r.path) and self.g.is_dock_edge(b, r.path[k + 2])):
                break                                   # 칸 · 비전 구역 앞은 지금처럼 (거기서 서야 함)
            nxt = r.path[k + 2] if k + 2 < len(r.path) else None
            wait = self._order(r, k, a, b) if self._planned(r) else self._queued(r, b)
            wait = wait or self._aisle_wait(r, a, b, nxt) or self.tm.request(r.id, a, b, paths, nxt)
            if wait:
                break                                   # 예약 안 됨 → 덧붙이지 않음 (지금 구간 끝에서 전처럼 기다림)
            add.append(b)
            if b in STOP_AT:
                break
        if add:
            r.segment += add
            self._trace("ROLL", robot=r.id, add=add, segment=list(r.segment))
            self._send_nav(r)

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

    # ---------- 창고 통로 (aisle.py, 12-14) ----------
    def _astar(self, r, start, blocked=None):
        """r.goal 까지 A*. 도킹하러 가는 칸 옆에 로봇이 있으면 그 반대쪽으로 들어오는 길 (없으면 그냥 최단)"""
        bans = self._bans(r)
        p = self.g.astar(start, r.goal, blocked=blocked, ban=bans) if bans else []
        return p or self.g.astar(start, r.goal, blocked=blocked)

    def _bans(self, r):
        turn = self._turn_bans(r)
        if not DOCK_SIDE:                               # FM_DOCK_SIDE=0: 옆 칸에 로봇이 있어도 들어오는 방향을 안 정함 (최단 길)
            return turn
        if not r.goal or r.goal not in self.nbrs:
            return turn
        taken = {n for n, h in self.tm.node_holder.items() if h != r.id}
        return set(aisle.entry_bans(self.g, r.goal, taken, self.nbrs)) | turn

    def _turn_bans(self, r):
        """(044 시험 패치, README_followpath 7-3 의 2번) 로봇이 선 노드에서 제자리로 돌 수 없는 방향의 첫 간선 금지.
        12-16 mate4: F2 줄 끝 F2W 에 서쪽 보고 섬 → 관제가 F2M → F2E (되돌아가기) 를 줌 → 줄 1.5m 후진하다 상자에 막힘.
        금지하면 F2W → F3W (90° 왼쪽, 지도상 돎) → F3 줄로 앞으로 나감. 길이 없으면 _astar 가 금지 없이 다시 찾음 (예전처럼)"""
        if not UTURN_BAN or self.g.fit is None or r.yaw is None or r.x is None or r.node not in self.g.nodes:
            return set()
        n = self.g.nodes[r.node]
        if math.hypot(r.x - n.x, r.y - n.y) > 0.25:     # 노드에서 먼 곳 (가는 중) → 안 봄
            return set()
        out = set()
        for v in self.g.adj.get(r.node, {}):
            q = self.g.nodes[v]
            d = math.atan2(q.y - n.y, q.x - n.x)
            t = math.atan2(math.sin(d - r.yaw), math.cos(d - r.yaw))
            if abs(math.degrees(t)) <= TURN_OK_DEG:
                continue
            if self._can_turn(n.x, n.y, r.yaw, t):
                continue
            out.add((r.node, v))
        if out and len(out) >= len(self.g.adj.get(r.node, {})):   # 나갈 간선이 다 막힘 (칸 · 막다른 곳) → 금지 안 함 (예전처럼, MAPF 가 길을 못 찾지 않게)
            return set()
        if out:
            self._trace("UTURN_BAN", robot=r.id, node=r.node, yaw_deg=round(math.degrees(r.yaw)), ban=sorted(out))
        return out

    def _can_turn(self, x, y, yaw, t, step_deg=3.0):
        """노드 (x, y) 에서 yaw 부터 t (rad) 만큼 (짧은 쪽, 안 되면 반대쪽) 제자리로 도는 동안 몸이 지도에 다 들어가나"""
        key = (round(x, 2), round(y, 2), round(math.degrees(yaw) / 5), round(math.degrees(t) / 5))
        cache = self.__dict__.setdefault("_turn_cache", {})
        if key not in cache:
            ok = False
            for tt in (t, t - math.copysign(2 * math.pi, t)):
                k = max(1, int(abs(math.degrees(tt)) / step_deg))
                if all(self.g.fit.fits(x, y, yaw + tt * i / k) for i in range(k + 1)):
                    ok = True
                    break
            cache[key] = ok
        return cache[key]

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
        if t.type == "patrol" and PATROL_FLOW:          # 이어 가기: 서서 점검하지 않고 바로 다음 지점
            if r.flow_i is not None:
                t.current = r.flow_i
            r.flow_i = None
            self._inspected(r)
        elif t.type == "patrol":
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

    def _drop_ahead(self, r):
        """가던 길을 버릴 때(복귀 · 다시 배정): 앞으로 가려고 잡아 둔 노드 · 구역을 놓는다 (12-16, 안 놓으면 다른 로봇이 계속 기다림).
        몸이 아직 그 노드 가까이 있으면 바로 놓지 않고 '지나온 노드'처럼 몸이 떨어지면 놓는다."""
        for n, h in list(self.tm.node_holder.items()):
            if h != r.id or n == r.node:
                continue
            p = self.g.nodes[n]
            if self._ready(r) and math.hypot(r.x - p.x, r.y - p.y) < LEAVE_R:
                r.leaving.append((n, r.node))
            else:
                del self.tm.node_holder[n]
        keep = {self.g.nodes[r.node].zone} | {self.g.nodes[n].zone for n, _ in r.leaving}
        for z, inside in self.tm.zone_holder.items():
            if r.id in inside and z not in keep:
                inside.discard(r.id)

    def _fail(self, r, what, message=""):
        if r.stuck:
            return                                      # 이미 멈춤 · 알림 보냄 (늦게 온 실패 보고)
        r.fails += 1
        r.fail_why = message or None                    # 마지막 실패 이유 (화면 로봇 카드 · 12-17)
        why = f": {message}" if message else ""
        if RETRY_MAX and r.fails > RETRY_MAX:           # 다시 보내도 계속 실패 → 멈추고 관리자에게 (FM_RETRY_MAX 줄 때만)
            r.stuck, r.retry_at = True, None
            self._trace("STUCK", robot=r.id, why=what, fails=r.fails, message=message)
            self._log("실패로 멈춤", r, r.task, point=r.node, detail={"what": what, "fails": r.fails} | ({"message": message} if message else {}))
            self._event("ALERT", f"로봇 {r.id}번 {what} {RETRY_MAX}번 다시 해도 실패 → 멈춤{why}. 확인 뒤 '충전소로 복귀'", r.task, r,
                        {"reason": "stuck"} | ({"message": message} if message else {}))
            return
        r.retry_at = self.clock() + RETRY_S
        self._trace("RETRY", robot=r.id, why=what, n=r.fails, max=RETRY_MAX, sec=RETRY_S)
        if not r.failed:
            self._event("ALERT", f"로봇 {r.id}번 {what} 실패{why}", r.task, r, {"reason": "nav_failed"} | ({"message": message} if message else {}))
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
