"""2대 모의시연 공통 — 모의 시계, 기록, 시나리오 진행 (SIM_PAIR: 상차 칸, 하차 칸 동시 요청)."""
import json
import os
import math
from pathlib import Path

import httpx


class Clock:
    def __init__(self, start=1_800_000_000.0):
        self.t0 = self.t = start

    def __call__(self):
        return self.t

    def ns(self):
        return int(self.t * 1e9)

    def rel(self):
        return round(self.t - self.t0, 2)


class Recorder:
    def __init__(self, out, clock, m, drv, robots, homes, zone_fn, aisle, footprint, meta):
        self.out, self.clock, self.m, self.drv = Path(out), clock, m, drv
        self.robots, self.homes, self.zone_fn, self.aisle, self.fp, self.meta = robots, homes, zone_fn, aisle, footprint, meta
        self.out.mkdir(parents=True, exist_ok=True)
        self.traces, self.frames, self.api = [], [], []
        self.overlap = []                       # 같은 순간 통로 구역을 가진 로봇이 2대 이상
        self.inside_overlap = []                # 같은 순간 두 대의 실제 위치 노드가 통로 구역 안
        self.first_hold = {}                    # 로봇 → 통로 구역 처음 가진 시각
        self.release = {}                       # 로봇 → 통로 구역 마지막으로 놓은 시각
        self.waits = []                         # (t, rid, want, by, reason, node)
        self.prev_hold = set()

    def trace(self, d):
        d = dict(d)
        d["sim_t"] = self.clock.rel()
        self.traces.append(d)

    def sample(self, tasks):
        t, m = self.clock.rel(), self.m
        hold = set(self.zone_fn().get(self.aisle, []))
        for rid in hold - self.prev_hold:
            self.first_hold.setdefault(rid, t)
        for rid in self.prev_hold - hold:
            self.release[rid] = t
        self.prev_hold = hold
        if len(hold) > 1:
            self.overlap.append((t, sorted(hold)))
        inside = [rid for rid in self.robots
                  if m.robots[rid].node and getattr(m.g.nodes[m.robots[rid].node], "zone", None) == self.aisle]
        if len(inside) > 1:
            self.inside_overlap.append((t, inside))
        for rid in self.robots:
            w = m.robots[rid].wait
            if w is not None:
                key = (rid, w.want, w.blocker)
                if not self.waits or (self.waits[-1][1], self.waits[-1][2], self.waits[-1][3]) != key or t - self.waits[-1][0] > 0.15:
                    pass
                self.waits.append((t, rid, w.want, w.blocker, getattr(w, "reason", ""), m.robots[rid].node))
        if round(t * 10) % 2 == 0:              # 영상용 0.2초마다
            fr = {"t": t, "hold": sorted(hold), "robots": {}, "tasks": tasks}
            for rid in self.robots:
                r, b = m.robots[rid], self.drv.bots[rid]
                w = r.wait
                fr["robots"][rid] = {"pose": [round(v, 4) for v in b.pose], "state": r.state, "node": r.node,
                                     "wait": [w.want, w.blocker] if w else None}
            self.frames.append(fr)

    def save(self, result):
        (self.out / "trace.jsonl").write_text("".join(json.dumps(d, ensure_ascii=False) + "\n" for d in self.traces))
        (self.out / "frames.json").write_text(json.dumps({"meta": self.meta, "frames": self.frames,
                                                          "footprint": {rid: self.fp(rid) for rid in self.robots}},
                                                         ensure_ascii=False))
        (self.out / "api_samples.json").write_text(json.dumps(self.api, ensure_ascii=False, indent=1))
        (self.out / "result.json").write_text(json.dumps(result, ensure_ascii=False, indent=1))


def _wait_summary(waits, rid):
    """로봇 rid 의 대기를 구간으로 묶는다: [(시작, 끝, 원하는 것, 상대, 이유, 그때 노드)]"""
    out = []
    for t, r, want, by, reason, node in waits:
        if r != rid:
            continue
        if out and out[-1][2] == want and out[-1][3] == by and t - out[-1][1] <= 0.15:
            out[-1][1] = t
        else:
            out.append([t, t, want, by, reason, node])
    return out


async def run_scenario(clock, m, step, web, robots, rec, tick=0.1, limit=180.0):
    c = httpx.AsyncClient(transport=httpx.ASGITransport(app=web), base_url="http://web")
    r = await c.post("/login/admin", json={"nick_name": "시험", "key": "farm-2026"})
    assert r.status_code == 200, r.text
    for _ in range(3):                                  # 위치 · 배터리 먼저
        clock.t += tick
        for rid in robots:
            step(rid)
        m.tick()
    cfg = (await c.get("/api/config")).json()
    loc_ids = {l["id"] for l in cfg.get("locations", [])}
    rec.api.append({"t": clock.rel(), "path": "/api/config", "has_3-2": "3-2" in loc_ids, "has_3-3": "3-3" in loc_ids})
    ids = []
    pair = os.environ.get("SIM_PAIR", "3-2,3-3").split(",")   # 032: 상차 칸, 하차 칸 (기본 3-2, 3-3)
    for loc, kind in ((pair[0], "load"), (pair[1], "unload")):
        r = await c.post("/api/tasks", json={"type": "load", "stops": [{"location_id": loc, "kind": kind}]})
        assert r.status_code in (200, 201), r.text
        ids.append(r.json()["id"] if "id" in r.json() else r.json()["task_id"])
    rec.api.append({"t": clock.rel(), "path": "/api/tasks", "ids": ids})
    t_req = clock.rel()
    sd_sent, done_at, home_at, state_errors = set(), {}, {}, 0
    last_state = None
    while clock.rel() - t_req < limit:
        clock.t += tick
        for rid in robots:
            step(rid)
        m.tick()
        tasks = {tid: {"status": m.tasks[tid].status, "robot": m.tasks[tid].robot_id} for tid in ids}
        rec.sample(tasks)
        for tid in ids:
            t = m.tasks[tid]
            rr = m.robots.get(t.robot_id) if t.robot_id else None
            if rr is not None and rr.state == "LOAD_WAIT" and (tid, t.current) not in sd_sent:
                sd_sent.add((tid, t.current))
                resp = await c.post(f"/api/tasks/{tid}/stop_done", json={"robot_no": rr.id})
                rec.api.append({"t": clock.rel(), "path": f"/api/tasks/{tid}/stop_done", "robot_no": rr.id, "code": resp.status_code})
            if t.status == "COMPLETED" and tid not in done_at:
                done_at[tid] = clock.rel()
        if round(clock.rel() * 10) % 10 == 0:          # 1초마다 화면이 받는 상태
            st = await c.get("/api/state")
            if st.status_code != 200:
                state_errors += 1
            else:
                js = st.json()
                last_state = js
                rec.api.append({"t": clock.rel(), "path": "/api/state",
                                "robots": [{k: x.get(k) for k in ("id", "state", "node", "wait", "reserved")} for x in js.get("robots", [])],
                                "tasks": [{k: x.get(k) for k in ("id", "status", "robot_id")} for x in js.get("tasks", []) if x.get("id") in ids]})
        for rid in robots:
            rr = m.robots[rid]
            if rid not in home_at and len(done_at) == len(ids) and rr.state in ("IDLE", "CHARGING") and rr.node == rec.homes[rid]:
                home_at[rid] = clock.rel()
        if len(done_at) == len(ids) and len(home_at) == len(robots):
            break
    await c.aclose()
    tr = rec.traces
    cnt = lambda w: sum(1 for d in tr if d["what"] == w)   # noqa: E731
    assign = {d["task"]: d["robot"] for d in tr if d["what"] == "ASSIGN"}
    task_place = {ids[0]: pair[0], ids[1]: pair[1]}
    result = {
        "version": rec.meta["version"], "requested_at": t_req,
        "assign": {task_place[t]: f"mate{rid}" for t, rid in assign.items() if t in task_place},
        "aisle": rec.aisle,
        "aisle_first_hold": {f"mate{k}": v for k, v in sorted(rec.first_hold.items(), key=lambda x: x[1])},
        "aisle_release": {f"mate{k}": v for k, v in rec.release.items()},
        "aisle_overlap_samples": len(rec.overlap),
        "aisle_overlap_first": rec.overlap[0] if rec.overlap else None,
        "inside_overlap_samples": len(rec.inside_overlap),
        "waits": {f"mate{rid}": [[a, b, w, f"mate{by}" if by else None, rs, nd] for a, b, w, by, rs, nd in _wait_summary(rec.waits, rid)]
                  for rid in robots},
        "completed": {task_place[t]: done_at.get(t) for t in ids},
        "task_status": {task_place[t]: m.tasks[t].status for t in ids},
        "home": {f"mate{rid}": {"node": m.robots[rid].node, "state": m.robots[rid].state, "at": home_at.get(rid),
                                "expected": rec.homes[rid]} for rid in robots},
        "end_t": clock.rel(),
        "counts": {k: cnt(k) for k in ("MN", "MN_OK", "MN_FAIL", "MN_CANCEL_DONE", "MK", "MK_OK", "MK_FAIL", "WAIT",
                                         "DEADLOCK", "ALERT", "SCAN_PAUSE", "REPLAN", "ROUTE_EXTEND", "MK_CHECK")},
        "alerts": [d.get("text") or d.get("message") for d in tr if d["what"] == "ALERT"][:10],
        "state_api_errors": state_errors,
        "api_path": "Web 앱 /login/admin → /api/config · /api/tasks · /api/state · /api/tasks/{id}/stop_done, httpx.ASGITransport 로 Web→FM 프로세스 안 연결",
    }
    result["pass"] = None
    rec.save(result)
    return result
