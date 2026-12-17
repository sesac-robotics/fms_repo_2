"""AR · AT · AN: 로봇 카메라 사진(camera.py)을 AI 서버에 HTTP 로 보내고 답을 Manager 에 넘긴다. /health 는 부르지 않는다 (답이 오는지로 판단)
AN(순찰)은 FM 이 받은 로봇 카메라(USB) 사진을 한 장도 거르지 않고 모두 보낸다 (stream).
AR · AT 는 Manager 가 부를 때 한 장씩."""
from __future__ import annotations

import base64
import threading
import time
from concurrent.futures import ThreadPoolExecutor

import httpx

FRESH_S = 2.0          # 이보다 오래된 사진은 안 보낸다
STREAM_DT = 0.01       # AN: 새 사진이 왔는지 보는 간격
STREAM_MAX = 8         # AN: 카메라마다 답을 기다리는 요청이 이만큼이면 그 사진은 못 보냄 (AI 가 느릴 때, dropped 로 셈)
STREAM_CAMS = (("side", "side"),)    # (camera.py kind, AI 에 보내는 camera). 순찰 이상 판단 = 옆 USB 카메라 (UDP source 2). 추종은 앞 카메라 (source 0, _photo) (12-11)
NEW_WAIT = 1.0         # 지난번과 다른 새 사진을 이만큼 기다린다 (초당 2장이라 같은 사진을 또 묻지 않게)


class AiClient:
    def __init__(self, url: str, cams, timeout: float = 1.0):
        self.url, self.cams = url.rstrip("/"), cams
        self.http = httpx.Client(base_url=self.url, timeout=timeout)
        self.pool = ThreadPoolExecutor(max_workers=8)
        self.m = None
        self.sent: dict[int, int] = {}                 # 로봇마다 마지막으로 보낸 사진 번호
        self.streams: dict[int, dict] = {}             # AN: 로봇 → {"location_id", "task_id", "mode"} (순찰 중인 로봇만)
        self.inflight: dict[tuple, int] = {}           # AN: (로봇, 카메라)마다 답을 기다리는 요청 수
        self.streamed: dict[tuple, int] = {}           # AN: (로봇, 카메라)마다 마지막으로 보낸 사진 번호
        self.lock = threading.Lock()
        self.st = {"url": self.url, "ok": None, "calls": 0, "fails": 0, "no_image": 0, "dropped": 0,
                   "last_ms": None, "last_error": None, "found": 0, "last_found": None}   # found: detections 가 들어 있던 답 수

    def bind(self, manager):
        self.m = manager

    def start(self):
        threading.Thread(target=self._stream_loop, daemon=True).start()

    # ---------- Manager 가 부름 (m.lock 안이라 기다리지 않고 넘긴다) ----------
    def register(self, rid, no, task_id):
        self.pool.submit(self._ask, rid, no, "/follow/register", {"task_id": task_id, "mode": "follow"}, self.m.register_result)

    def track(self, rid, no, person_id, max_age=None):
        """max_age: 이보다 오래된 사진은 안 보냄 (추종 재개 · 양보 끝 뒤 = 그 뒤에 받은 사진만)"""
        self.pool.submit(self._ask, rid, no, "/follow/track", {"person_id": person_id, "mode": "follow"}, self.m.track_result, max_age)

    def stream(self, rid, location_id=None, task_id=None, area=None):
        """AN: 이 로봇의 새 사진을 모두 /inspect 로 보낸다. location_id 가 None 이면 멈춤."""
        with self.lock:
            if location_id is None:
                self.streams.pop(rid, None)
            else:
                self.streams[rid] = {"location_id": location_id, "task_id": task_id,                     # camera 는 보낼 때 front · side
                                     "mode": "strawberry" if area == "crop" else "facility"}            # mode: follow 추종 · strawberry 딸기 · facility 시설물

    def _stream_loop(self):
        while True:
            with self.lock:
                todo = list(self.streams.items())
            for rid, body in todo:
                for kind, cam in STREAM_CAMS:
                    got = self.cams.get(kind, rid) if self.cams else None
                    k = (rid, cam)
                    if not got or got[1] == self.streamed.get(k) or got[2] >= FRESH_S:
                        continue
                    self.streamed[k] = got[1]
                    with self.lock:
                        if self.inflight.get(k, 0) >= STREAM_MAX:
                            self.st["dropped"] += 1
                            continue
                        self.inflight[k] = self.inflight.get(k, 0) + 1
                    self.pool.submit(self._inspect_one, rid, dict(body, camera=cam), got)
            time.sleep(STREAM_DT)

    def _inspect_one(self, rid, body, got):
        try:
            res = self._post(rid, "/inspect", body, got)
        finally:
            with self.lock:
                self.inflight[(rid, body["camera"])] -= 1
        if res is not None:
            self.m.inspect_result(rid, body["task_id"], body["location_id"], res)

    # ---------- 보내기 ----------
    def _photo(self, rid, max_age=None):
        cut = None if max_age is None else time.monotonic() - max_age     # 이 시각 뒤에 받은 사진만 (추종 재개 뒤)
        ok = lambda g: g and g[2] < FRESH_S and (cut is None or time.monotonic() - g[2] >= cut)
        end = time.monotonic() + NEW_WAIT
        while True:
            got = self.cams.get("robot", rid) if self.cams else None
            if ok(got) and got[1] != self.sent.get(rid):
                return got
            if time.monotonic() > end:
                return got if ok(got) else None
            time.sleep(0.03)

    def _ask(self, rid, no, path, body, done, max_age=None):
        got = self._photo(rid, max_age)
        if got is None:
            self._count(no_image=1)
            return                                      # 답을 안 주면 Manager 가 AI_WAIT 뒤 다시 묻는다
        self.sent[rid] = got[1]
        res = self._post(rid, path, body, got)
        if res is not None:
            done(rid, no, res)

    def _post(self, rid, path, body, got):
        try:
            t = time.monotonic()
            r = self.http.post(path, json={"robot_id": rid, **body, "image": base64.b64encode(got[0]).decode()})
            r.raise_for_status()
            res = r.json()
            self._count(calls=1, last_ms=round((time.monotonic() - t) * 1000), ok=True, last_error=None)
            if isinstance(res, dict) and res.get("detections"):
                self._count(found=1, last_found={"at": time.strftime("%H:%M:%S"), "robot": rid, "path": path, "detections": res["detections"]})
        except Exception as e:                          # AI 가 꺼짐 · 느림 · 이상한 답
            self._count(calls=1, fails=1, ok=False, last_error=f"{path}: {type(e).__name__} {e}"[:200])
            return None
        return res

    def _count(self, **kw):
        with self.lock:
            for k, v in kw.items():
                self.st[k] = self.st[k] + v if k in ("calls", "fails", "no_image", "dropped", "found") else v

    def status(self) -> dict:
        with self.lock:
            return dict(self.st)
