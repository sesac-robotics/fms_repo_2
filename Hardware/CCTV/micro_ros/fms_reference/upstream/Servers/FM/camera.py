"""VF: 카메라 · CCTV 가 UDP 로 보낸 JPEG 조각을 모아 카메라마다 마지막 사진을 둔다. 패킷 모양은 README.md"""
from __future__ import annotations

import socket
import struct
import threading
import time

HEADER = struct.Struct("!BBIHH")       # source, cam_id, frame_id, chunk_idx, chunk_count
KINDS = {0: "robot", 1: "cctv", 2: "side"}   # source: 0 로봇 앞 카메라 · 1 CCTV · 2 로봇 옆 카메라 (cam_id = 로봇 · CCTV 번호)
MAX_CHUNKS = 400


class Cameras:
    def __init__(self, port: int = 5000, wait: float = 0.3, clock=time.monotonic):
        self.port, self.wait, self.clock = port, wait, clock
        self.lock = threading.Lock()
        self.latest: dict[tuple[str, int], dict] = {}      # (kind, id) → {jpeg, frame_id, at, frames, dropped}
        self.parts: dict[tuple[str, int, int], dict] = {}  # 모으는 중인 사진

    def start(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)
        s.bind(("0.0.0.0", self.port))
        threading.Thread(target=self._run, args=(s,), daemon=True).start()

    def _run(self, s):
        while True:
            data, _ = s.recvfrom(65535)
            self.feed(data)

    def feed(self, data: bytes) -> bool:
        """조각 하나. 사진 한 장이 다 모이면 True"""
        if len(data) <= HEADER.size:
            return False
        src, cid, fid, idx, n = HEADER.unpack_from(data)
        kind = KINDS.get(src)
        if kind is None or not 0 < n <= MAX_CHUNKS or idx >= n:
            return False
        now = self.clock()
        with self.lock:
            self._expire(now)
            key = (kind, cid, fid)
            p = self.parts.setdefault(key, {"n": n, "got": {}, "at": now})
            if p["n"] != n:
                return False
            p["got"][idx] = data[HEADER.size:]
            if len(p["got"]) < n:
                return False
            del self.parts[key]
            cam = self.latest.setdefault((kind, cid), {"frame_id": -1, "frames": 0, "dropped": 0})
            if fid <= cam["frame_id"] and now - cam.get("at", -1e9) < 1.0:
                return False                                # 늦게 온 옛 사진 (1초 넘게 끊겼다 다시 오면 보내는 쪽이 새로 켠 것)
            cam.update(jpeg=b"".join(p["got"][i] for i in range(n)), frame_id=fid, at=now, frames=cam["frames"] + 1)
            return True

    def _expire(self, now):
        for key in [k for k, p in self.parts.items() if now - p["at"] > self.wait]:
            del self.parts[key]
            cam = self.latest.setdefault(key[:2], {"frame_id": -1, "frames": 0, "dropped": 0})
            cam["dropped"] += 1

    def get(self, kind: str, cid: int):
        """(jpeg, frame_id, 몇 초 전) 또는 None"""
        with self.lock:
            c = self.latest.get((kind, cid))
            if not c or "jpeg" not in c:
                return None
            return c["jpeg"], c["frame_id"], self.clock() - c["at"]

    def status(self) -> list[dict]:
        now = self.clock()
        with self.lock:
            return [{"kind": k, "id": i, "frame_id": c["frame_id"], "frames": c["frames"], "dropped": c["dropped"],
                     "age_s": round(now - c["at"], 2) if "at" in c else None, "bytes": len(c.get("jpeg", b""))}
                    for (k, i), c in sorted(self.latest.items())]
