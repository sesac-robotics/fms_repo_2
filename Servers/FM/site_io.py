"""재배지 IO (온습도 · 조도 → 지붕 · 에어컨 · 히터 판단) 와 CCTV 탐지 알림. 12-18

- 재배지: 브리지(Hardware/Farm/farmmate_io)가 /farm{N}/status (FarmStatus) 를 1초마다 보냄
  → FM 이 온도로 지붕 · 에어컨 · 히터를 정해 /farm{N}/display_state (FarmDisplayState) 로 1초마다 돌려줌 (LCD 아랫줄)
  → 관리자가 수동으로 정한 것은 '자동'을 누를 때까지 그대로 (관제를 다시 켜면 모두 자동)
- CCTV: cctv_events.py (HTTP 8201) 가 FM.db 의 CctvEvent 표에 넣은 탐지를 1초마다 읽어
  → 관리자 화면 알림 + 기록(trace) 한 줄 + CctvEvent.alerted_at
  → CCTV 가 보낸 사진이 아직 없으면 관제가 받은 영상의 그 순간 장면(탐지 상자 그림)을 CctvEvent.image 에 (image_source='fm')
"""
from __future__ import annotations

import io
import json
import os
import sqlite3
import threading
import time

OFFLINE_S = 3.0                       # 재배지 센서가 이만큼 안 오면 끊김 (인터페이스 정의: 3초)
# 딸기 하우스 기준 (°C): 지붕 열기 · 닫기, 에어컨 켜기 · 끄기, 히터 켜기 · 끄기 — 켜고 끄는 값을 달리해서 기준 근처에서 왔다 갔다 하지 않게
CLIMATE = [float(x) for x in os.environ.get("FM_CLIMATE", "26,24,30,28,10,12").split(",")]
OBJ = {"wild pig": "멧돼지", "person": "사람"}
UNKNOWN, OFF, ON = 0, 1, 2
DEVICES = {"roof": ("지붕", "열림", "닫힘"), "ac": ("에어컨", "켜짐", "꺼짐"), "heater": ("히터", "켜짐", "꺼짐")}   # 이름 · 켬 · 끔
PHOTO_MAX_AGE = 5.0                   # CCTV 마지막 사진이 이보다 오래됐으면 (영상이 끊김) 사진 없이 저장


def _ids(env, default):
    return [int(x) for x in os.environ.get(env, default).split(",") if x.strip()]


class Site:
    def __init__(self, db_path: str, cams=None):
        self.farms = {i: {"id": i, "seen": None, "temp_c": None, "humidity": None, "illuminance": None, "light_on": False,
                          "servo1_deg": 0, "servo2_deg": 0, "roof": UNKNOWN, "ac": UNKNOWN, "heater": UNKNOWN,
                          "manual": {}}              # 수동으로 정한 것: {장치: ON · OFF}, 없으면 자동
                      for i in _ids("FM_FARMS", "1")}
        self.cctvs = _ids("FM_CCTVS", "1")
        self.db_path, self.lock, self.m = db_path, threading.Lock(), None
        self.cctv_after = None            # 마지막으로 읽은 CctvEvent id (켤 때 이미 있던 것은 알리지 않음)
        self.cams = cams                  # camera.Cameras (CCTV 마지막 사진)

    def bind(self, manager):
        self.m = manager
        threading.Thread(target=self._cctv_loop, daemon=True).start()

    # ---------- 화면 (CF · ST) ----------
    def config(self):
        return {"farms": [{"id": i, "name": f"재배지 {i}"} for i in self.farms],
                "cctvs": [{"id": i, "name": str(i)} for i in self.cctvs]}

    def farm_list(self):
        now = time.monotonic()
        with self.lock:
            return [{k: v for k, v in f.items() if k not in ("seen", "manual")}
                    | {"manual": list(f["manual"]), "online": f["seen"] is not None and now - f["seen"] <= OFFLINE_S}
                    for f in self.farms.values() if f["seen"] is not None]

    # ---------- 재배지 ----------
    def on_status(self, fid, temp, hum, lux, light, s1, s2):
        """FS 받음 (ROS 스레드)"""
        f = self.farms.get(fid)
        if f is None:
            return
        with self.lock:
            first = f["seen"] is None or time.monotonic() - f["seen"] > OFFLINE_S
            f.update(seen=time.monotonic(), temp_c=round(temp, 1), humidity=round(hum), illuminance=round(lux), light_on=bool(light),
                     servo1_deg=int(s1), servo2_deg=int(s2))
            changed = self._decide(f)
        if first:
            self._say("ALERT", f"재배지 {fid} 센서 연결 ({temp:.1f}°C · {hum:.0f}%)", {"reason": "online", "farm_id": fid})
        for text in changed:
            self._say("STATUS", f"재배지 {fid} {text} ({temp:.1f}°C)", {"reason": "climate", "farm_id": fid})

    def _decide(self, f):
        """지붕 · 에어컨 · 히터: 수동이면 그 값, 아니면 온도로. 바뀐 것을 글로 돌려줌"""
        t, man = f["temp_c"], f["manual"]
        r_on, r_off, a_on, a_off, h_on, h_off = CLIMATE
        old = {k: f[k] for k in DEVICES}
        if t is not None:
            f["roof"] = ON if t >= r_on else OFF if t <= r_off else (f["roof"] if f["roof"] != UNKNOWN else OFF)
            f["ac"] = ON if t >= a_on else OFF if t <= a_off else (f["ac"] if f["ac"] != UNKNOWN else OFF)
            f["heater"] = ON if t <= h_on else OFF if t >= h_off else (f["heater"] if f["heater"] != UNKNOWN else OFF)
        f.update(man)
        if f["ac"] == ON and f["heater"] == ON:            # 에어컨 · 히터는 같이 켜지 않음 (수동으로 켠 쪽이 먼저)
            f["ac" if man.get("heater") == ON else "heater"] = OFF
        return [f"{name} {on if f[k] == ON else off}" for k, (name, on, off) in DEVICES.items() if old[k] != UNKNOWN and old[k] != f[k]]

    def control(self, fid, device, value, who):
        """관리자 수동 조작: value = auto · on · off"""
        f = self.farms[fid]
        with self.lock:
            man = f["manual"]
            if value == "auto":
                man.pop(device, None)
                if f["temp_c"] is None:
                    f[device] = UNKNOWN                    # 센서값이 온 적 없으면 자동으로 정할 수 없음
            else:
                man[device] = ON if value == "on" else OFF
                other = {"ac": "heater", "heater": "ac"}.get(device)
                if value == "on" and man.get(other) == ON:
                    del man[other]                         # 반대쪽을 수동으로 켜 둔 것은 풀림 (자동으로)
            self._decide(f)
            state = {k: f[k] for k in DEVICES}
        name, on, off = DEVICES[device]
        text = f"재배지 {fid} {name} " + ("자동으로" if value == "auto" else f"{on if value == 'on' else off} (수동)") + f" · {who}"
        self._trace("FA", farm=fid, device=device, value=value, user=who, state=state)
        self._say("STATUS", text, {"reason": "farm_manual", "farm_id": fid, "device": device, "value": value})

    def display(self):
        """FD 로 보낼 것: [(farm_id, roof, ac, heater)] — 센서가 끊기면 자동인 것은 모름(?), 수동은 그대로"""
        now = time.monotonic()
        with self.lock:
            out = []
            for i, f in self.farms.items():
                on = f["seen"] is not None and now - f["seen"] <= OFFLINE_S
                out.append((i, *(f[k] if on or k in f["manual"] else UNKNOWN for k in DEVICES)))
            return out

    def check_offline(self):
        """1초마다: 끊긴 재배지를 한 번 알림"""
        now = time.monotonic()
        lost = []
        with self.lock:
            for i, f in self.farms.items():
                if f["seen"] is not None and now - f["seen"] > OFFLINE_S and not f.get("lost"):
                    f["lost"] = True
                    lost.append(i)
                elif f["seen"] is not None and now - f["seen"] <= OFFLINE_S:
                    f.pop("lost", None)
        for i in lost:
            self._say("ALERT", f"재배지 {i} 센서 끊김", {"reason": "farm_offline", "farm_id": i})

    # ---------- CCTV ----------
    def _cctv_loop(self):
        while True:
            try:
                self._cctv_read()
            except sqlite3.Error:
                pass                        # 아직 표가 없음 (cctv_events.py 를 안 켰거나 탐지가 없음)
            time.sleep(1.0)

    def _cctv_read(self):
        db = sqlite3.connect(f"file:{self.db_path}?mode=ro", uri=True, timeout=2)
        try:
            if self.cctv_after is None:
                self.cctv_after = db.execute("SELECT COALESCE(MAX(event_no), 0) FROM CctvEvent").fetchone()[0]
                print(f"CCTV 탐지 읽기 시작 (지금까지 {self.cctv_after}건은 알리지 않음)", flush=True)
                return
            rows = db.execute("SELECT event_no, camera_id, object_class, confidence, zone_id, detected_at, event_id, detail, image IS NOT NULL "
                              "FROM CctvEvent WHERE event_no > ? ORDER BY event_no LIMIT 50", (self.cctv_after,)).fetchall()
        finally:
            db.close()
        for no, cam, obj, conf, zone, at, eid, detail, has_img in rows:
            self.cctv_after = no
            where = f" · {zone}" if zone else ""
            text = f"CCTV {cam} {OBJ.get(obj, obj)} 감지 ({conf * 100:.0f}%{where})"
            try:
                d = json.loads(detail or "{}")
            except ValueError:
                d = {}
            img = None if has_img else self._photo(cam, d.get("bbox"), d.get("frame_size"))
            self._mark(no, img)
            got = bool(has_img or img)
            self._trace("CCTV", camera=cam, object=obj, confidence=conf, zone=zone, detected_at=at, event_no=no, event_id=eid,
                        image="cctv" if has_img else ("fm" if img else None))
            self._say("ALERT", text + ("" if got else " · 사진 없음 (CCTV 영상이 안 옴)"),
                      {"reason": "cctv", "camera_id": cam, "object": obj, "confidence": conf, "zone_id": zone, "detected_at": at,
                       "event_id": eid, "event_no": no, "image": got})

    def _photo(self, cam, bbox, size):
        """관제가 받은 CCTV 영상의 마지막 장면 (탐지 상자를 빨갛게, 가로 최대 960) → JPEG 또는 None (영상이 안 오고 있음)"""
        got = self.cams.get("cctv", cam) if self.cams else None
        if not got or got[2] > PHOTO_MAX_AGE:
            return None
        jpeg = got[0]
        try:
            from PIL import Image, ImageDraw
            im = Image.open(io.BytesIO(jpeg)).convert("RGB")
            if isinstance(bbox, list) and len(bbox) == 4 and isinstance(size, list) and len(size) == 2 and size[0] and size[1]:
                sx, sy = im.width / size[0], im.height / size[1]   # CCTV 가 잰 크기 → 받은 사진 크기
                x0, y0, x1, y1 = bbox
                ImageDraw.Draw(im).rectangle([x0 * sx, y0 * sy, x1 * sx, y1 * sy], outline=(255, 40, 40), width=max(2, im.width // 200))
            if im.width > 960:
                im = im.resize((960, round(im.height * 960 / im.width)))
            buf = io.BytesIO(); im.save(buf, "JPEG", quality=85); jpeg = buf.getvalue()
        except Exception:
            pass                                                   # 상자를 못 그려도 원본은 저장
        return jpeg

    def _mark(self, no, img):
        """알린 시각 + (CCTV 사진이 아직 없으면) 관제 영상 장면. CCTV 사진이 나중에 오면 cctv_events.py 가 바꿈"""
        now = time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(time.time() + 9 * 3600))
        try:
            with sqlite3.connect(self.db_path, timeout=5) as db:
                db.execute("UPDATE CctvEvent SET alerted_at = ? WHERE event_no = ?", (now, no))
                if img:
                    db.execute("UPDATE CctvEvent SET image = ?, image_source = 'fm' WHERE event_no = ? AND image IS NULL",
                               (sqlite3.Binary(img), no))
        except sqlite3.Error as e:
            print(f"CctvEvent 저장 실패: {e}", flush=True)

    # ---------- CCTV 기록 보기 (관리자 화면) ----------
    def alert_list(self, limit=50, before=None, camera_id=None):
        with sqlite3.connect(f"file:{self.db_path}?mode=ro", uri=True, timeout=2) as db:
            rows = db.execute("SELECT event_no, camera_id, object_class, confidence, zone_id, detected_at, received_at, alerted_at, "
                              "image IS NOT NULL, image_source FROM CctvEvent WHERE (? IS NULL OR event_no < ?) AND (? IS NULL OR camera_id = ?) "
                              "ORDER BY event_no DESC LIMIT ?", (before, before, camera_id, camera_id, limit + 1)).fetchall()
        keys = ("event_no", "camera_id", "object", "confidence", "zone_id", "detected_at", "received_at", "alerted_at", "image", "image_source")
        out = [dict(zip(keys, r)) for r in rows]
        for d in out:
            d["image"] = bool(d["image"])
            d["name"] = OBJ.get(d["object"], d["object"])
            d["message"] = f"CCTV {d['camera_id']} {d['name']} 감지 ({d['confidence'] * 100:.0f}%" + (f" · {d['zone_id']}" if d["zone_id"] else "") + ")"
        return {"events": out[:limit], "next_before": out[limit - 1]["event_no"] if len(out) > limit else None}

    def alert_image(self, no):
        """사진 바이트 또는 None"""
        with sqlite3.connect(f"file:{self.db_path}?mode=ro", uri=True, timeout=2) as db:
            row = db.execute("SELECT image FROM CctvEvent WHERE event_no = ?", (no,)).fetchone()
        return bytes(row[0]) if row and row[0] else None

    def _trace(self, what, **d):
        m = self.m
        if m is not None:
            with m.lock:
                m._trace(what, **d)

    def _say(self, kind, text, data):
        print(f"{time.strftime('%H:%M:%S')} {text}", flush=True)
        m = self.m
        if m is not None:
            with m.lock:
                m._event(kind, text, None, None, data)
