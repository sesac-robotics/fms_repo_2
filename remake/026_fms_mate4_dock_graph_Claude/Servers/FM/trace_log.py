"""FM 이 주고받은 것을 파일(JSONL)과 화면(읽기 쉬운 한 줄)으로 남긴다. 설명 · 점검용."""
from __future__ import annotations

import json
import time

STATE = {"TO_STOP": "상하차지 이동", "TO_POINT": "순찰 포인트 이동", "TO_CALL": "호출지 이동", "TO_CHARGER": "충전소 이동"}
TYPE = {"load": "상하차", "patrol": "순찰", "follow": "추종"}


def line(d: dict) -> str:
    w, r = d["what"], f"mate{d['robot']}" if d.get("robot") else ""
    return {
        "TK": lambda: f"Web → FM   작업 {d['task']} 요청: {TYPE[d['type']]} ({d['user']}) {' → '.join(d['places'][:4])}{' …' if len(d['places']) > 4 else ''}",
        "TC": lambda: f"Web → FM   작업 {d['task']} 취소",
        "SD": lambda: f"Web → FM   작업 {d['task']} {d['place']} 상하차 완료",
        "FL": lambda: f"Web → FM   작업 {d['task']} 추종 {d['action']}",
        "ASSIGN": lambda: f"FM         작업 {d['task']} → {r} 배정 (첫 지점까지 {d['distance']} m)",
        "PATH": lambda: f"FM         {r} {STATE.get(d['state'], d['state'])} 경로 {d['length']} m: {' → '.join(d['path'])}",
        "MN": lambda: f"FM → {r}  MN #{d['no']} 이동: " + ", ".join(f"{n}({x}, {y}, {yaw} rad)" for n, x, y, yaw in d["poses"]),
        "MN_OK": lambda: f"{r} → FM  MN #{d['no']} 도착  위치 {d['at']}",
        "MN_FAIL": lambda: f"{r} → FM  MN #{d['no']} 실패  위치 {d['at']}",
        "PASS": lambda: f"{r} → FM  위치로 확인: {d['node']} 지남",
        "MK": lambda: f"FM → {r}  MK #{d['no']} 도킹 {d['direction']} {d['slot']}",
        "MK_OK": lambda: f"{r} → FM  MK #{d['no']} 도킹 완료",
        "MK_FAIL": lambda: f"{r} → FM  MK #{d['no']} 도킹 실패 {d['message']}",
        "MD": lambda: f"FM → {r}  MD LCD '{d['text']}'",
        "MF": lambda: f"FM → {r}  MF 추종 {d['action']} ({d['reason']}) {d['person'] or ''}",
        "HEARD": lambda: f"{r} → FM  {d['kind']} 처음 받음 {d['data']}",
        "ME": lambda: f"{r} → FM  ME 이벤트 {d['event']} (배터리 {d['battery']}%)",
        "MA": lambda: f"FM → {r}  MA 초기 위치 ({d['x']}, {d['y']}, {d['yaw']} rad)",
        "WAIT": lambda: f"FM         {r} 기다림: {d['want']} 을(를) mate{d['blocker']} 이(가) 쓰는 중",
        "DEADLOCK": lambda: f"FM         교착 {d['robots']} → mate{d['victim']} {d['how']}: {' → '.join(d['path'])}",
    }.get(w, lambda: w)()


class Trace:
    def __init__(self, path: str | None = None, echo: bool = True):
        self.f = open(path, "a", encoding="utf-8", buffering=1) if path else None
        self.echo = echo

    def __call__(self, d: dict) -> None:
        if self.f:
            self.f.write(json.dumps(d, ensure_ascii=False) + "\n")
        if self.echo:
            print(time.strftime("%H:%M:%S", time.gmtime(d["t"] + 9 * 3600)), line(d), flush=True)
