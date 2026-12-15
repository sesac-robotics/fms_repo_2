"""FM 이 주고받은 것을 파일(JSONL)과 화면(읽기 쉬운 한 줄)으로 남긴다. 설명 · 점검용."""
from __future__ import annotations

import math

import json
import time

STATE = {"TO_STOP": "상하차지 이동", "TO_POINT": "순찰 포인트 이동", "TO_CALL": "호출지 이동", "TO_CHARGER": "충전소 이동"}
MS_KO = {"ACCEPTED": "받음", "PASSED": "지남", "ARRIVED": "도착", "DONE": "도킹 끝", "FAILED": "실패"}
TYPE = {"load": "상하차", "patrol": "순찰", "follow": "추종"}


def cnt(c) -> str:
    if not c:
        return "없음"
    return " · ".join(f"{n} {c[k]}" for k, n in (("fruits", "전체"), ("ripe", "완숙"), ("half_ripe", "반숙"), ("unripe", "미숙")) if k in c)


def _where(d):
    """좌표 (x, y, 방향) · 노드 · 집 충전소 위인지"""
    on = d["home_cm"] <= d["home_r_cm"]
    return (f"좌표 ({d['at'][0]:.2f}, {d['at'][1]:.2f}, {d['yaw_deg']}°) · 노드 {d['node']} ({d['node_cm']} cm) · "
            f"집 {d['home']} 까지 {d['home_cm']} cm → " + ("충전소 위 O" if on else "충전소 아님 X"))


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
        "PASS": lambda: f"{r} → FM  {'로봇 알림' if d.get('by') == 'robot' else '위치로 확인'}: {d['node']} 지남",
        "MS": lambda: f"{r} → FM  MS #{d['no']} {MS_KO.get(d['state'], d['state'])} {d['node']}{' ' + d['message'] if d.get('message') else ''}",
        "MK": lambda: f"FM → {r}  MK #{d['no']} 도킹 {d['direction']} {d['slot']}" + (f" ({' → '.join(d['via'])} 거쳐)" if d.get('via') else ""),
        "MAPF": lambda: (f"FM         MAPF 계획 ({d.get('ms')} ms): " + " · ".join(f"mate{k} {' → '.join(v)}" for k, v in d.get('plan', {}).items())
                         if d.get('ok') else f"FM         MAPF 계획 실패 ({d.get('why')}) → 예약 방식으로")
                         + (f"  [예약 방식: {', '.join(f'mate{x}' for x in d['solo'])} (목적지에 다른 로봇)]" if d.get('solo') else ""),
        "MK_OK": lambda: f"{r} → FM  MK #{d['no']} 도킹 완료",
        "MK_FAIL": lambda: f"{r} → FM  MK #{d['no']} 도킹 실패 {d['message']}",
        "MD": lambda: f"FM → {r}  MD LCD '{d['text']}'",
        "MF": lambda: f"FM → {r}  MF 추종 {d['action']} ({d['reason']}) {d['person'] or ''}",
        "HEARD": lambda: f"{r} → FM  {d['kind']} 처음 받음 {d['data']}",
        "ME": lambda: f"{r} → FM  ME 이벤트 {d['event']} (배터리 {d['battery']}%)",
        "WRONG_SLOT": lambda: f"FM   !!   {r} {d['want']} 대신 {d['real']} 칸에 들어가 있음 (로봇 좌표 {d['at']}, {d['yaw_deg']}°) → {d['real']} 로 봄",
        "READY_AT": lambda: f"FM         {r} 준비됨: {_where(d)}",
        "START": lambda: f"FM         {r} 충전소 밖에서 시작 → {_where(d)}",
        "MOVED": lambda: f"FM         {r} 위치가 바뀜 ({d['old']} 에서 벗어남) → {_where(d)}",
        "MA_SKIP": lambda: f"FM         {r} 이미 위치를 잡음 ({d['x']}, {d['y']}) · {d['home']} 이 아님 → 초기 위치(MA) 안 보냄",
        "MA": lambda: f"FM → {r}  MA 위치 알려 줌 = {d.get('home', '?')} ({d['x']}, {d['y']}, {round(math.degrees(d['yaw']))}°)"
                      + (f" · 이유: {d['why']}" if d.get('why') else "") + (f" · 로봇이 알던 위치 {d['was']}" if d.get('was') else ""),
        "RETRY": lambda: f"FM         {r} {d['why']} 실패 → {d['sec']:.0f}초 뒤 다시 ({d['n']}{'/' + str(d['max']) if d['max'] else '번째'})",
        "STUCK": lambda: f"FM   !!   {r} {d['why']} {d['fails']}번 실패 → 멈춤. 관리자 화면에서 확인 뒤 '취소·복귀'",
        "NO_ACK": lambda: f"FM   !!   {r} #{d['no']} {d['sec']:.0f}초 동안 답 없음 (로봇 임무 노드 · 도메인 확인)",
        "WAIT": lambda: f"FM         {r} 기다림: {d['want']} 을(를) mate{d['blocker']} 이(가) 쓰는 중",
        "COUNTS": lambda: f"AI → FM    작업 {d['task']} {r} {d['loc']} 딸기 수 바뀜: {cnt(d['prev'])} → {cnt(d['counts'])}  (AI 원래 값 {d['raw']})",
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
