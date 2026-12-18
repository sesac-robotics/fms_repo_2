#!/usr/bin/env python3
"""
관제(FM) move_cmd 실행기 — ROS 없음 (가짜 로봇으로 시험: python3 move_test.py) (2026-12-09)

FM 은 노드 순서만 보내고(MoveCommand), 로봇이 주행 · 비전 · 도킹을 해서 결과만 알린다(MoveStatus).
  메시지: fms_repo_2 fms 브랜치 Hardware/Mate/farmmate/src/farmmate_msgs/msg/MoveCommand.msg · MoveStatus.msg (3f43c1b)

MoveCommand → 오케스트레이터 구간(orch_core) 으로 바꿔 실행:
  MOVE     nodes 마다 nav. move_config.yaml 의 vision_edges 에 있는 (앞 노드 → 이 노드) 길은
           그 구간 목록(비전 등) 뒤에 nav. 마지막이 아닌 노드를 지나면 PASSED, 마지막에 서면 ARRIVED
           경유/목표 (12-11, nav_through): MoveCommand 에 따로 표시는 없고 위치로 정함 — 마지막 노드 = 목표(섬),
           그 앞 = 경유(지나감). 이어진 Nav2 노드들은 NavigateThroughPoses 한 번으로 묶어 경유 노드에서 서지 않음
           (DOCK_IN 접근 노드도 같음). 비전 길 · 도킹 · 정렬 앞에서는 묶음이 끊김 (거기서는 섬)
  DOCK_IN  접근 노드(nodes[:-1]) nav → slot_id 칸: bays.yaml 에 있으면 bay(칸 앞 nav + dock.py 도킹) → DONE
           모르는 칸(PAD · L 등): unknown_slot = approach_only 면 접근 노드에 선 것으로 DONE (FM 문서 1-6 의 '도킹 기능이 없으면')
           충전 칸(그래프 kinds.charger, 12-11): 접근 노드(CA)에 '밖을 보고' nav → 정렬 → CA 줄을 따라 (앞으로 나갔다가) 후진하며
           좌우를 바로잡아 몸 가운데가 칸 노드 깊이에 (base = 노드 + charger_back 바깥쪽) → DONE
  DOCK_OUT 칸에서 접근 노드 쪽으로(앞/뒤는 지금 방향으로 정함, 12-11) 짧게 → 선반 칸은 접근 노드 nav → DONE
           충전 칸은 접근 노드 자리까지 곧게만 (CA2~CA4 는 벽 옆이라 Nav2 제자리 회전 못 함)
  STOP     하던 구간 멈춤 (상태 보고 없음)
  추종 (12-16, follow_cmd)  FM 이 /<ns>/follow_cmd 를 보내면 '추종 상태' (FollowMode, 아래).
           실제로 따라가는 건 추종 프로그램(person_following_v3 --team-nav2 1)이 팀 Nav2 에 목표를 보내서 함.
           여기서는 추종 동안만 Nav2 값을 추종용(nav2_follow.yaml)으로 바꾸고, 끝나면 들어갈 때 읽어 둔 값으로 되돌림
  실패      FAILED (node = 마지막으로 지난 노드, message = 구간 실패 이유). FM 이 2초 뒤 다시 보냄

지켜 주는 것 (FM 문서 1-5):
  - 새 명령(cmd_no 가 다름)이 오면 앞 명령은 버림. 앞 명령이 Nav2 주행 중이고 새 명령도 MOVE 면 취소하지 않고
    새 목표를 바로 보냄(멈추지 않고 이어서). 그 밖에는 앞 구간을 멈춘 뒤 시작
  - 같은 cmd_no 가 다시 오면 무시. robot_id 가 다르면 무시
  - 보고는 모두 지금 명령의 cmd_no 로
"""
import math
import os

import yaml

import orch_core as core

MOVE, DOCK_IN, DOCK_OUT, STOP = 1, 2, 3, 4
F_START, F_UPDATE, F_PAUSE, F_STOP = 1, 2, 3, 4          # farmmate_msgs/FollowCommand action
F_NAME = {F_START: 'START', F_UPDATE: 'UPDATE', F_PAUSE: 'PAUSE', F_STOP: 'STOP'}
F_REASON = {0: 'NONE', 1: 'LOST', 2: 'PAUSED', 3: 'FOUND', 4: 'RESUMED', 5: 'YIELD'}
TYPE_NAME = {MOVE: 'MOVE', DOCK_IN: 'DOCK_IN', DOCK_OUT: 'DOCK_OUT', STOP: 'STOP'}
ACCEPTED, PASSED, ARRIVED, DONE, FAILED = 1, 2, 3, 4, 5
STATE_NAME = {ACCEPTED: 'ACCEPTED', PASSED: 'PASSED', ARRIVED: 'ARRIVED', DONE: 'DONE', FAILED: 'FAILED'}

DEFAULT_CFG = dict(
    move_continue=False,          # 12-17 (won5 050 D): path 로 이웃 노드로 가는 중 다음 MOVE 가 그 노드를 빼고 오면 그 노드를 앞에 붙여 이어 감
    bays='../dock/bays.yaml',     # 칸 좌표 (이 설정 파일 기준 상대 경로)
    bay_stage=0.20,               # 칸 입구 → 칸 앞 Nav2 목표 거리 (m). 칸마다 slots 에서 바꿈
    slots={},                     # 칸 이름(slot_id) → {bay: bays.yaml 이름, stage: m, out_drive: m}
    unknown_slot='approach_only',  # bays.yaml 에 없는 칸: approach_only (접근 노드까지만 가고 DONE) / fail
    dock_out_drive=0.15,          # DOCK_OUT 때 칸에서 나오는 직진 거리 (m, 장애물 검사 없음, ±0.5)
    nav_timeout=120.0,
    dock_timeout=120.0,
    vision_edges=[],              # [{from: 노드, to: 노드, segments: [구간…], end_nav: true}]
    bay_align=True,               # DOCK_IN: 칸 앞 Nav2 도착 뒤 통로 방향으로 제자리 정렬 (Nav2 yaw 허용 26° → 비스듬히 서면 SLIDE 때 맞은편 칸막이에 걸림, 12-11)
    approach_merge=0.25,          # DOCK_IN: 칸 앞 지점이 마지막 접근 노드에서 이 거리(m) 안이면 접근 노드는 건너뛰고 칸 앞으로 바로
    graph=None,                   # FM 그래프 (robot_graph.json). 켠 직후 '지금 노드'를 모를 때 가장 가까운 노드로 (start_node_radius 안)
    start_node_radius=0.15,
    # 충전 칸 (12-11). 그래프 slots 의 칸 노드 = 도킹했을 때 로봇 '몸 가운데' (그래프 _comment_slots)
    charger_slots=None,           # 충전 칸 이름 목록. None 이면 그래프 kinds.charger
    charger_back=0.040,           # 칸 노드 → 도킹했을 때 base 거리 (m). 12-11 은 몸 가운데라 보고 0.065 →
                                  #   12-14 손으로 꽂아 둔 로봇 4번(mate1 C1 · mate2 C2) AMCL 평균이 노드에서 0.040 → 2.5cm 덜 들어가던 것 고침
    charger_back_slots={},        # 칸 → charger_back 덮어쓰기 (C3 · C4 는 12-14 실측 없음)
    charger_max_lat=0.05,         # 곧게 후진할 때 칸 노드가 방향 줄에서 옆으로 이만큼 넘게 벗어나면 FAIL (칸 안 여유 1.3~2.4cm + CA 줄 3cm)
    charger_max_yaw=8.0,          # 후진 시작 때 방향 허용 (도)
    charger_line_len=0.30,        # 칸 줄을 따라 후진하는 최소 거리 (m). CA 가 더 가까우면 먼저 앞으로 나감 (C1·C2 24cm, C3 14cm, C4 11cm) (12-11)
    charger_line_k=15.0,          # 좌우 바로잡기 세기: 줄에서 1cm 벗어나면 atan(0.15) ≈ 8.5° (max_ang 로 자름)
    charger_line_max_ang=8.0,     # 바로잡을 때 줄에서 틀 수 있는 최대 각 (도). 지도 계산: CA ±3cm 에서 시작해도 C1~C4 벽까지 1.7cm 이상
    charger_turn={},              # 칸 → 접근 노드에서 제자리 정렬 허용 각도(도). 없으면 charger_turn_default (map 이 없을 때만 씀)
    map=None,                     # 지도 yaml (config 폴더 기준). 있으면 충전 칸 앞 정렬이 지도 장애물로 돌 자리를 직접 확인 (12-14):
                                  #   제자리로 여유 charger_room_margin 이 안 되면 지금 방향으로 앞으로(5 ~ 20cm) 빼서 돎
    charger_room_margin=0.010,    # 돌 때 몸과 벽 사이 최소 여유 (m). 예전 ±10° 한도도 여유 1cm 기준
    charger_room_steps=(0.05, 0.10, 0.15, 0.20),
    charger_mode='lidar',         # 칸 안으로: lidar = 충전 칸 V 를 라이다로 보고 후진 도킹 (12-14, cdock 노드 필요)
                                  #   / map = 지도(AMCL) 위 CA 줄을 따라 후진 (12-11 ~ 12-14 오전)
    charger_v_start=0.48,         # lidar: V 도킹 시작 거리 (라이다 → V 꼭짓점, m). 12-07 실물 park 3/3 이 42 ~ 56cm 출발
    charger_v_dstop=0.202,        # lidar: 도킹 노드 --d-stop(launch charger_stop) 과 같게 (m). V 시작 자리 계산에만 씀
    charger_dock_timeout=60.0,
    charger_fwd_max_lat=0.08,     # 줄 따라 앞으로 시작 때 허용 옆 거리 (m). 앞으로 빼서 돌면 옆으로 몇 cm 밀림 → 앞으로 가며 바로잡음
    charger_turn_default=10.0,    # CA2~CA4 는 오른쪽 벽까지 10cm → ±10° 까지만 회전 여유 1cm 넘음 (지도 계산)
    charger_out_max=0.30,         # DOCK_OUT 충전 칸 → 접근 노드 최대 거리 (C4 → CA4 18.6cm)
    drive_mode='nav',             # 12-16: nav = Nav2 NavigateToPose/ThroughPoses (예전) / path = 그래프 노드를 이은 경로(모퉁이 호)를
                                  #   FollowPath 로 (won5 041 실주행 방식, path_plan.py). map 이 있어야 모퉁이 반지름 · 몸 검사를 함
    path_arc_fit=True,            # path: 모퉁이마다 지도로 반지름 고르기 (false = 18cm 호)
    path_turn_deg=30.0,           # path: 첫 방향이 이보다 크게 다르면 먼저 제자리 회전 (지도에서 돌 자리가 될 때만)
    path_turn_w=0.2,              # path: 그 회전 속도 (rad/s)
    path_end_tol=0.14,            # path: 경로 끝을 살짝 지나 이 거리 안이면 도착
    path_turn_check=True,         # path: 돈 뒤 라이다로 방향 확인 · 8° 넘게 틀리면 AMCL 방향 고치고 다시 돎 (map 필요, 041 mate4 미끄러짐)
    path_controller='FollowPathGraph',  # path: Nav2 controller_server 의 앞으로 전용 RPP (nav2_basket.yaml, allow_reversing false)
    path_footprint=None,          # path: 몸 꼭짓점 [[x, y], …] base 기준 (지도 검사 · 제자리 회전 가능 판단). 없으면 바구니형
                                  #   (앞 4 · 뒤 17 · 반폭 5.6cm, 041). 바구니 없는 로봇은 [[0.04, 0.056], [0.04, -0.056], [-0.075, -0.056], [-0.075, 0.056]]
    path_rev_exit=True,           # path: 충전 칸 앞(CA)에서 출발 때 제자리 회전이 안 되면 후진 호로 다음 노드까지 (바구니형 CA3 → R5, CA4 → R6)
    path_fwd_exit=True,           # path: 위 후진 호 전에 '조금(≤20°) 돌고 앞으로 휘어 나가기' 를 먼저 찾음 (12-18, 바구니형 C2 → CA2 → N1).
                                  #   첫 방향이 75° 넘는 CA3 → R5 · CA4 → R6 은 그대로 후진 호. path_rev_exit 가 켜진 로봇만
    path_fwd_exit_clear=0.007,    # path: 앞으로 나가는 길의 벽 여유 최소 (m). 모자라면 후진 호. 시뮬(fwd_exit_sim): 이 값에서 실제 여유 최소 1.1cm
    path_turn_guard=True,         # path: 제자리 회전 중 라이다로 몸이 쓸고 갈 자리를 봐서 물체가 있으면 서서 기다림 (12-16 jiu, 지도만 보던 것 보완)
    path_back_out=True,           # path: 좁은 줄 막다른 곳에서 가야 할 방향이 뒤쪽(120° 넘게)이고 돌 자리가 없으면 줄을 따라 후진해
                                  #   돌 수 있는 첫 노드까지 → 거기서 돌아 앞으로 (12-16 mate4 F1W → F1E, 2.5초마다 FAILED 반복)
    path_reroute=True,            # path: 돌 자리가 없어 그 방향으로 못 가면, 앞으로 갈 수 있는 이웃 노드를 FAILED 'REROUTE at=… fwd=…' 로
                                  #   관제에 알리고 서 있음 (12-16 사용자). 관제가 그 노드로 길을 다시 줘야 함 (README_followpath 7절)
    path_obstacle_stop=True,      # path: obstacle_stop 이 false 여도 그래프 경로 앞을 라이다로 보고 섬 (비켜 가기는 obstacle_avoid).
                                  #   FollowPathGraph 는 Nav2 충돌 검사를 끔 (좁은 F 줄에서 '앞에 충돌' 오판, 12-16 mate4) → 이 감시가 대신
    path_track_giveup=8.0,        # path: 라이다 감시가 '경로 위치 미확인' 으로 이만큼 세우면 FAILED (FM 이 다시 보냄)
    nav_through=True,             # 경유 노드는 서지 않고 지나감 (NavigateThroughPoses, BT RemovePassedGoals radius 0.15). false = 노드마다 섬 (예전)
    bay_undock=True,              # DOCK_OUT 선반 칸 (bays 에 있는 칸): 도킹 노드가 '칸에서 나오기' (곧게 나와 라이다로 돌 여유 보고 통로 방향으로)
                                  #   → 접근 노드까지 Nav2 (지금 방향 그대로, 10cm 안이면 생략). false = 예전 (짧게 직진 → Nav2)
    bay_nav_near_keep=0.15,       # 칸 앞 Nav2: 목표가 15cm 안이면 지금 방향 쪽으로 (12-15, 돌아 나가지 않게)
    bay_nav_done_xy=0.05,         # 칸 앞 Nav2: 5cm · 20° 안에 0.5초 있으면 끝 → 정렬 · 도킹이 맞춤 (12-15, 40초 꼼지락)
    bay_nav_done_yaw=20.0,
    bay_flip_on_block=True,       # 도킹이 '옆 칸 로봇 → 이 방향에서는 못 돎' 으로 실패하면 다음 DOCK_IN 은 반대 방향으로 칸 앞에 섬 (12-15)
    bay_block_ttl=600.0,          # 그 기억 유지 (s)
    # 라이다 정지 · 비켜 가기 (12-16). 모든 FM 이동(MOVE · DOCK_IN 접근 · DOCK_OUT 뒤) Nav2 구간에 적용.
    #   map(위 항목) 이 있어야 함 — 지도에 없는 라이다 점만 장애물. 비켜 가기는 비전 노드
    #   (path_follow_onboard.py --lidar-guard --avoid-planner --cmd-topic /<ns>/cmd_vel …) 가 떠 있어야 함
    obstacle_stop=False,          # 경로 앞(25cm, 몸 폭 +2cm)에 지도에 없는 점 → Nav2 취소하고 섬, 0.8초 비면 다시 감
    obstacle_avoid=False,         # obstacle_wait 초 지나도 막혀 있으면 비전으로 비켜 가기 → 끝나면 Nav2 다시
    obstacle_wait=2.0,
    obstacle_timeout=30.0,        # 이만큼 못 가면 FAILED (FM 이 다시 보냄)
    avoid_tries=2,
    avoid_timeout=45.0,
    avoid_min_left=0.30,          # 목표까지 이보다 가까우면 비켜 가지 않고 기다림
    # 비켜 가기 끝은 로봇(오케스트레이터)이 판단 (12-16 044, 025 온보드 주행은 DONE 을 안 보냄). 몸 뒤끝 = footprint · body 의 뒤
    avoid_pass_margin=0.05,       # 몸 뒤끝이 장애물 점을 이만큼 지나야 '지남'
    avoid_clear_m=0.30,           # 장애물 위치를 모를 때는 이만큼 가면 '지남'
    avoid_back_lat=0.05,          # 경로선에서 옆 이 안 (m)
    avoid_back_deg=15.0,          #   · 방향 이 안 (도) 이어야 경로 다시
    avoid_go_hold=0.5,            # 비전 상태 GO (앞이 빈 길) 가 이만큼 이어져야
    avoid_max_m=1.5,              # 경로 따라 이보다 더 가면 비켜 가기 실패
    avoid_end_left=0.30,          # 지난 뒤 목표까지 이만큼 안이면 비전 끄고 경로로 (12-16 F2: 줄 끝 벽까지 가서 섬)
    avoid_side_ok=True,           # 지났고 GO · 경로와 나란하면(avoid_side_deg 안) 옆으로 떨어져 있어도 넘김 → 나란히 가다 천천히 합류
    avoid_side_deg=6.0,
    avoid_merge_swing=0.01,       # 합류 때 바구니 끝이 벽 쪽으로 쓸리는 양 (m) → 합류 길이 (옆 6.8cm 면 약 73cm)
    avoid_keep_on_move=True,      # 비켜 가는 중에 새 MOVE 가 오면 끊지 않고 새 구간이 이어받음 (12-16 F1: 끊겨 약 3초 멈칫)
    footprint=(0.055, -0.177, 0.055),   # 감시 몸 (앞, 뒤, 반폭) m — 바구니 포함
    body=None,                    # 12-16 jiu: 몸 꼭짓점 [[x, y], …] base 기준 하나로 — 주면 footprint(라이다 감시) · path_footprint(경로 지도 검사 ·
                                  #   제자리 회전) 둘 다 이 값. 없으면 예전처럼 따로 (감시 = footprint 네모, 경로 = path_footprint 또는 바구니형 041)
    obstacle_resume_hold=1.5,     # 12-16 jiu: 라이다로 섰다 다시 간 뒤 이만큼(초) 다시 안 서야 FM 에 RESUME (0.8초 비면 다시 가므로 깜빡임 방지)
    obstacle_fixtures='chargers',       # 지도에 없는 고정 설비 [[x, y, r], …] (원 안 차체 뒤쪽 점 무시).
                                        #   chargers = 그래프 충전 칸 노드마다 r 0.25 (V 팔, won5 026 현장)
    # 추종값은 YAML에서 읽는다. 바꾸기 전 팀 값을 읽어 두고 종료 시 복원한다.
    follow_nav2={},
    follow_nav2_file='nav2_follow.yaml',  # move_config.yaml 기준 상대 경로
    follow_param_timeout=3.0,     # Nav2 파라미터 서비스 응답 기다림 (s). 넘으면 그 노드는 못 바꾼 것으로 / 못 되돌린 것으로 기록
    follow_idle_s=0.0,            # follow_cmd 가 이만큼 안 오면 추종 끝으로 보고 되돌림 (0 = 끔. FM 의 작업자 멈춤은 몇 분일 수 있음)
    undock_face='came',           # 칸에서 나와 통로의 어느 쪽을 보고 설지 (12-14 mate1: 남쪽을 보고 서서 북쪽 G1 으로 못 감)
                                  #   came = 들어올 때 접근 노드 바로 앞 노드 쪽 (모르면 그래프 aisles 입구 쪽) / none = 예전 (도킹 노드 기본)
)


def load_follow_nav2(path):
    """추종 YAML의 Nav2 파라미터만 읽는다. 충돌 감시 설정은 제외한다."""
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    try:
        c = data['/**/controller_server']['ros__parameters']
        s = data['/**/velocity_smoother']['ros__parameters']
        linear = float(c['FollowPath']['desired_linear_vel'])
        yaw = float(c['general_goal_checker']['yaw_goal_tolerance'])
        xy = c['general_goal_checker'].get('xy_goal_tolerance')     # 12-17: 있으면 같이 바꿈 (PURSUE 3 cm)
        xy = None if xy is None else float(xy)
        if xy is not None and not (math.isfinite(xy) and xy > 0):
            raise ValueError('xy_goal_tolerance 가 올바르지 않습니다')
        maximum = [float(x) for x in s['max_velocity']]
        minimum = [float(x) for x in s['min_velocity']]
        if (len(maximum) != 3 or len(minimum) != 3 or
                not all(math.isfinite(x) for x in [linear, yaw, *maximum, *minimum]) or
                linear <= 0 or yaw <= 0 or any(lo > hi for lo, hi in zip(minimum, maximum))):
            raise ValueError('속도·방향 허용값이 올바르지 않습니다')
    except (KeyError, TypeError, ValueError) as e:
        raise ValueError(f'추종 Nav2 설정 {path}: {e}') from e
    ctl = {'FollowPath.desired_linear_vel': linear, 'general_goal_checker.yaw_goal_tolerance': yaw}
    if xy is not None:
        ctl['general_goal_checker.xy_goal_tolerance'] = xy
    return {'controller_server': ctl,
            'velocity_smoother': {'max_velocity': maximum, 'min_velocity': minimum}}


def load_config(path):
    """move_config.yaml → (cfg, bays). bays 파일은 설정 파일 기준 상대 경로"""
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    unknown = set(data) - set(DEFAULT_CFG)
    if unknown:
        raise ValueError(f'{path}: 모르는 항목 {sorted(unknown)} — 가능한 항목 {sorted(DEFAULT_CFG)}')
    cfg = dict(DEFAULT_CFG)
    cfg.update(data)
    # 이전 설정의 명시적인 follow_nav2는 그대로 존중한다.
    if 'follow_nav2' in data and 'follow_nav2_file' not in data:
        cfg['follow_nav2_file'] = None
    if cfg.get('follow_nav2_file'):
        follow_file = os.path.expanduser(str(cfg['follow_nav2_file']))
        if not os.path.isabs(follow_file):
            follow_file = os.path.join(os.path.dirname(os.path.abspath(path)), follow_file)
        cfg['follow_nav2_file'] = os.path.abspath(follow_file)
        cfg['follow_nav2'] = load_follow_nav2(cfg['follow_nav2_file'])
    cfg['slots'] = {str(k): dict(v or {}) for k, v in (cfg['slots'] or {}).items()}
    edges = {}
    for i, e in enumerate(cfg['vision_edges'] or []):
        if not e.get('from') or not e.get('to') or not e.get('segments'):
            raise ValueError(f'vision_edges {i + 1}번: from, to, segments 가 필요함')
        core.build_segments(e['segments'])          # 구간 오타는 켤 때 바로 에러
        edges[(str(e['from']), str(e['to']))] = dict(segments=list(e['segments']), end_nav=bool(e.get('end_nav', True)))
    cfg['vision_edges'] = edges
    cfg['graph_nodes'], cfg['graph_slots'], chargers = {}, {}, []
    cfg['graph_adj'], cfg['graph_entry'] = {}, {}
    if cfg['graph']:
        gp = os.path.join(os.path.dirname(os.path.abspath(path)), os.path.expanduser(str(cfg['graph'])))
        import json
        with open(gp, encoding='utf-8') as f:
            g = json.load(f)
        cfg['graph_nodes'] = {str(k): (float(v[0]), float(v[1])) for k, v in g['nodes'].items()}
        cfg['graph_slots'] = {str(k): dict(v) for k, v in (g.get('slots') or {}).items()}
        chargers = list((g.get('kinds') or {}).get('charger') or [])
        for a, b in g.get('edges') or []:
            cfg['graph_adj'].setdefault(str(a), set()).add(str(b))
            cfg['graph_adj'].setdefault(str(b), set()).add(str(a))
        for ai in (g.get('aisles') or {}).values():         # 통로 노드 → 입구 노드 (통로 edges 중 통로 밖 끝)
            inside = {str(n) for n in ai.get('nodes') or []}
            ent = [str(n) for e in ai.get('edges') or [] for n in e if str(n) not in inside]
            if ent:
                for n in inside:
                    cfg['graph_entry'][n] = ent[0]
    cfg['map_pts'] = []
    if cfg.get('map'):
        mp = os.path.join(os.path.dirname(os.path.abspath(path)), os.path.expanduser(str(cfg['map'])))
        cfg['map_pts'] = load_map_points(mp)
    if cfg['charger_slots'] is not None:
        chargers = list(cfg['charger_slots'])
    cfg['chargers'] = {}
    for c in chargers:
        sl = cfg['graph_slots'].get(str(c))
        if not sl or sl.get('approach') not in cfg['graph_nodes']:
            raise ValueError(f'충전 칸 {c}: 그래프 slots 에 approach 가 없음')
        cfg['chargers'][str(c)] = charger_geom(cfg, str(c))
    cfg['map_path'] = None
    if cfg.get('map'):
        cfg['map_path'] = os.path.join(os.path.dirname(os.path.abspath(path)), os.path.expanduser(str(cfg['map'])))
    if cfg.get('body'):
        from path_plan import body_corners
        body = [list(q) for q in body_corners(cfg['body'])]
        if len(body) == 3 and all(isinstance(v, (int, float)) for v in cfg['body']):
            raise ValueError('body 는 꼭짓점 [[x, y], …] 로 (네모 (앞, 뒤, 반폭) 는 footprint)')
        cfg['footprint'], cfg['path_footprint'] = body, body
    if cfg.get('drive_mode') not in ('nav', 'path'):
        raise ValueError(f"drive_mode {cfg.get('drive_mode')!r}: nav 또는 path")
    if cfg.get('obstacle_stop') and not cfg['map_path']:
        raise ValueError('obstacle_stop: true 는 map (지도 yaml) 이 필요')
    fx = cfg.get('obstacle_fixtures')
    if fx == 'chargers':     # 충전 칸 노드 (그래프 nodes 에 칸 이름이 있을 때)
        fx = [(*cfg['graph_nodes'][c], 0.25) for c in cfg['chargers'] if c in cfg['graph_nodes']]
    cfg['obstacle_fixtures'] = [tuple(float(v) for v in f) for f in (fx or [])]
    bays = None
    if cfg['bays']:
        bp = os.path.join(os.path.dirname(os.path.abspath(path)), os.path.expanduser(str(cfg['bays'])))
        if not os.path.exists(bp):
            raise ValueError(f'bays 파일 없음: {bp}')
        bays = core.load_bays(bp)
    return cfg, bays


def load_map_points(yaml_path):
    """지도 (yaml + P5 pgm) → 막힌 칸 가운데 점 [(x, y)] (m)"""
    with open(yaml_path, encoding='utf-8') as f:
        m = yaml.safe_load(f)
    img = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), m['image'])
    with open(img, 'rb') as f:
        data = f.read()
    toks, i = [], 0
    while len(toks) < 4:                                    # P5, 너비, 높이, 최댓값 (# 주석 건너뜀)
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b'#':
            while data[i:i + 1] not in (b'\n', b''):
                i += 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        toks.append(data[i:j])
        i = j
    if toks[0] != b'P5':
        raise ValueError(f'지도 {img}: P5 pgm 만 읽음')
    w, h, mx = int(toks[1]), int(toks[2]), int(toks[3])
    px = data[i + 1:i + 1 + w * h]
    res = float(m['resolution'])
    ox, oy = float(m['origin'][0]), float(m['origin'][1])
    neg = int(m.get('negate', 0))
    occ = float(m.get('occupied_thresh', 0.65))
    pts = []
    for r in range(h):
        row = px[r * w:(r + 1) * w]
        for c in range(w):
            v = row[c] / mx
            if (v if neg else 1.0 - v) > occ:
                pts.append((round(ox + (c + 0.5) * res, 3), round(oy + (h - 1 - r + 0.5) * res, 3)))
    return pts


def charger_geom(cfg, slot):
    """충전 칸 → dict(approach, out_yaw(rad, 칸에서 접근 노드 쪽 = 도킹했을 때 바라보는 쪽, 90° 단위), target(base x, y))"""
    sl = cfg['graph_slots'][slot]
    ax, ay = cfg['graph_nodes'][sl['approach']]
    cx, cy = float(sl['x']), float(sl['y'])
    out = round(math.atan2(ay - cy, ax - cx) / (math.pi / 2)) * (math.pi / 2)   # 창고 벽이 축에 나란함
    b = float(cfg['charger_back_slots'].get(slot, cfg['charger_back']))
    return dict(approach=sl['approach'], ax=ax, ay=ay, out=out,
                tx=cx + b * math.cos(out), ty=cy + b * math.sin(out))


class Cmd:
    """MoveCommand 를 ROS 없이 담는 것 (yaw 는 rad)"""

    def __init__(self, cmd_no, type, nodes=(), x=(), y=(), yaw=(), slot_id='', robot_id=0):
        self.cmd_no, self.type, self.robot_id = int(cmd_no), int(type), int(robot_id)
        self.nodes = [str(n) for n in nodes]
        self.x, self.y, self.yaw = [float(v) for v in x], [float(v) for v in y], [float(v) for v in yaw]
        self.slot_id = str(slot_id or '')

    @classmethod
    def from_msg(cls, m):
        return cls(m.cmd_no, m.type, m.nodes, m.x, m.y, m.yaw, m.slot_id, m.robot_id)

    def describe(self):
        s = f'#{self.cmd_no} {TYPE_NAME.get(self.type, self.type)} [{", ".join(self.nodes)}]'
        return s + (f' slot={self.slot_id}' if self.slot_id else '')


def _avoid_keys(cfg):
    """비켜 가기 설정 (nav · path 공통). avoid_rear = 몸 뒤끝 (footprint (앞, 뒤, 반폭) 또는 body 꼭짓점)"""
    fp = cfg.get('footprint') or (0.055, -0.177, 0.055)
    if fp and isinstance(fp[0], (list, tuple)):
        rear = -min(float(q[0]) for q in fp)
    else:
        rear = abs(float(fp[1]))
    d = dict(avoid=bool(cfg.get('obstacle_avoid')), avoid_tries=cfg['avoid_tries'],
             avoid_timeout=cfg['avoid_timeout'], avoid_min_left=cfg['avoid_min_left'], avoid_rear=round(rear, 3))
    for k in ('avoid_pass_margin', 'avoid_clear_m', 'avoid_back_lat', 'avoid_back_deg', 'avoid_go_hold', 'avoid_max_m',
              'avoid_end_left', 'avoid_side_deg', 'avoid_merge_swing'):
        if cfg.get(k) is not None:
            d[k] = float(cfg[k])
    if cfg.get('avoid_side_ok') is not None:
        d['avoid_side_ok'] = bool(cfg['avoid_side_ok'])
    return d


def _nav(name, x, y, yaw_rad, cfg, clear):
    d = dict(type='nav', name=name, x=round(x, 4), y=round(y, 4), yaw=round(math.degrees(yaw_rad), 2),
             timeout=cfg['nav_timeout'], clear_costmaps=clear)
    if cfg.get('obstacle_stop'):
        d.update(obstacle=True, obstacle_wait=cfg['obstacle_wait'], obstacle_timeout=cfg['obstacle_timeout'],
                 **_avoid_keys(cfg))
    if cfg.get('nav_through'):
        d['through'] = True
    return d


def _drive(name, x, y, yaw_rad, cfg, clear, prev=None):
    """FM 노드까지 가는 구간: drive_mode path 면 path, 아니면 nav. prev = 출발 노드 (충전 칸 · CA 면 후진 호 허용)"""
    if cfg.get('drive_mode') != 'path':
        return _nav(name, x, y, yaw_rad, cfg, clear)
    d = dict(type='path', name=name, x=round(x, 4), y=round(y, 4), timeout=cfg['nav_timeout'], clear_costmaps=clear,
             map=cfg.get('map_path'), arc_fit=bool(cfg['path_arc_fit']), turn_deg=float(cfg['path_turn_deg']),
             turn_w=float(cfg['path_turn_w']), end_tol=float(cfg['path_end_tol']),
             turn_check=bool(cfg['path_turn_check']), track_giveup=float(cfg['path_track_giveup']),
             controller=str(cfg['path_controller']),
             foot=[list(map(float, q)) for q in cfg['path_footprint']] if cfg.get('path_footprint') else None,
             rev_exit=bool(cfg['path_rev_exit']) and prev is not None and prev in _charger_nodes(cfg),
             fwd_exit=bool(cfg['path_fwd_exit']), fwd_exit_clear=float(cfg['path_fwd_exit_clear']),
             turn_guard=bool(cfg['path_turn_guard']),
             back_out=bool(cfg['path_back_out']), reroute=bool(cfg['path_reroute']),
             graph_nodes=cfg.get('graph_nodes') or None,
             graph_adj={k: sorted(v) for k, v in (cfg.get('graph_adj') or {}).items()} or None)
    if cfg.get('obstacle_stop') or (cfg.get('path_obstacle_stop') and cfg.get('map_path')):
        d.update(obstacle=True, obstacle_wait=cfg['obstacle_wait'], obstacle_timeout=cfg['obstacle_timeout'],
                 **_avoid_keys(cfg))
    return d


def _charger_nodes(cfg):
    """충전 칸과 그 접근 노드(CA) 이름"""
    out = set(cfg.get('chargers', {}))
    for c in cfg.get('chargers', {}):
        ap = cfg.get('graph_slots', {}).get(c, {}).get('approach')
        if ap:
            out.add(ap)
    return out


def merge_path(raw, marks):
    """이어진 path 구간 중 앞 것(PASSED 노드)을 다음 path 의 via 로 합침 → 한 FollowPath 경로로 모퉁이를 서지 않고 돎"""
    out, om = [], []
    for spec, mark in zip(raw, marks):
        prev = out[-1] if out else None
        pm = om[-1] if om else None
        if (prev is not None and spec.get('type') == 'path' and prev.get('type') == 'path'
                and pm is not None and pm[0] == PASSED):
            via = list(prev.get('via') or []) + [dict(name=pm[1], x=prev['x'], y=prev['y'])]
            spec = dict(spec, via=via, clear_costmaps=bool(prev['clear_costmaps']), rev_exit=bool(prev.get('rev_exit')),
                        timeout=float(prev['timeout']) + float(spec['timeout']))
            out[-1], om[-1] = spec, mark
            continue
        out.append(spec)
        om.append(mark)
    return out, om


def merge_through(raw, marks):
    """이어진 FM 노드 nav (through) 중 앞 것(PASSED 노드)을 다음 nav 의 via(경유 지점) 로 합침 (12-11).
    합친 nav 의 보고 표시는 마지막 노드 것. 경유 노드 PASSED 는 MoveRunner 가 Nav2 피드백으로 보냄"""
    out, om = [], []
    for spec, mark in zip(raw, marks):
        prev = out[-1] if out else None
        pm = om[-1] if om else None
        if (prev is not None and spec.get('type') == 'nav' and spec.get('through') and prev.get('type') == 'nav'
                and prev.get('through') and pm is not None and pm[0] == PASSED):
            via = list(prev.get('via') or []) + [dict(name=pm[1], x=prev['x'], y=prev['y'], yaw=prev['yaw'])]
            spec = dict(spec, via=via, clear_costmaps=bool(prev['clear_costmaps'] or spec['clear_costmaps']),
                        timeout=float(prev['timeout']) + float(spec['timeout']))
            out[-1], om[-1] = spec, mark
            continue
        out.append(spec)
        om.append(mark)
    return out, om


def fill_skipped(cmd, cfg, last_node):
    """path 모드: 이어진 두 노드가 그래프에서 이웃이 아니면 사이 노드(최대 2개)를 로봇 그래프로 채움 (12-16).
    관제가 모퉁이 노드를 빼고 보내면(FM_SKIP_CORNER, 기본 켜짐) 앞뒤 노드를 곧게 이어 모퉁이를 질러가게 됨
    (예: CA2 → R4 가 N3 를 건너 대각선). 채운 노드도 PASSED 를 보냄 — 관제 node_passed 는 그 노드가 구간 안이면 받음.
    반환: 새 Cmd (채운 게 없으면 그대로). 채운 노드는 cmd.filled 에 이름으로"""
    nodes, adj = cfg.get('graph_nodes') or {}, cfg.get('graph_adj') or {}
    if not nodes or not adj:
        return cmd
    out_n, out_x, out_y, out_w, filled = [], [], [], [], []
    prev = last_node
    for i, n in enumerate(cmd.nodes):
        if prev in nodes and n in nodes and prev != n and n not in adj.get(prev, ()):
            # 너비 우선으로 prev → n (3간선까지)
            seen, layer, found = {prev: None}, [prev], None
            for _ in range(3):
                nxt = []
                for u in layer:
                    for v in (sorted(adj.get(u, ())) if cfg.get('move_continue') else adj.get(u, ())):   # 12-17: 켜면 늘 같은 사이 노드
                        if v in nodes and v not in seen:
                            seen[v] = u
                            nxt.append(v)
                if n in seen:
                    found = n
                    break
                layer = nxt
            if found:
                mid, u = [], seen[n]
                while u is not None and u != prev:
                    mid.append(u)
                    u = seen[u]
                for m in reversed(mid):
                    k = len(out_n)
                    px, py = (out_x[-1], out_y[-1]) if out_n else (nodes[prev][0], nodes[prev][1])
                    mx, my = nodes[m]
                    out_n.append(m)
                    out_x.append(float(mx))
                    out_y.append(float(my))
                    out_w.append(math.atan2(my - py, mx - px))
                    filled.append(m)
        out_n.append(n)
        out_x.append(cmd.x[i])
        out_y.append(cmd.y[i])
        out_w.append(cmd.yaw[i])
        prev = n
    if not filled:
        return cmd
    c = Cmd(cmd.cmd_no, cmd.type, out_n, out_x, out_y, out_w, cmd.slot_id, cmd.robot_id)
    c.filled = filled
    return c


def undock_heading(cfg, approach, came_from=None):
    """칸에서 나와 볼 지도 방향(도) — 접근 노드에서 이웃 노드 쪽. came_from(들어올 때 접근 노드 앞 노드)이 이웃이면 그쪽,
    아니면 그래프 aisles 의 입구 쪽 (통로 노드 → 입구까지 가는 이웃), 그래도 모르면 None (도킹 노드 기본)"""
    nodes, adj = cfg.get('graph_nodes') or {}, cfg.get('graph_adj') or {}
    if cfg.get('undock_face', 'came') != 'came' or approach not in nodes:
        return None
    nbs = [b for b in adj.get(approach, ()) if b in nodes]
    to = came_from if came_from in nbs else None
    if to is None:
        ent = cfg.get('graph_entry', {}).get(approach)
        if ent in nbs:
            to = ent
        elif ent:                                         # 입구까지 통로를 따라: 이웃 중 입구 쪽으로 가는 것 (BFS, 접근 노드 안 지나고)
            for b in nbs:
                seen, todo = {approach, b}, [b]
                while todo:
                    c = todo.pop()
                    if c == ent:
                        to = b
                        break
                    for d in adj.get(c, ()):
                        if d not in seen and (d == ent or cfg['graph_entry'].get(d) == ent):
                            seen.add(d)
                            todo.append(d)
                if to:
                    break
    if to is None:
        return None
    (ax, ay), (bx, by) = nodes[approach], nodes[to]
    return math.degrees(math.atan2(by - ay, bx - ax))


def plan(cmd, cfg, bays, last_node, came_from=None, flip=None):
    """MoveCommand → (구간 목록(raw), 보고 표시). 보고 표시[i] = 그 구간이 DONE 일 때 보낼 (state, node, message) 또는 None.
    nav_through 면 이어진 경유 노드 nav 를 묶음 (merge_through). came_from = DOCK_OUT 칸에 들어올 때 접근 노드 앞 노드"""
    if cfg.get('drive_mode') == 'path' and cmd.type in (MOVE, DOCK_IN):
        cmd = fill_skipped(cmd, cfg, last_node)
    raw, marks = _plan(cmd, cfg, bays, last_node, came_from, flip)
    if cfg.get('drive_mode') == 'path':
        raw, marks = merge_path(raw, marks)
    elif cfg.get('nav_through'):
        raw, marks = merge_through(raw, marks)
    return raw, marks


def _plan(cmd, cfg, bays, last_node, came_from=None, flip=None):
    """flip (12-15): DOCK_IN 칸 앞에 이 지도 방향(도)으로 서기 (지난번 반대쪽에서 옆 칸 로봇 때문에 못 돌았을 때)"""
    n = len(cmd.nodes)
    if cmd.type == STOP:
        return [], []
    if cmd.type not in TYPE_NAME:
        raise ValueError(f'모르는 type {cmd.type}')
    if n == 0:
        raise ValueError('nodes 가 비어 있음')
    if not (len(cmd.x) == len(cmd.y) == len(cmd.yaw) == n):
        raise ValueError(f'nodes·x·y·yaw 길이가 다름 ({n}, {len(cmd.x)}, {len(cmd.y)}, {len(cmd.yaw)})')
    raw, marks = [], []

    def add(specs, mark=None):
        raw.extend(specs)
        marks.extend([None] * (len(specs) - 1) + [mark])

    def go(i, prev, last_kind, final):
        """prev → nodes[i]. 비전 길이면 그 구간들 + (end_nav) nav. 반환: 마지막 구간 종류"""
        node = cmd.nodes[i]
        edge = cfg['vision_edges'].get((prev, node)) if prev else None
        if edge:
            segs = [dict(s) for s in edge['segments']]
            if edge['end_nav']:
                segs.append(_nav(node, cmd.x[i], cmd.y[i], cmd.yaw[i], cfg, clear=True))
            add(segs, final)
            return segs[-1]['type']
        add([_drive(node, cmd.x[i], cmd.y[i], cmd.yaw[i], cfg, clear=last_kind not in (None, 'nav', 'path'), prev=prev)], final)
        return raw[-1]['type']

    if cmd.type == MOVE:
        prev, kind = last_node, None
        for i, node in enumerate(cmd.nodes):
            kind = go(i, prev, kind, (ARRIVED if i == n - 1 else PASSED, node, ''))
            prev = node
        return raw, marks

    slot = cmd.slot_id or (cmd.nodes[-1] if cmd.type == DOCK_IN else '')
    scfg = cfg['slots'].get(slot, {})
    bay = str(scfg.get('bay', slot))
    known = bays is not None and bay in bays

    charger = cfg.get('chargers', {}).get(slot)

    if cmd.type == DOCK_IN and charger:
        ca, out = charger['approach'], charger['out']
        approach = cmd.nodes[:-1] if n > 1 else []
        if approach and approach[-1] == ca:
            ca_xy = (cmd.x[n - 2], cmd.y[n - 2])
            approach = approach[:-1]
        else:
            ca_xy = (charger['ax'], charger['ay'])
        prev, kind = last_node, None
        for i, node in enumerate(approach):
            kind = go(i, prev, kind, (PASSED, node, ''))
            prev = node
        add([_drive(ca, ca_xy[0], ca_xy[1], out, cfg, clear=kind not in (None, 'nav', 'path'))], (PASSED, ca, ''))
        outd = round(math.degrees(out), 2)
        al = dict(type='align', name=f'{slot} 앞 정렬', yaw=outd, tol=3,
                  max_turn=float(cfg['charger_turn'].get(slot, cfg['charger_turn_default'])))
        if cfg['map_pts']:
            # 12-14 mate2 C2: Nav2 가 CA2 에 15° 틀어져 섬 → 10° 한도로 FAIL. 지도로 돌 자리를 보고, 모자라면 앞으로 빼서 돎
            al['room'] = dict(pts=[p for p in cfg['map_pts'] if math.hypot(p[0] - ca_xy[0], p[1] - ca_xy[1]) < 0.6],
                              fp=[0.04, -0.17, 0.056], margin=float(cfg['charger_room_margin']),
                              steps=[float(v) for v in cfg['charger_room_steps']], speed=0.05)
            al['timeout'] = 25.0
        add([al])
        # 12-11: 곧게 후진은 CA 의 좌우 오차(Nav2 ≤4cm)를 칸 안까지 가져감 → 칸 줄을 따라가며 좌우를 바로잡음.
        #   칸 줄 = 접근 노드(CA)를 지나는 out 방향 줄. 칸 노드가 아니라 CA 줄: C3 · C4 는 칸 노드 x 가 CA 보다 3cm 옆인데
        #   지도상 칸 통로 가운데는 CA 쪽 (칸 노드 줄이면 벽까지 1cm 안팎, 지도 계산). 깊이(어디서 서는지)는 칸 노드 + charger_back.
        #   CA 에서 칸까지가 charger_line_len 보다 짧으면(C1 · C2 5.6cm) 먼저 줄을 따라 앞으로 나가 후진 거리를 만듦
        u = (math.cos(out), math.sin(out))
        s_t = (charger['tx'] - ca_xy[0]) * u[0] + (charger['ty'] - ca_xy[1]) * u[1]     # 칸 목표 위치 (CA 기준, 음수 = 칸 쪽)
        tgt = dict(x=round(ca_xy[0], 4), y=round(ca_xy[1], 4), yaw=outd,
                   k_lat=float(cfg['charger_line_k']), max_ang=float(cfg['charger_line_max_ang']),
                   max_lat=float(cfg['charger_max_lat']), max_yaw=float(cfg['charger_max_yaw']), speed=0.04, tol=0.003)
        if cfg['charger_mode'] == 'lidar':
            # 12-14: 칸 안은 라이다로 충전 칸 V 를 보고 들어감 (dock.py --target park --topic cdock --pick-lat 9).
            #   지도(AMCL) 만으로는 칸 안 깊이가 실제와 2.5cm 어긋났음. CA 줄을 따라 V 에서 charger_v_start 떨어진 곳까지
            #   앞으로 나가 (좌우도 맞추며) → 바로 뒤 V 로 후진 도킹. 깊이는 도킹 노드 --d-stop (라이다 → V 꼭짓점)
            run_v = s_t + float(cfg['charger_v_start']) - float(cfg['charger_v_dstop'])
            add([dict(tgt, type='line', name=f'{slot} 줄 맞추며 V 앞으로', to_s=round(run_v, 3), timeout=15.0,
                      max_lat=float(cfg['charger_fwd_max_lat'])),
                 dict(type='dock', name=f'{slot} V 도킹', topic='cdock', timeout=float(cfg['charger_dock_timeout']))],
                (DONE, cmd.nodes[-1], ''))
            return raw, marks
        run = max(0.0, s_t + float(cfg['charger_line_len']))
        segs = []
        if run > 0.01:
            segs.append(dict(tgt, type='line', name=f'{slot} 줄 맞추며 앞으로', to_s=round(run, 3), timeout=15.0,
                             max_lat=float(cfg['charger_fwd_max_lat'])))
        segs.append(dict(tgt, type='line', name=f'{slot} 후진 도킹', to_s=round(s_t, 4), timeout=25.0))
        add(segs, (DONE, cmd.nodes[-1], ''))
        return raw, marks

    if cmd.type == DOCK_IN:
        prev, kind = last_node, None
        approach = cmd.nodes[:-1] if n > 1 else []
        merged = None
        if known and approach:
            stage = float(scfg.get('stage', cfg['bay_stage']))
            sx, sy, _ = core.bay_stage(bays, bay, stage)
            j = len(approach) - 1
            if math.hypot(sx - cmd.x[j], sy - cmd.y[j]) <= float(cfg['approach_merge']):
                merged = approach[-1]               # 칸 앞 지점이 접근 노드 바로 옆 → 접근 노드 방향으로 섰다가 다시 돌지 않게
                approach = approach[:-1]
        for i, node in enumerate(approach):
            last = i == len(approach) - 1
            mark = (PASSED, node, '') if (known or not last) else (DONE, cmd.nodes[-1], f'도킹 없음({slot}): 접근 노드 {node} 에 섬')
            kind = go(i, prev, kind, mark)
            prev = node
        if known:
            specs = core.expand_bays([dict(type='bay', bay=bay, stage=stage, nav_timeout=cfg['nav_timeout'],
                                           dock_timeout=cfg['dock_timeout'])], bays)
            nav_spec, rest = specs[0], specs[1:]
            axis_deg = nav_spec.get('axis')
            nav_spec['done_xy'] = float(cfg['bay_nav_done_xy'])
            nav_spec['done_yaw'] = float(cfg['bay_nav_done_yaw'])
            if flip is not None and axis_deg is not None:
                nav_spec.pop('axis')
                nav_spec['yaw'] = round(float(flip), 2)
            else:
                nav_spec['near_keep'] = float(cfg['bay_nav_near_keep'])
            if merged:                              # 칸 앞 nav 가 끝나면 접근 노드를 지난 것으로 보고
                nav_spec['name'] = f'{bay} 앞 ({merged} 옆)'
            raw.append(nav_spec)
            marks.append((PASSED, merged, '') if merged else None)
            if cfg['bay_align'] and axis_deg is not None:
                # 통로 방향(axis 두 방향 중 Nav2 가 실제로 선 쪽)으로 정렬 — 방향은 실행 때 정함 (align yaw='axis')
                if flip is not None:
                    raw.append(dict(type='align', name=f'{bay} 앞 정렬 (반대쪽)', yaw=round(float(flip), 2), tol=3))
                else:
                    raw.append(dict(type='align', name=f'{bay} 앞 정렬', yaw=round(float(nav_spec['axis']), 2), tol=3, either=True))
                marks.append(None)
            add(rest, (DONE, cmd.nodes[-1], ''))
        elif cfg['unknown_slot'] != 'approach_only':
            raise ValueError(f'칸 {slot} 이 bays.yaml 에 없음 (도킹 못 함)')
        elif not approach:                                # 접근 노드 없이 칸만 → 칸 좌표로 Nav2
            add([_nav(cmd.nodes[-1], cmd.x[-1], cmd.y[-1], cmd.yaw[-1], cfg, clear=False)],
                (DONE, cmd.nodes[-1], f'도킹 없음({slot}): 칸 좌표까지 Nav2'))
        return raw, marks

    # DOCK_OUT: 칸에서 접근 노드 쪽으로 (nodes 중 칸이 아닌 마지막 노드). 앞/뒤는 지금 방향으로 정함 (12-11)
    k = next((i for i in range(n - 1, -1, -1) if cmd.nodes[i] != slot), None)
    if k is None:
        raise ValueError(f'DOCK_OUT nodes {cmd.nodes} 에 칸({slot}) 말고 나갈 노드가 없음')
    to = [round(cmd.x[k], 4), round(cmd.y[k], 4)]
    if charger:
        add([dict(type='drive', name=f'{slot} 나오기', to=to, max_dist=float(cfg['charger_out_max']),
                  max_lat=0.06, speed=0.05, timeout=15.0)], (DONE, cmd.nodes[-1], ''))
        return raw, marks
    if cfg['bay_undock'] and slot in bays:
        # 12-11 mate5: 칸에서 5cm 나와 Nav2 가 통로 안에서 돌려다 ABORTED ×6 → 도킹 노드가 나와서 통로 방향으로 섬
        # 12-14 mate1 1-1: 방향 없이 '@out' → 남쪽을 보고 섬, 다음 MOVE 는 북쪽 G1 → 35cm 통로에서 Nav2 로 못 돌아 ABORTED 반복
        #   → 들어올 때 지나온 노드 쪽(모르면 통로 입구 쪽)을 보고 서게 지도 방향을 같이 보냄 ('<칸>@out:<도>')
        hd = undock_heading(cfg, cmd.nodes[k], came_from)
        out = f'{slot}@out' if hd is None else f'{slot}@out:{hd:.0f}'
        add([dict(type='dock', name=f'{slot} 나오기', bay=out, timeout=float(cfg['dock_timeout'])),
             dict(type='nav', name=cmd.nodes[k], x=to[0], y=to[1], yaw_keep=True, skip_within=0.10,
                  timeout=float(cfg['nav_timeout']), clear_costmaps=True)], (DONE, cmd.nodes[-1], ''))
        return raw, marks
    d = float(scfg.get('out_drive', cfg['dock_out_drive']))
    specs = [dict(type='drive', name=f'{slot or "칸"} 나오기', dist=abs(d), to=to)] if d else []
    specs.append(_nav(cmd.nodes[k], cmd.x[k], cmd.y[k], cmd.yaw[k], cfg, clear=True))
    add(specs, (DONE, cmd.nodes[-1], ''))
    return raw, marks


class FollowMode:
    """추종 상태 (12-16) — ROS 없음. FM follow_cmd 로 들어가고 STOP · move_cmd 로 나옴.

    상태: OFF → ENTER (지금 Nav2 값 읽기 → 추종 값 쓰기) → ON → LEAVE (읽어 둔 값 쓰기) → OFF
      START: 들어감. UPDATE · PAUSE: 추종 중이면 시각만 갱신 (PAUSE = 놓침 · 작업자 멈춤 · 비켜 서기도 추종 중 → 값 유지).
        OFF 에서 UPDATE · PAUSE 는 무시 (STOP · move_cmd 뒤에 늦게 온 것이 FM 이동을 멈추지 않게. move_node 를 추종 중에
        다시 켰으면 FM 의 다음 START 까지 팀 값 그대로)
      STOP: 나옴. move_cmd: MoveRunner 가 leave() 부르고 OFF 가 된 뒤 실행 (칸 앞 정렬이 yaw 허용 3.14 로 돌면 안 됨)
    io: param_get(node, names) / param_set(node, {name: value}) → 토큰, param_poll(토큰) → None (기다림) | ('ok', 값) | ('err', 이유)
        node = 'controller_server' · 'velocity_smoother' (RosIO 가 /<ns>/ 를 붙임)"""
    OFF, ENTER, ON, LEAVE = 'OFF', 'ENTER', 'ON', 'LEAVE'

    def __init__(self, cfg):
        self.want = {str(n): dict(v) for n, v in (cfg.get('follow_nav2') or {}).items() if v}
        self.follow_file = cfg.get('follow_nav2_file')
        self.timeout = float(cfg.get('follow_param_timeout', 3.0))
        self.idle_s = float(cfg.get('follow_idle_s', 0.0))
        self.state = self.OFF
        self.saved = {}            # node → {name: 들어가기 전 값} (실제로 바꾼 노드만)
        self.jobs = {}             # node → (토큰, 시작 시각, 'get' | 'set' | 'restore')
        self.last_t = None         # 마지막 follow_cmd 시각
        self.again = False         # 나오는 중에 START 가 다시 옴 → 다 나온 뒤 다시 들어감
        self.person = ''
        self.note = ''

    def active(self):
        return self.state != self.OFF

    def blocking(self):
        """move_cmd 를 미뤄야 하는지 (값을 되돌리는 중)"""
        return self.state == self.LEAVE

    def text(self):
        return f'FOLLOW {self.state}' + (f' ({self.note})' if self.note else '')

    def on_cmd(self, io, action, reason, person, now):
        """반환: 상태가 바뀌었으면 True"""
        self.last_t = now
        name = f'{F_NAME.get(action, action)}({F_REASON.get(reason, reason)})'
        if action == F_STOP:
            if self.state in (self.ENTER, self.ON):
                self.leave(io, now, f'FM {name}')
                return True
            self.again = False
            return False
        if action not in (F_START, F_UPDATE, F_PAUSE):
            io.log(f'follow_cmd: 모르는 action {action} → 무시')
            return False
        if person:
            self.person = person
        if action != F_START:
            if self.state == self.OFF and not getattr(self, '_warned', False):
                self._warned = True
                io.log(f'follow_cmd {name}: 추종 상태가 아님 → 무시 (START 를 받아야 들어감)')
            return False
        self._warned = False
        if self.state == self.LEAVE:
            self.again = True
            return False
        if self.state == self.OFF:
            self._enter(io, now, f'FM {name}')
            return True
        return False

    def _enter(self, io, now, why):
        self.state, self.saved, self.jobs, self.again, self.note = self.ENTER, {}, {}, False, ''
        if self.follow_file:
            try:
                self.want = load_follow_nav2(self.follow_file)
            except (OSError, ValueError, yaml.YAMLError) as e:
                self.note = '추종 YAML 읽기 실패: 이전에 읽은 값 사용'
                io.log(f'{self.note} ({e})')
        io.log(f'추종 상태로 ({why}) — Nav2 값 ' + (', '.join(f'{n}: {list(v)}' for n, v in self.want.items())
                                                 if self.want else '안 바꿈 (follow_nav2 비어 있음)'))
        for node, vals in self.want.items():
            self.jobs[node] = (io.param_get(node, list(vals)), now, 'get')
        if not self.jobs:
            self.state = self.ON

    def leave(self, io, now, why):
        if self.state == self.OFF:
            return
        self.jobs = {}      # 읽는 중이던 노드는 saved 에 없음 (안 바꿈), 쓰는 중이던 노드는 saved 에 있음 → 되돌림
        self.state, self.note = self.LEAVE, ''
        io.log(f'추종 상태 끝 ({why}) — Nav2 값 되돌림 ' + (', '.join(self.saved) if self.saved else '(바꾼 것 없음)'))
        for node, old in self.saved.items():
            self.jobs[node] = (io.param_set(node, old), now, 'restore')
        if not self.jobs:
            self._off(io)

    def _off(self, io):
        self.state, self.saved, self.jobs = self.OFF, {}, {}
        if self.again:
            self.again = False
            self._enter(io, self.last_t or 0.0, 'FM 이 다시 시작')

    def tick(self, io, now):
        if self.state == self.ON and self.idle_s > 0 and self.last_t is not None and now - self.last_t > self.idle_s:
            self.leave(io, now, f'follow_cmd {self.idle_s:.0f}s 없음')
        for node, (tok, t0, kind) in list(self.jobs.items()):
            r = io.param_poll(tok)
            if r is None and now - t0 <= self.timeout:
                continue
            ok, val = r if r is not None else ('err', f'응답 없음 {self.timeout:.0f}s')
            del self.jobs[node]
            if kind == 'get':
                if ok == 'ok':
                    self.saved[node] = dict(val)
                    self.jobs[node] = (io.param_set(node, self.want[node]), now, 'set')
                    io.log(f'추종: {node} 지금 값 {val} → 추종 값으로')
                else:
                    self.note = f'{node} 못 읽음 → 안 바꿈'
                    io.log(f'추종: {node} 값 못 읽음 ({val}) → 이 노드는 안 바꾸고 팀 값으로 추종')
            elif kind == 'set':
                if ok != 'ok':
                    self.note = f'{node} 못 바꿈'
                    io.log(f'추종: {node} 추종 값 쓰기 실패 ({val}) — 끝날 때 읽어 둔 값으로 되돌림')
            else:   # restore
                if ok != 'ok':
                    io.log(f'추종: {node} 값 되돌리기 실패 ({val}) — 확인 필요: {self.saved.get(node)}')
        if self.state == self.ENTER and not self.jobs:
            self.state = self.ON
            io.log('추종 상태 ON' + (f' ({self.note})' if self.note else ''))
        elif self.state == self.LEAVE and not self.jobs:
            io.log('추종 상태 OFF — Nav2 값 되돌림 끝')
            self._off(io)


class MoveRunner:
    """명령 받기 · 구간 실행 · 보고 이벤트 만들기. 이벤트는 events 에 (state, cmd_no, node, message) 로 쌓임"""

    def __init__(self, cfg, bays, robot_id=0):
        self.cfg, self.bays, self.robot_id = cfg, bays, int(robot_id)
        self.cmd = None
        self.mission = None
        self.marks = []
        self.done_seen = 0
        self.via_sent = {}         # 구간 번호 → 보낸 경유 PASSED 수 (through nav)
        self.last_node = None
        self.came_from = {}           # 칸 → 들어올 때 접근 노드 바로 앞 노드 (DOCK_OUT 때 그쪽을 보고 나옴, 12-14)
        self.bay_block = {}           # 칸 → (못 돈 방향 지도 도, 시각): 옆 칸 로봇 때문에 그 방향으로는 도킹 못 함 (12-15)
        self.now = 0.0
        self.events = []
        self.history = []          # (cmd_no, 결과) — 기록용
        self.failed = False        # 마지막 명령이 FAILED 로 끝났고 새 명령이 아직 없음 (LED 표시용)
        self.follow = FollowMode(cfg)
        self.pending = None           # 추종 값 되돌리는 동안 미뤄 둔 move_cmd (12-16)

    def _emit(self, state, node='', message=''):
        self.failed = state == FAILED
        self.events.append((state, self.cmd.cmd_no, node, message))

    def busy(self):
        return self.mission is not None

    def _continue_move(self, cmd):
        """12-17 (won5 050 D, move_continue): 앞 MOVE 로 u → v 를 path 로 가는 중 (u = 마지막 PASSED, v = 앞 MOVE 끝)
        다음 번호 MOVE 가 v 를 빼고 v 의 이웃 w 부터 오면 (w 는 u 의 이웃이 아님) → [v] + 새 노드들.
        안 그러면 u → w 를 fill_skipped 가 다른 사이 노드로 채우거나 질러감. 해당 없으면 cmd 그대로"""
        old = self.cmd
        cur = self.mission.cur if self.mission else None
        if not (old is not None and old.type == MOVE and len(old.nodes) >= 2 and cmd.type == MOVE and cmd.nodes
                and old.robot_id == cmd.robot_id and cmd.cmd_no == old.cmd_no + 1 and self.last_node == old.nodes[-2]
                and cur is not None and cur.kind == 'path' and getattr(cur, 'phase', '') in ('driving', 'avoid')):
            return cmd
        u, v, w = self.last_node, old.nodes[-1], cmd.nodes[0]
        adj = self.cfg.get('graph_adj') or {}
        if w == u or v in cmd.nodes or w in adj.get(u, ()) or v not in adj.get(u, ()) or w not in adj.get(v, ()):
            return cmd
        return Cmd(cmd.cmd_no, cmd.type, [v] + cmd.nodes, [old.x[-1]] + cmd.x, [old.y[-1]] + cmd.y,
                   [old.yaw[-1]] + cmd.yaw, cmd.slot_id, cmd.robot_id)

    def follow_cmd(self, io, robot_id, action, reason, person, now):
        """FM follow_cmd (12-16). 추종으로 들어갈 때 하던 이동이 있으면 멈춤 (FM 은 보통 도착한 뒤 보냄)"""
        if self.robot_id and robot_id and int(robot_id) != self.robot_id:
            return False
        was = self.follow.state
        changed = self.follow.on_cmd(io, action, reason, person, now)
        if was == FollowMode.OFF and self.follow.active():
            if self.mission is not None:
                io.log(f'추종 시작 → 하던 이동 #{self.cmd.cmd_no} 멈춤 (보고 없음)')
                self.history.append((self.cmd.cmd_no, '추종으로 멈춤'))
                self.mission.abort(io)
                self.mission = None
                io.cmd(0.0, 0.0)
            if self.pending is not None:
                io.log(f'추종 시작 → 미뤄 둔 move_cmd #{self.pending.cmd_no} 버림')
                self.pending = None
        return changed

    def command(self, io, cmd, now):
        """새 MoveCommand. 반환: 처리했으면 True (무시했으면 False)"""
        if self.robot_id and cmd.robot_id and cmd.robot_id != self.robot_id:
            io.log(f'move_cmd {cmd.describe()}: robot_id {cmd.robot_id} ≠ {self.robot_id} → 무시')
            return False
        if self.cmd is not None and cmd.cmd_no == self.cmd.cmd_no:
            return False                                           # 같은 명령 다시 (Reliable 재전송 등)
        if self.pending is not None and cmd.cmd_no == self.pending.cmd_no:
            return False
        if self.follow.active():
            # 추종 중에 이동 명령 = FM 이 추종을 끝내고 보냄 (STOP 을 놓쳤어도). Nav2 값을 되돌린 뒤 실행
            self.follow.leave(io, now, f'move_cmd {cmd.describe()}')
        if self.follow.blocking():
            self.pending = cmd
            io.log(f'move_cmd {cmd.describe()}: 추종용 Nav2 값 되돌리는 중 → 끝나면 실행')
            return True
        if self.last_node is None and self.cfg.get('graph_nodes'):
            pose = io.pose()
            if pose is not None:
                nm, d = min(((k, math.hypot(v[0] - pose[0], v[1] - pose[1])) for k, v in self.cfg['graph_nodes'].items()),
                            key=lambda t: t[1])
                if d <= float(self.cfg['start_node_radius']):
                    self.last_node = nm
                    io.log(f'지금 노드 = {nm} (그래프에서 가장 가까움, {d * 100:.0f}cm)')
        if self.cfg.get('move_continue'):
            carry = self._continue_move(cmd)
            if carry is not cmd:
                io.log(f'move_cmd {cmd.describe()}: 가던 노드 {carry.nodes[0]} 를 앞에 붙여 이어 감 (앞 MOVE #{self.cmd.cmd_no})')
                cmd = carry
        err = None
        try:
            flip = None
            if cmd.type == DOCK_IN and self.cfg.get('bay_flip_on_block'):
                b = self.bay_block.get(cmd.slot_id or cmd.nodes[-1])
                if b is not None and now - b[1] <= float(self.cfg['bay_block_ttl']):
                    flip = (b[0] + 180.0 + 180.0) % 360.0 - 180.0
                    io.log(f'move_cmd {cmd.describe()}: 지난번 {b[0]:+.0f}° 방향은 옆 칸 로봇 때문에 못 돎 → 반대 {flip:+.0f}° 로 칸 앞에 섬')
            raw, marks = plan(cmd, self.cfg, self.bays, self.last_node, self.came_from.get(cmd.slot_id), flip)
            segs = core.build_segments(raw, self.bays) if raw else []
        except ValueError as e:
            err, raw, segs, marks = e, [], [], []
        cur = self.mission.cur if self.mission else None
        # 앞 명령이 Nav2 주행 중이고 새 명령 첫 구간도 nav 면 취소 없이 새 목표 (비전 등이면 먼저 멈춤: Nav2 와 동시에 안 돌게)
        # NavigateToPose ↔ NavigateThroughPoses 는 다른 액션이라 선점 안 됨 (bt_navigator 가 거절) → 같은 종류일 때만
        # path (FollowPath) 는 같은 액션이라 새 경로가 앞 경로를 이어받음 (지금 자리에서 다시 만듦)
        keep_nav = (cmd.type == MOVE and err is None and segs and segs[0].kind in ('nav', 'path')
                    and cur is not None and cur.kind == segs[0].kind and cur.phase == 'driving'
                    and bool(segs[0].p.get('through')) == bool(cur.p.get('through'))
                    and not getattr(cur, 'rev', None))        # 후진(후진 호 · 줄 따라 후진) 중이면 이어받지 않음: 서서 새로 계획
                                                              #   (12-16 mate4: 후진 중 받은 MOVE 를 앞으로 이어 보내 경로를 놓침)
        # (12-16 20:25 F1) 비켜 가는 중(025 가 몰고 있음)에 새 MOVE (관제가 지나간 노드 다음을 보냄) → 끊지 않고 새 구간이 이어받음
        adopt = (cmd.type == MOVE and err is None and segs and segs[0].kind == 'path' and cur is not None
                 and cur.kind == 'path' and getattr(cur, 'phase', '') == 'avoid' and getattr(cur, 'avoid_seg', None) is not None
                 and not getattr(cur, 'rev', None) and bool(self.cfg.get('avoid_keep_on_move', True)))
        if adopt:
            segs[0].adopt = cur
            keep_nav = True
        if self.mission is not None:
            if adopt:
                io.log(f'move_cmd {cmd.describe()}: 앞 명령 #{self.cmd.cmd_no} 비켜 가는 중 → 끊지 않고 이어서 비켜 감')
            elif keep_nav:
                if segs[0].kind == 'path':
                    segs[0].p['moving'] = True       # 가는 중에 이어받음 → 제자리 회전 안 함
                io.log(f'move_cmd {cmd.describe()}: 앞 명령 #{self.cmd.cmd_no} 주행 중 → 멈추지 않고 새 목표로')
            else:
                self.mission.abort(io)
                io.cmd(0.0, 0.0)
                io.log(f'move_cmd {cmd.describe()}: 앞 명령 #{self.cmd.cmd_no} 멈춤')
            self.history.append((self.cmd.cmd_no, '바뀜'))
        self.cmd, self.mission, self.marks, self.done_seen, self.via_sent = cmd, None, [], 0, {}
        self.obst = self.obst_clear_t = None
        self.failed = False
        if cmd.type == STOP:
            io.cmd(0.0, 0.0)
            io.log(f'move_cmd {cmd.describe()}: 정지')
            return True
        if err is not None:
            io.log(f'move_cmd {cmd.describe()}: 못 함 — {err}')
            self._emit(FAILED, self.last_node or '', f'명령 오류: {err}')
            return True
        if cmd.type == DOCK_IN:
            slot = cmd.slot_id or cmd.nodes[-1]
            path = [self.last_node] + [nd for nd in cmd.nodes if nd != slot]
            path = [nd for i, nd in enumerate(path) if nd and (i == 0 or nd != path[i - 1])]
            if len(path) >= 2:
                self.came_from[slot] = path[-2]
        self.mission, self.marks = core.Mission(segs), marks
        if self.cfg.get('drive_mode') == 'path' and cmd.type in (MOVE, DOCK_IN):
            f = getattr(fill_skipped(cmd, self.cfg, self.last_node), 'filled', None)
            if f:
                why = ('이어받기: 앞 명령의 아직 안 지난 노드 — 정상' if keep_nav
                       else '관제가 모퉁이 노드를 뺐을 수 있음 — 관제 FM_SKIP_CORNER=0 권장, Servers/FM/README_followpath.md 1-1')
                io.log(f'move_cmd {cmd.describe()}: 지난 노드 {self.last_node} 와 이웃이 아니라 {", ".join(f)} 로 채움 ({why})')
        io.log(f'move_cmd {cmd.describe()} → ' + ' → '.join(f'{s.kind}:{s.name}' for s in segs))
        self._emit(ACCEPTED)
        return True

    def tick(self, io, now):
        self.follow.tick(io, now)
        if self.pending is not None and not self.follow.blocking():
            cmd, self.pending = self.pending, None
            self.command(io, cmd, now)
        if self.mission is None:
            return None
        r = self.mission.tick(io, now)
        res = self.mission.results
        while self.done_seen < len(res):
            idx, kind, name, result, dt, note = res[self.done_seen]
            self.done_seen += 1
            mark = self.marks[idx] if idx < len(self.marks) else None
            if result == core.DONE:
                self._via(self.mission.segs[idx], None)      # 못 받은 경유 PASSED 먼저 (피드백이 늦었을 때)
            if result == core.DONE and mark is not None:
                state, node, msg = mark
                self.last_node = node
                self._emit(state, node, msg)
            elif result == core.FAIL:
                self._emit(FAILED, self.last_node or '', f'{kind} {name}: {note}')
                if kind == 'dock' and '이 방향에서는 못 돎' in (note or '') and self.cmd.type == DOCK_IN:
                    self._remember_block(io, now)
            if result == core.DONE and kind == 'dock' and self.cmd.type == DOCK_IN:
                self.bay_block.pop(self.cmd.slot_id or self.cmd.nodes[-1], None)
        cur = self.mission.cur
        if cur is not None and cur.kind in ('nav', 'path'):
            self._via(cur, getattr(cur, 'passed', 0))
        self._obstacle_report(cur if r == core.RUNNING else None, now)
        if r != core.RUNNING:
            self.history.append((self.cmd.cmd_no, r))
            self.mission = None
        return r

    def _obstacle_report(self, cur, now):
        """라이다로 서면 FM 에 ACCEPTED(같은 cmd_no) + 'OBSTACLE <이유>', 다시 가면 'RESUME' (12-16 계획 6절 1).
        비켜 가는 중(avoid) · 제자리 회전 자리가 막혀 선 것(path turn_guard)도 선 것으로 봄. 구간이 끝나면 RESUME 없이 끝 보고가 대신함.
        RESUME 은 다시 간 뒤 obstacle_resume_hold 초 동안 다시 안 섰을 때만 (12-16 jiu: 장애물 가장자리에서 섰다 · 갔다 깜빡이면
        OBSTACLE · RESUME 이 계속 나가 FM 교착 풀기가 흔들림) — 그 사이 다시 서면 아무것도 안 보냄 (OBSTACLE 그대로)"""
        blocked = (cur is not None and cur.kind in ('nav', 'path')
                   and (getattr(cur, 'phase', '') in ('blocked', 'avoid') or getattr(cur, 'turn_block_t', None) is not None))
        if blocked:
            self.obst_clear_t = None
            if self.obst is None:
                self.obst = cur.block_why or '장애물'
                self._emit(ACCEPTED, self.last_node or '', f'OBSTACLE {self.obst}')
            return
        if self.obst is None:
            return
        if cur is None:
            self.obst = self.obst_clear_t = None
            return
        if self.obst_clear_t is None:
            self.obst_clear_t = now
        if now - self.obst_clear_t >= float(self.cfg.get('obstacle_resume_hold', 0.0)):
            self.obst = self.obst_clear_t = None
            self._emit(ACCEPTED, self.last_node or '', 'RESUME')

    def _remember_block(self, io, now):
        """칸 앞에서 못 돈 방향 = 그 칸 통로 방향(axis 두 쪽) 중 지금 로봇 방향에 가까운 쪽"""
        slot = self.cmd.slot_id or self.cmd.nodes[-1]
        pose = io.pose()
        if pose is None or not self.bays or slot not in self.bays:
            return
        ax = math.radians(math.degrees(self.bays[slot][2]) + 90.0)
        if abs(core.wrap(ax - pose[2])) > math.pi / 2:
            ax = core.wrap(ax + math.pi)
        self.bay_block[slot] = (round(math.degrees(ax), 1), now)
        io.log(f'{slot}: {math.degrees(ax):+.0f}° 방향으로는 옆 칸 로봇 때문에 못 돎 → 다음 DOCK_IN 은 반대쪽에서')

    def _via(self, seg, upto):
        """through nav 의 경유 노드 PASSED (upto 개까지, None = 전부)"""
        via = seg.p.get('via') if seg.kind in ('nav', 'path') else None
        if not via:
            return
        n0 = self.via_sent.get(seg.idx, 0)
        n1 = len(via) if upto is None else min(int(upto), len(via))
        for v in via[n0:n1]:
            self.last_node = v['name']
            self._emit(PASSED, v['name'], '')
        self.via_sent[seg.idx] = max(n0, n1)

    def stop(self, io):
        if self.mission is not None:
            self.mission.abort(io)
            self.mission = None
        io.cmd(0.0, 0.0)
