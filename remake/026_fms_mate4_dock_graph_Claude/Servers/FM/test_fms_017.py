"""017 FMS 1cm 그래프 FollowPath · 자유좌표 호출 · 후진복귀 · 라이다감시 · 온보드 025 · 다중예약 통합 검증 스위트."""
from __future__ import annotations

import json
import math
import os
from pathlib import Path
import sys
import unittest

os.environ.setdefault("FM_NAV", "follow")
os.environ.setdefault("FM_PLANNER", "reserve")

FM_DIR = Path(__file__).resolve().parent
WS_DIR = FM_DIR.parents[1]
FARM1CM_DIR = WS_DIR / "Shared" / "Config" / "farm1cm"
os.environ["MAP_DIR"] = str(FARM1CM_DIR)
os.environ["FM_GRAPH"] = str(FARM1CM_DIR / "course_graph.json")

if str(FM_DIR) not in sys.path:
    sys.path.insert(0, str(FM_DIR))
if str(FARM1CM_DIR) not in sys.path:
    sys.path.insert(0, str(FARM1CM_DIR))

from call_planner import build_segment_poses, default_cfg_for_profile, plan_free_call
from manager import FmError, Manager
from navgraph import load_testbed, resolve_robot_homes
from rpp_replay import OccupancyMap1cm, replay_rpp
from scan_monitor import PoseSample, RouteCursor, ScanPathMonitor
import to_fm_1cm


class SimClock:
    def __init__(self, t0: float = 1000.0):
        self.t = t0

    def __call__(self) -> float:
        return self.t

    def advance(self, dt: float) -> float:
        self.t += dt
        return self.t


class MockFollowDriver:
    """실제 ROS 액션 서버의 비동기 수락/취소/종료 응답 순서를 재현하는 모의 드라이버."""

    def __init__(self, g, occ_map: OccupancyMap1cm, data: dict):
        self.g = g
        self.occ_map = occ_map
        self.data = data
        self.m: Manager | None = None
        self.active: dict[int, dict] = {}
        self.cancel_requests: list[tuple[int, int | None]] = []
        self.nav_history: list[dict] = []
        self.displays: dict[int, str] = {}
        self.initial_poses: list[int] = []

    def bind(self, manager: Manager) -> None:
        self.m = manager

    def navigate(self, rid: int, no: int, poses, prev=None, *, prebuilt_poses=None, reverse: bool = False):
        r = self.m.robots[rid]
        cur = (r.tf_x, r.tf_y, r.tf_yaw) if r.tf_x is not None else (r.x, r.y, r.yaw)
        if prebuilt_poses is not None:
            pose_triples = list(prebuilt_poses)
            is_rev = bool(reverse)
        else:
            names = [n for n, *_ in poses]
            pose_triples, is_rev = build_segment_poses(self.g, rid, names, current_pose=cur, prev_node=prev)
        rec = {
            "rid": rid,
            "no": no,
            "poses": pose_triples,
            "reverse": is_rev,
            "raw_nodes": [n for n, *_ in poses],
        }
        self.active[rid] = rec
        self.nav_history.append(rec)
        self.m.nav_accepted(rid, no)

    def cancel_nav(self, rid: int, no: int | None = None):
        self.cancel_requests.append((rid, no))

    def dock(self, rid: int, no: int, direction: str, slot: str):
        self.m.dock_accepted(rid, no)

    def display(self, rid: int, text: str):
        self.displays[rid] = text

    def follow(self, rid: int, action: str, reason: str, person_id: str | None, theta: float, dist: float):
        pass

    def estop(self, rid: int, on: bool):
        pass

    def initial_pose(self, rid: int):
        self.initial_poses.append(rid)

    def complete_active_with_rpp(self, rid: int, clock: SimClock) -> None:
        rec = self.active.pop(rid)
        r = self.m.robots[rid]
        start = (r.tf_x, r.tf_y, r.tf_yaw)
        cfg = default_cfg_for_profile(self.g.profile_of(rid), rid, self.data)
        rep = replay_rpp(rec["poses"], start_pose=start, cfg=cfg, occ_map=self.occ_map, reverse_mode=rec["reverse"])
        clock.advance(max(0.2, rep.steps * 0.05))
        stamp_ns = int(clock() * 1e9)
        self.m.on_tf_pose(rid, *rep.final_pose, stamp_ns=stamp_ns)
        for other_id, other_r in self.m.robots.items():
            self.m.on_battery(other_id, other_r.battery or 88.0)
        self.m.nav_result(
            rid,
            rec["no"],
            rep.ok,
            status="SUCCEEDED" if rep.ok else "ABORTED",
            error_code=0 if rep.ok else rep.code,
            error_msg="" if rep.ok else rep.reason,
            actual_pose=rep.final_pose,
            tf_stamp_ns=stamp_ns,
            cmd_sign_flips=rep.sign_flips,
        )

    def acknowledge_cancel(self, rid: int, clock: SimClock, stop_pose: tuple[float, float, float] | None = None) -> int:
        rec = self.active.pop(rid)
        clock.advance(0.1)
        stamp_ns = int(clock() * 1e9)
        if stop_pose is None:
            mid = rec["poses"][min(len(rec["poses"]) // 2, len(rec["poses"]) - 1)]
            stop_pose = mid
        self.m.on_tf_pose(rid, *stop_pose, stamp_ns=stamp_ns)
        self.m.nav_result(
            rid,
            rec["no"],
            False,
            status="CANCELED",
            actual_pose=stop_pose,
            tf_stamp_ns=stamp_ns,
            cmd_sign_flips=0,
        )
        return rec["no"]


class Fms017IntegrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.g, cls.data = load_testbed(FARM1CM_DIR / "course_graph.json")
        cls.occ = OccupancyMap1cm.from_map_dir(FARM1CM_DIR, cls.data.get("map_meta"))
        assert cls.occ is not None

    def _make_env(self, robot_ids=(2,), start_poses: dict[int, tuple[float, float, float]] | None = None):
        clock = SimClock()
        homes = resolve_robot_homes(self.g, self.data, list(robot_ids))
        drv = MockFollowDriver(self.g, self.occ, self.data)
        mgr = Manager(self.g, self.data, drv, homes, clock=clock, occ_map=self.occ)
        drv.bind(mgr)
        for rid in robot_ids:
            mgr.on_battery(rid, 90.0)
            if start_poses and rid in start_poses:
                pose = start_poses[rid]
            else:
                h = self.g.nodes[homes[rid]]
                pose = (h.x, h.y, self.g.home_yaw.get(homes[rid], 0.0))
            mgr.on_tf_pose(rid, *pose, stamp_ns=int(clock() * 1e9))
        mgr.tick()
        return mgr, drv, clock

    # ---------- 단위 1: 1cm 지도·그래프 FMS 변환 및 일치 검증 ----------
    def test_unit1_1cm_map_graph_and_digest(self):
        raw = json.loads((FARM1CM_DIR / "farm1cm_graph.json").read_text(encoding="utf-8"))
        self.assertEqual(len(self.g.nodes), 31)
        raw_edges = [e for e in raw["edges"] if e.get("design_enabled", True)]
        self.assertEqual(len(self.data["edges"]) + len(self.data["oneway"]), len(raw_edges))
        self.assertEqual(len(self.g.zone_capacity), 10)
        for nd in raw["nodes"]:
            if nd.get("design_enabled", True):
                self.assertAlmostEqual(self.g.nodes[nd["id"]].x, round(nd["x"], 3), places=3)
                self.assertAlmostEqual(self.g.nodes[nd["id"]].y, round(nd["y"], 3), places=3)

        # BASIC_ONLY / CARRIER_ONLY 형상 제약 및 후진 주차 메타 확인
        self.assertFalse(self.g.edge_allowed("MATE3_START", "H_G", "CARRIER_210"))
        self.assertTrue(self.g.edge_allowed("MATE3_START", "H_G", "BASIC"))
        self.assertFalse(self.g.edge_allowed("H_G", "MATE2_PC", "BASIC"))
        self.assertTrue(self.g.edge_allowed("H_G", "MATE2_PC", "CARRIER_210"))

        homes = resolve_robot_homes(self.g, self.data, [2, 3])
        self.assertEqual(homes, {2: "MATE2_START", 3: "MATE3_START"})
        self.assertAlmostEqual(self.g.home_yaw["MATE2_START"], 0.0, places=4)
        self.assertAlmostEqual(self.g.home_yaw["MATE3_START"], -0.015, places=4)

        # ROS OccupancyGrid 일치/불일치 검사 확인
        flat = [255 if int(v) == 255 else int(v) for v in self.occ.grid.reshape(-1)]
        ros_cells = [-1 if v == 255 else v for v in flat]
        ok, detail = self.occ.verify_ros_grid(
            self.occ.width, self.occ.height, self.occ.resolution, (self.occ.origin_x, self.occ.origin_y), ros_cells
        )
        self.assertTrue(ok, detail)
        bad_ok, _ = self.occ.verify_ros_grid(
            self.occ.width + 1, self.occ.height, self.occ.resolution, (self.occ.origin_x, self.occ.origin_y), ros_cells
        )
        self.assertFalse(bad_ok)

    # ---------- 단위 2: 단일 제어권 · 대기 취소 vs 실행 중 정지 · 대체 호출 · 지연 콜백 차단 ----------
    def test_unit2_node_move_waiting_cancel_inprogress_stop_replace_and_stale_callback(self):
        mgr, drv, clock = self._make_env((2,))
        worker = {"user": 2, "user_name": "김현장", "role": "worker"}

        # 1) 실행 중 작업에 DELETE(/tasks/{id}) 호출 시 409 거절, 배정 대기 작업은 DELETE 허용
        t1 = mgr.create_task({**worker, "type": "follow", "location_id": "A_C"})
        self.assertEqual(t1["status"], "IN_PROGRESS")
        t2_wait = mgr.create_task({**worker, "type": "follow", "location_id": "B_C"})
        self.assertEqual(t2_wait["status"], "WAITING")

        cancelled_wait = mgr.cancel(t2_wait["id"], worker)
        self.assertEqual(cancelled_wait["status"], "CANCELED")
        self.assertEqual(cancelled_wait["cancel_kind"], "waiting_cancel")
        with self.assertRaises(FmError) as ctx:
            mgr.cancel(t1["id"], worker)
        self.assertEqual(ctx.exception.code, 409)

        # 2) 대체 호출(replace=True): 취소 응답 전에는 새 목표를 보내지 않고 점유를 유지해야 함
        first_cmd = drv.active[2]["no"]
        nav_count_before = len(drv.nav_history)
        t3_rep = mgr.create_task({**worker, "type": "follow", "location_id": "M_I", "replace": True})
        self.assertEqual(drv.cancel_requests[-1], (2, first_cmd))
        self.assertEqual(len(drv.nav_history), nav_count_before, "취소 종료 응답 전에 다음 목표가 전송되면 안 됨")
        self.assertTrue(mgr.state()["robots"][0]["canceling"])

        # 취소 종료 응답 도착 → 이제야 이전 작업이 replaced 로 닫히고 t3_rep 목표가 전송됨
        mid_pose = (-0.35, 0.05, 0.0)
        drv.acknowledge_cancel(2, clock, stop_pose=mid_pose)
        self.assertEqual(mgr.tasks[t1["id"]].status, "CANCELED")
        self.assertEqual(mgr.tasks[t1["id"]].cancel_kind, "replaced")
        self.assertEqual(len(drv.nav_history), nav_count_before + 1)
        new_cmd = drv.active[2]["no"]
        self.assertNotEqual(new_cmd, first_cmd)

        # 3) 이미 끝난 이전 명령(first_cmd)의 지연 콜백이 뒤늦게 와도 새 목표를 깨뜨리지 않아야 함
        mgr.nav_result(2, first_cmd, True, status="SUCCEEDED", actual_pose=mid_pose)
        self.assertEqual(mgr.robots[2].cmd, new_cmd)
        self.assertEqual(mgr.tasks[t3_rep["id"]].status, "IN_PROGRESS")

        # 4) 새 목표(M_I)까지 구간별 완주 후 실행 중 정지(/stop) 시 실제 좌표 및 점유 유지 확인
        while 2 in drv.active:
            drv.complete_active_with_rpp(2, clock)
            mgr.tick()
        self.assertEqual(mgr.robots[2].state, "REGISTERING")
        mgr.follow(t3_rep["id"], {**worker, "action": "done"})
        self.assertEqual(mgr.tasks[t3_rep["id"]].status, "COMPLETED")
        # 충전소 복귀 중(MATE2_PARK -> MATE2_PC -> MATE2_START 후진 주차 포함) 완주 확인
        seen_reverse_park = False
        while 2 in drv.active:
            if drv.active[2]["reverse"]:
                seen_reverse_park = True
            drv.complete_active_with_rpp(2, clock)
            mgr.tick()
        self.assertTrue(seen_reverse_park, "바구니형 MATE2_START 귀환 시 후진 주차 구간이 실행되어야 함")
        self.assertEqual(mgr.robots[2].node, "MATE2_START")
        self.assertIn(mgr.robots[2].state, ("CHARGING", "IDLE"))

    # ---------- 단위 3 사례 1: 10:27 벽 옆 호출 → 그래프 대기 및 반복 호출 시 목표 미전송 ----------
    def test_unit3_case_1027_wall_margin_graph_wait_and_no_redundant_goal(self):
        mgr, drv, clock = self._make_env((2,), {2: (-0.976, 0.141, math.radians(-2.0))})
        worker = {"user": 2, "user_name": "김현장", "role": "worker"}

        tk = mgr.create_task({**worker, "type": "follow", "x": 0.225, "y": 0.324, "robot_id": 2})
        self.assertEqual(tk["stop_mode"], "GRAPH_WAIT")
        self.assertEqual(tk["planned_xy"], [0.225, 0.05])
        self.assertAlmostEqual(tk["click_distance_m"], 0.274, places=3)
        self.assertIn("벽 여유", tk["graph_wait_reason"])

        drv.complete_active_with_rpp(2, clock)
        self.assertEqual(mgr.robots[2].state, "GRAPH_WAIT")
        self.assertEqual(drv.displays.get(2), "그래프 대기")
        t_obj = mgr.tasks[tk["id"]]
        self.assertIsNotNone(t_obj.actual_xy)
        self.assertLess(math.dist(t_obj.actual_xy, (0.225, 0.05)), 0.06)

        # 같은 벽 옆 좌표를 대체 호출하면 이미 대기 위치 안이므로 추가 FollowPath 목표를 보내지 않음
        sent_before = len(drv.nav_history)
        tk2 = mgr.create_task({**worker, "type": "follow", "x": 0.225, "y": 0.324, "robot_id": 2, "replace": True})
        self.assertEqual(len(drv.nav_history), sent_before)
        self.assertEqual(mgr.robots[2].state, "GRAPH_WAIT")
        self.assertEqual(tk2["stop_mode"], "GRAPH_WAIT")

    # ---------- 단위 3 사례 2: 10:38–10:39 연속 호출 후진 복귀 및 고립 자세 탈출 ----------
    def test_unit3_case_1038_1039_verified_entry_retrace_and_stranded_pose_recovery(self):
        mgr, drv, clock = self._make_env((2,), {2: (-0.197, 0.050, 0.0)})
        worker = {"user": 2, "user_name": "김현장", "role": "worker"}

        # 10:38 첫 호출: (0.128, 0.274) 진입 성공 및 후진 복귀 경로 저장
        t1 = mgr.create_task({**worker, "type": "follow", "x": 0.128, "y": 0.274, "robot_id": 2})
        self.assertEqual(t1["stop_mode"], "CALL_ARRIVED")
        while 2 in drv.active:
            drv.complete_active_with_rpp(2, clock)
        self.assertEqual(mgr.robots[2].state, "REGISTERING")
        self.assertIsNotNone(mgr.robots[2].call_entry_points)

        # 10:39 연속 두 번째 호출: (0.371, 0.044) → 저장된 진입 경로 후진(retrace) 후 전진 도착
        legs_sent = []
        t2 = mgr.create_task({**worker, "type": "follow", "x": 0.371, "y": 0.044, "robot_id": 2, "replace": True})
        while 2 in drv.active:
            legs_sent.append(drv.active[2]["reverse"])
            drv.complete_active_with_rpp(2, clock)
        self.assertEqual(legs_sent, [True, False], "오프그래프 정차 후 연속 호출은 후진 복귀 뒤 전진해야 함")
        self.assertEqual(mgr.robots[2].state, "REGISTERING")
        self.assertLess(math.dist(mgr.tasks[t2["id"]].actual_xy, (0.371, 0.044)), 0.06)

        # 당시 10:39 실제 고립 자세 (0.126, 0.278, +43.8°) 에서도 거절 없이 후진 탈출 + 전진 완주 확인
        cfg2 = default_cfg_for_profile("CARRIER_210", 2, self.data)
        cplan = plan_free_call(self.g, 2, (0.126, 0.278, math.radians(43.8)), (0.371, 0.044), self.occ, cfg2, graph_data=self.data)
        self.assertTrue(cplan.legs[0].reverse)
        self.assertTrue(all(lg.replay and lg.replay.ok for lg in cplan.legs))

    # ---------- 단위 3 사례 3 & 4: 10:45 급한 후진 코너 제거(부호 반전 0) 및 10:46 짧은 진입 대기 ----------
    def test_unit3_cases_1045_and_1046(self):
        cfg2 = default_cfg_for_profile("CARRIER_210", 2, self.data)

        # 10:45: 2cm 간격 143° 급회전 배제 + RPP 속도 부호 반전 0회 확인
        p_1045 = plan_free_call(
            self.g, 2, (0.074, -1.154, math.radians(-89.4)), (1.131, -0.079), self.occ, cfg2, graph_data=self.data
        )
        self.assertTrue(any(lg.reverse for lg in p_1045.legs))
        for lg in p_1045.legs:
            self.assertIsNotNone(lg.replay)
            self.assertTrue(lg.replay.ok)
            self.assertEqual(lg.replay.sign_flips, 0)
            yaws = [yaw for _, _, yaw in lg.poses]
            max_dyaw_deg = max(abs(math.degrees(math.remainder(b - a, math.tau))) for a, b in zip(yaws, yaws[1:]))
            self.assertLessEqual(max_dyaw_deg, 18.5)

        # 10:46: 연결선에서 9.8cm 떨어진 짧은 수직 진입은 무리하게 꺾지 않고 GRAPH_WAIT 로 완주
        mgr, drv, clock = self._make_env((2,), {2: (-0.039, -1.223, math.radians(-89.6))})
        worker = {"user": 2, "user_name": "김현장", "role": "worker"}
        tk = mgr.create_task({**worker, "type": "follow", "x": 0.061, "y": -0.196, "robot_id": 2})
        self.assertEqual(tk["stop_mode"], "GRAPH_WAIT")
        self.assertEqual(tk["planned_xy"], [-0.037, -0.196])
        while 2 in drv.active:
            drv.complete_active_with_rpp(2, clock)
        self.assertEqual(mgr.robots[2].state, "GRAPH_WAIT")

    # ---------- 018 8·9장 보완: mate2 공터 연속호출 및 mate3 일반형 0.5cm 여유 직선후진 ----------
    def test_unit3_018_open_bay_mate2_and_padded_basic_mate3_retrace(self):
        worker = {"user": 2, "user_name": "김현장", "role": "worker"}

        # mate2: MATE2_START -> (0.865, -0.119) -> (1.13, 0.05)
        mgr2, drv2, clk2 = self._make_env((2,))
        t_a = mgr2.create_task({**worker, "type": "follow", "x": 0.865, "y": -0.119, "robot_id": 2})
        self.assertEqual(t_a["stop_mode"], "CALL_ARRIVED")
        while 2 in drv2.active:
            drv2.complete_active_with_rpp(2, clk2)
        self.assertEqual(mgr2.robots[2].state, "REGISTERING")

        legs2 = []
        mgr2.create_task({**worker, "type": "follow", "x": 1.13, "y": 0.05, "robot_id": 2, "replace": True})
        while 2 in drv2.active:
            legs2.append(drv2.active[2]["reverse"])
            drv2.complete_active_with_rpp(2, clk2)
        self.assertEqual(legs2, [True, False])
        self.assertEqual(mgr2.robots[2].state, "REGISTERING")

        # mate3 (BASIC, 0.5cm 패딩 적용): MATE3_START -> (0.271, -0.306) -> (1.215, 0.151)
        mgr3, drv3, clk3 = self._make_env((3,))
        t_m3a = mgr3.create_task({**worker, "type": "follow", "x": 0.271, "y": -0.306, "robot_id": 3})
        self.assertEqual(t_m3a["stop_mode"], "CALL_ARRIVED")
        while 3 in drv3.active:
            drv3.complete_active_with_rpp(3, clk3)
        self.assertEqual(mgr3.robots[3].state, "REGISTERING")

        legs3 = []
        mgr3.create_task({**worker, "type": "follow", "x": 1.215, "y": 0.151, "robot_id": 3, "replace": True})
        while 3 in drv3.active:
            legs3.append(drv3.active[3]["reverse"])
            drv3.complete_active_with_rpp(3, clk3)
        self.assertEqual(legs3, [True, False], "0.5cm 여유가 반영된 일반형은 (0.271,-0.306)에서 직선 후진 탈출 후 회전해야 함")
        self.assertEqual(mgr3.robots[3].state, "REGISTERING")

    # ---------- 단위 3 라이다 감시: 0.4초 지연 정지 · 자유 공간 재개 · 지속 장애물 대기 유지 ----------
    def test_unit3_scan_delay_pause_resume_and_persistent_obstacle_hold(self):
        cfg2 = default_cfg_for_profile("CARRIER_210", 2, self.data)
        mon = ScanPathMonitor(2, cfg2["footprint"], spin_check=False, occ_map=self.occ, max_speed=0.10)
        poses, _ = build_segment_poses(self.g, 2, ["H_G", "H_M"])
        mon.track_path(poses, reverse=False)
        cur_pose = poses[0]
        mon.update_pose(PoseSample(10_000_000_000, (cur_pose[0], cur_pose[1]), cur_pose[2], (0.0, 0.0, 0.0)))

        # 새 경로로 바뀐 직후 (다음 TF 가 오기 전) 에도 위치를 안다
        mon.track_path(poses, reverse=False)
        self.assertNotEqual(mon.evaluate(10.0, 10_000_000_000), "현재 경로상의 위치 미확인")

        # 1) 스캔 수신 지연(>0.40s) 감지
        mon.receive_scan(
            stamp_ns=10_000_000_000,
            rx_mono=10.0,
            angle_min=-math.pi,
            angle_increment=math.radians(5.0),
            range_min=0.05,
            range_max=4.0,
            ranges=[3.5] * 72,
            capture_map_pose=cur_pose,
            sensor_offset_xy_yaw=(0.0, 0.0, 0.0),
        )
        self.assertIsNone(mon.evaluate(10.10, 10_100_000_000))
        delay_reason = mon.evaluate(10.55, 10_550_000_000)
        self.assertEqual(delay_reason, "라이다 수신 지연")

        # 2) 새 자유 공간 스캔이 0.80s 이상 깨끗하게 유지되면 재개 허용
        mon.receive_scan(
            stamp_ns=11_000_000_000,
            rx_mono=11.0,
            angle_min=-math.pi,
            angle_increment=math.radians(5.0),
            range_min=0.05,
            range_max=4.0,
            ranges=[3.5] * 72,
            capture_map_pose=cur_pose,
            sensor_offset_xy_yaw=(0.0, 0.0, 0.0),
        )
        self.assertFalse(mon.ready_to_resume(11.20, 11_200_000_000))
        mon.receive_scan(
            stamp_ns=12_000_000_000,
            rx_mono=12.00,
            angle_min=-math.pi,
            angle_increment=math.radians(5.0),
            range_min=0.05,
            range_max=4.0,
            ranges=[3.5] * 72,
            capture_map_pose=cur_pose,
            sensor_offset_xy_yaw=(0.0, 0.0, 0.0),
        )
        self.assertTrue(mon.ready_to_resume(12.05, 12_050_000_000))

        # 3) 전방 22cm 경로 한가운데 동적 장애물이 남아 있으면 즉시 차단 및 대기 유지
        obs_ranges = [3.5] * 72
        obs_ranges[36] = 0.22  # angle = 0.0 rad (정면 경로 위 자유 공간)
        mon.receive_scan(
            stamp_ns=12_200_000_000,
            rx_mono=12.20,
            angle_min=-math.pi,
            angle_increment=math.radians(5.0),
            range_min=0.05,
            range_max=4.0,
            ranges=obs_ranges,
            capture_map_pose=cur_pose,
            sensor_offset_xy_yaw=(0.0, 0.0, 0.0),
        )
        self.assertEqual(mon.evaluate(12.25, 12_250_000_000), "진행 경로의 장애물 감지")
        self.assertFalse(mon.ready_to_resume(13.20, 13_200_000_000))

    # ---------- 온보드 025(aisle_pass) 프로토콜 연동 및 자유좌표 호출 시 비활성 확인 ----------
    def test_onboard_025_aisle_pass_handshake_and_disabled_during_free_call(self):
        # 직선 통로 H_G(-0.715, 0.05) -> H_M(-0.037, 0.05) -> R_N(1.323, 0.05) (총 2.04m 직선)
        mgr, drv, clock = self._make_env((2,), {2: (-0.715, 0.050, 0.0)})
        mgr.robots[2].node = "H_G"
        mgr.robots[2].path = ["H_G"]
        mgr.tm.release_all(2, "H_G")
        mgr.tm.place(2, "H_G")
        worker = {"user": 2, "user_name": "김현장", "role": "worker"}

        t = mgr.create_task({**worker, "type": "load", "stops": [{"location_id": "H_M", "kind": "load"}]})
        active_no = drv.active[2]["no"]
        # 긴 직선 커서(H_G -> R_N) 장착 상태에서 동적 장애물 감지
        long_poses, _ = build_segment_poses(self.g, 2, ["H_G", "H_M", "R_N"])
        cursor = RouteCursor(long_poses)
        mgr.on_odom(2, 0.0, 0.0, 0.0)
        clock.advance(0.1)
        mgr.on_odom(2, 0.0, 0.0, 0.0)
        mgr.on_aisle_pass_state(2, {"mode": "PAUSED", "ready": False, "token": ""})

        mgr.on_scan_block(2, active_no, "진행 경로의 장애물 감지", "전방 25cm", cursor=cursor)
        drv.acknowledge_cancel(2, clock, stop_pose=(-0.715, 0.050, 0.0))
        mgr.on_odom(2, 0.0, 0.0, 0.0)

        # tick → PROBING 진입 및 토큰 발급
        mgr.tick()
        req = mgr.aisle_pass_request_for(2)
        self.assertIsNotNone(req)
        self.assertFalse(req["go"])
        probe_token = req["token"]

        # 온보드 025가 해당 토큰에 대해 ready=True 를 1.0초 이상 보고 → OFFERED 전환
        mgr.on_aisle_pass_state(2, {"mode": "PAUSED", "ready": True, "token": probe_token})
        mgr.tick()
        clock.advance(1.1)
        mgr.on_odom(2, 0.0, 0.0, 0.0)
        mgr.on_aisle_pass_state(2, {"mode": "PAUSED", "ready": True, "token": probe_token})
        mgr.tick()
        ap_snap = mgr.state()["robots"][0]["aisle_pass"]
        self.assertIsNotNone(ap_snap)
        self.assertEqual(ap_snap["phase"], "OFFERED")

        # 작업자/관리자 비켜 가기 허가 → go=True 발행
        res = mgr.control_aisle_pass(2, {**worker, "action": "approve", "token": probe_token})
        self.assertEqual(res["aisle_pass"]["phase"], "DRIVING")
        go_req = mgr.aisle_pass_request_for(2)
        self.assertTrue(go_req["go"])
        go_token = go_req["token"]

        # 온보드 025 저속 회피 완료(DONE, +0.42m 전진 후 경로 중심 복귀) → SETTLING → FollowPath 자동 재합류
        rejoined_pose = (-0.295, 0.050, 0.0)
        clock.advance(0.4)
        mgr.on_tf_pose(2, *rejoined_pose, stamp_ns=int(clock() * 1e9))
        mgr.on_aisle_pass_state(2, {"mode": "DONE", "ready": False, "token": go_token, "moved": 0.42})
        mgr.tick()
        clock.advance(0.7)
        mgr.on_odom(2, 0.0, 0.0, 0.0)
        mgr.tick()
        mgr.on_odom(2, 0.0, 0.0, 0.0)
        mgr.tick()

        self.assertFalse(mgr.robots[2].scan_waiting)
        self.assertIn(2, drv.active, "025 완료 및 정차 검증 후 남은 FollowPath 목표가 자동 재전송되어야 함")

        # 자유 좌표 호출(call_plan 활성) 중에는 025 허가가 409로 차단되는지 확인
        mgr_c, drv_c, clk_c = self._make_env((2,))
        mgr_c.create_task({**worker, "type": "follow", "x": 0.128, "y": 0.274, "robot_id": 2})
        c_no = drv_c.active[2]["no"]
        mgr_c.on_scan_block(2, c_no, "진행 경로의 장애물 감지", "전방 20cm")
        drv_c.acknowledge_cancel(2, clk_c, stop_pose=(-0.50, 0.05, 0.0))
        with self.assertRaises(FmError) as ctx:
            mgr_c.control_aisle_pass(2, {**worker, "action": "approve"})
        self.assertEqual(ctx.exception.code, 409)

    # ---------- 단위 4: 다중 로봇 반대 방향 좁은 통로 예약 · 조기 해제 방지 · 운용 감사 로그 ----------
    def test_unit4_two_robot_corridor_reservation_pin_retention_and_audit_logs(self):
        # 같은 단일 용량 통로(rack_aisle_A: M_A - A_W - A_C - A_E)에 mate2(서→동)와 mate3(동→서) 동시 진입 요청
        p_ma = (self.g.nodes["M_A"].x, self.g.nodes["M_A"].y, 0.0)
        p_ie = (self.g.nodes["I_E"].x, self.g.nodes["I_E"].y, math.pi / 2)
        mgr, drv, clock = self._make_env((2, 3), {2: p_ma, 3: p_ie})
        for rid, nd in ((2, "M_A"), (3, "I_E")):
            mgr.robots[rid].node = nd
            mgr.robots[rid].path = [nd]
            mgr.tm.release_all(rid, nd)
            mgr.tm.place(rid, nd)

        admin = {"user": 1, "user_name": "관리자", "role": "admin"}
        # mate2: 서쪽 입구(M_A)에서 동쪽 끝(A_E)으로 통로 진입
        # mate3: 동쪽 입구 바로 앞(I_E)에서 A_E -> A_W 로 반대 방향 진입 시도 (첫 간선 I_E -> A_E 가 곧장 rack_aisle_A 진입)
        t2 = mgr.create_task({**admin, "type": "follow", "location_id": "A_E", "robot_id": 2})
        t3 = mgr.create_task({**admin, "type": "follow", "location_id": "A_C", "robot_id": 3})
        mgr.tick()

        # mate2 가 먼저 rack_aisle_A 를 점유하고, mate3 는 이유를 가진 채 대기해야 함
        self.assertIn(2, drv.active)
        self.assertNotIn(3, drv.active)
        st = {r["id"]: r for r in mgr.state()["robots"]}
        self.assertIn("rack_aisle_A", st[2]["reserved"]["zones"])
        self.assertIsNotNone(st[3]["wait"])
        self.assertEqual(st[3]["wait"]["by"], 2)
        self.assertIn("rack_aisle_A", st[3]["wait"]["reason"])

        # mate2 가 통로 안(A_C 근처)에서 라이다 정지(SCAN_PAUSE)하더라도 rack_aisle_A 예약이 조기 해제되면 안 됨!
        cmd2 = drv.active[2]["no"]
        ac_pose = (self.g.nodes["A_C"].x, self.g.nodes["A_C"].y, 0.0)
        cur2 = RouteCursor(drv.active[2]["poses"])
        mgr.on_scan_block(2, cmd2, "진행 경로의 장애물 감지", "통로 중앙", cursor=cur2)
        drv.acknowledge_cancel(2, clock, stop_pose=ac_pose)
        mgr.tick()
        self.assertIn(2, mgr.tm.zone_holder.get("rack_aisle_A", set()))
        self.assertNotIn(3, drv.active, "라이다 정지 중인 로봇의 통로에 반대편 로봇이 진입하면 안 됨")

        # 라이다 해제 → mate2 가 A_E 도착 후 호출 완료하고 I_E 남쪽으로 빠져나가 통로를 비우면 mate3 가 비로소 진입!
        rem = [ac_pose, *drv.nav_history[-1]["poses"][-6:]]
        mgr.on_scan_clear(2, rem, wall_ratio=0.92)
        while 2 in drv.active:
            drv.complete_active_with_rpp(2, clock)
            mgr.tick()
        self.assertEqual(mgr.robots[2].state, "REGISTERING")
        # mate2 가 아직 A_E(rack_aisle_A 안)에 서 있으므로 mate3 는 계속 대기
        self.assertNotIn(3, drv.active)

        # mate2 호출 완료 → 귀환 이동으로 rack_aisle_A 를 완전히 벗어나면 mate3 가 자동 출발하여 A_W 완주!
        mgr.follow(t2["id"], {**admin, "action": "done"})
        steps_guard = 0
        while mgr.robots[3].state != "REGISTERING" and steps_guard < 30:
            steps_guard += 1
            for rid in list(drv.active.keys()):
                drv.complete_active_with_rpp(rid, clock)
            mgr.tick()
        self.assertEqual(mgr.robots[3].state, "REGISTERING")
        self.assertLess(
            math.dist(mgr.tasks[t3["id"]].actual_xy, (self.g.nodes["A_C"].x, self.g.nodes["A_C"].y)),
            0.06,
        )

        # 운용 감사 로그(주행 기록) 필수 필드 검증
        audits = mgr.log_list(event_type="주행 기록")["logs"]
        self.assertGreaterEqual(len(audits), 2)
        sample = audits[0]["detail"]
        for key in (
            "map_version", "profile", "outcome", "actual_xy", "actual_yaw_deg",
            "tf_stamp_ns", "cmd_sign_flips", "error_code", "reserved_nodes", "reserved_zones",
        ):
            self.assertIn(key, sample)
        self.assertTrue(sample["map_version"].startswith("farm1cm:"))

    # ---------- ROS 2 메시지/액션 목표 조립 검증 ----------
    def test_ros2_followpath_goal_message_construction(self):
        try:
            from geometry_msgs.msg import PoseStamped
            from nav2_msgs.action import FollowPath
            from nav_msgs.msg import Path as NavPath
            import ros_driver  # noqa: F401
        except ImportError:
            self.skipTest("ROS 2 Jazzy / farmmate_msgs 환경이 로드되지 않아 건너뜀")

        fwd_poses, is_rev_fwd = build_segment_poses(self.g, 2, ["MATE2_START", "H_G", "H_M"])
        self.assertFalse(is_rev_fwd)
        rev_poses, is_rev_park = build_segment_poses(self.g, 2, ["MATE2_PARK", "MATE2_PC", "MATE2_START"])
        self.assertTrue(is_rev_park)

        goal = FollowPath.Goal()
        path = NavPath()
        path.header.frame_id = "map"
        for x, y, yaw in rev_poses:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            path.poses.append(ps)
        goal.path = path
        goal.controller_id = "FollowPath"
        goal.goal_checker_id = "general_goal_checker"
        self.assertGreater(len(goal.path.poses), 10)
        self.assertAlmostEqual(goal.path.poses[-1].pose.position.x, self.g.nodes["MATE2_START"].x, places=3)


if __name__ == "__main__":
    unittest.main(verbosity=2)
