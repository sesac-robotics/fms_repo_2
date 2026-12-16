"""Apply the 026 scan guard to ordinary forward FollowPath segments."""

import math
import os
import time
from pathlib import Path

import numpy as np
import yaml
from action_msgs.msg import GoalStatus
from nav2_msgs.action import FollowPath
from nav_msgs.msg import OccupancyGrid
from PIL import Image
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException

from footprint import FOOT
from scan_monitor import PoseSample, ScanPathMonitor

END_TOL_M = float(os.environ.get("FM_PATH_END_TOL", "0.14"))   # 041: 경로 끝을 이만큼 안에서 지나치면 도착 (관제 ARRIVE_R 0.15 안)
TRACK_GIVEUP_S = float(os.environ.get("FM_TRACK_GIVEUP_S", "8"))  # 041: 경로 위치 미확인으로 이만큼 서 있으면 실패 → 관제 재시도 · STUCK


class GuardMap:
    def __init__(self, directory):
        directory = Path(directory)
        settings = yaml.safe_load((directory / "map_farm_1cm.yaml").read_text())
        self.resolution = float(settings["resolution"])
        self.origin_x, self.origin_y, angle = map(float, settings["origin"])
        if abs(angle) > 1e-6 or settings.get("mode", "trinary") != "trinary":
            raise ValueError("라이다 감시는 회전 없는 trinary 지도가 필요합니다")
        with Image.open(directory / settings["image"]) as image:
            intensity = np.asarray(image.convert("L"), dtype=float)[::-1, :] / 255.0
        occupancy = intensity if settings.get("negate", 0) else 1.0 - intensity
        self.grid = np.where(occupancy > settings["occupied_thresh"], 100,
                             np.where(occupancy < settings["free_thresh"], 0, -1)).astype(np.int8)

    def matches(self, msg):
        info = msg.info
        p, q = info.origin.position, info.origin.orientation
        return (msg.header.frame_id == "map" and (info.height, info.width) == self.grid.shape
                and abs(info.resolution - self.resolution) < 1e-5
                and abs(p.x - self.origin_x) < 1e-4 and abs(p.y - self.origin_y) < 1e-4
                and max(abs(q.x), abs(q.y), abs(q.z), abs(abs(q.w) - 1.0)) < 1e-5
                and np.array_equal(np.asarray(msg.data, dtype=np.int8), self.grid.ravel()))


class ScanFollow:
    def __init__(self, driver, bot, occ_map, qos, static_qos, yaw_of):
        self.driver, self.bot, self.map, self.yaw_of = driver, bot, occ_map, yaw_of
        self.tf = Buffer()
        self.monitor = ScanPathMonitor(bot.id, FOOT, occ_map=occ_map)
        self.map_ok = False
        self.motion = None
        ns = f"/mate{bot.id}"
        driver.create_subscription(TFMessage, f"{ns}/tf", self._dynamic_tf, qos)
        driver.create_subscription(TFMessage, f"{ns}/tf_static", self._static_tf, static_qos)
        driver.create_subscription(OccupancyGrid, f"{ns}/map", self._map, static_qos)
        driver.create_subscription(LaserScan, f"{ns}/scan", self._scan, qos)

    def _dynamic_tf(self, msg):
        for transform in msg.transforms:
            self.tf.set_transform(transform, "robot")

    def _static_tf(self, msg):
        for transform in msg.transforms:
            self.tf.set_transform_static(transform, "robot")

    def _map(self, msg):
        self.map_ok = self.map.matches(msg)
        self.driver.m.robot_sent(self.bot.id, "SCAN_MAP", {"ok": self.map_ok})

    def _pose(self, frame, child, stamp):
        transform = self.tf.lookup_transform(frame, child, stamp).transform
        p = transform.translation
        return (p.x, p.y, self.yaw_of(transform.rotation))

    def _scan(self, msg):
        stamp = Time.from_msg(msg.header.stamp)
        try:
            pose = self._pose("map", "base_footprint", stamp)
            sensor = self._pose("base_footprint", msg.header.frame_id.lstrip("/"), stamp)
            odom = self._pose("odom", "base_footprint", stamp)
        except TransformException:
            return
        self.monitor.update_pose(PoseSample(stamp.nanoseconds, pose[:2], pose[2], odom))
        self.monitor.receive_scan(stamp_ns=stamp.nanoseconds, rx_mono=time.monotonic(),
                                  angle_min=msg.angle_min, angle_increment=msg.angle_increment,
                                  range_min=msg.range_min, range_max=msg.range_max, ranges=msg.ranges,
                                  capture_map_pose=pose, sensor_offset_xy_yaw=sensor)

    def start(self, no, path):
        if not self.driver.m.scan_started(self.bot.id, no):
            return
        triples = [(p.pose.position.x, p.pose.position.y, self.yaw_of(p.pose.orientation)) for p in path.poses]
        self.monitor.track_path(triples)
        self.monitor.clear_since_mono = None
        self.motion = {"no": no, "path": path, "phase": "waiting", "handle": None,
                       "resume": False, "completed": False}

    def _reason(self, now, clock):
        return self.monitor.evaluate(now, clock) if self.map_ok else "로봇 지도 확인 대기"

    def _tracking_detail(self):
        cursor, pose = self.monitor.cursor, self.monitor.latest_pose
        detail = {}
        if pose is not None:
            detail["pose"] = [round(value, 3) for value in (*pose.xy, pose.yaw)]
        if cursor is not None:
            detail.update(path_progress_m=round(cursor.progress, 3), matched=cursor.matched, pose_jump=cursor.lost)
            if cursor.nearest_point is not None:
                detail["path_xy"] = [round(value, 3) for value in cursor.nearest_point]
                detail["path_offset_cm"] = round(cursor.distance_to_path * 100, 1)
        if self.monitor.scan_data is not None:
            detail["scan_age_s"] = round(time.monotonic() - self.monitor.scan_rx_mono, 3)
        return detail

    def _wait_for_scan(self, motion, reason):
        trigger = self.monitor.trigger if self.map_ok else "map"
        self.driver.m.scan_wait(self.bot.id, motion["no"], reason, self.monitor.last_hit,
                                trigger=trigger, tracking=self._tracking_detail())
        return trigger

    def _past_end(self):
        """041: 경로를 다 가고 끝점을 조금 지나침 (12-16 mate2 R2 12cm) → 경로 이탈이 아니라 도착"""
        cursor, pose = self.monitor.cursor, self.monitor.latest_pose
        if cursor is None or pose is None or cursor.lost or not cursor.points:
            return False
        if len(cursor.points) < 2 or cursor.distance[-1] - cursor.progress > 0.03:
            return False
        (ax, ay), (ex, ey) = cursor.points[-2], cursor.points[-1]
        seg = math.hypot(ex - ax, ey - ay)
        beyond = ((pose.xy[0] - ex) * (ex - ax) + (pose.xy[1] - ey) * (ey - ay)) / seg if seg > 1e-6 else 0.0
        return beyond > 0.03 and math.dist(pose.xy, (ex, ey)) <= END_TOL_M     # 끝점 앞에서는 Nav2 도착 판정에 맡김

    def tick(self):
        motion = self.motion
        if motion is None:
            return
        now, clock = time.monotonic(), self.driver.get_clock().now().nanoseconds
        if self.map_ok and self._past_end():
            if motion["phase"] in ("pending", "running"):
                motion["phase"], motion["arrived"] = "canceling", True
                if motion["handle"] is not None:
                    self._cancel(motion)
                return
            if motion["phase"] == "waiting":
                self._arrived(motion)
                return
            if motion["phase"] == "canceling":
                motion["arrived"] = True
                return
        reason = self._reason(now, clock)
        if reason and self.monitor.trigger == "path_tracking" and motion["phase"] == "waiting":
            since = motion.setdefault("track_since", now)
            if now - since >= TRACK_GIVEUP_S:
                self.driver.m.robot_sent(self.bot.id, "SCAN_GIVEUP", {"no": motion["no"], "reason": reason,
                                         "sec": round(now - since, 1), "tracking": self._tracking_detail()})
                return self._finish(motion, False)
        elif motion.get("track_since") is not None and not (reason and self.monitor.trigger == "path_tracking"):
            motion["track_since"] = None
        if reason:
            self.monitor.clear_since_mono = None
            trigger = self._wait_for_scan(motion, reason)
        if reason and motion["phase"] in ("pending", "running"):
            motion["phase"] = "canceling"
            motion["stop_trigger"] = trigger
            if motion["handle"] is not None:
                self._cancel(motion)
            return
        if motion["phase"] != "waiting":
            return
        if reason or not self.monitor.ready_to_resume(now, clock):
            return
        if motion["completed"]:
            return self._finish(motion, True)
        path = motion["path"]
        if motion["resume"]:
            remaining = self.monitor.cursor.remaining_poses()
            if not remaining:
                return
            path = self.driver._path_msg(self.bot, remaining)
        may = getattr(self.driver.m, "scan_may_resume", None)
        if may is not None and may(self.bot.id, motion["no"]) is False:
            self.driver.m.scan_wait(self.bot.id, motion["no"], "양보한 구간 예약 대기", trigger="obstacle")
            return                                        # 041: 교착이라 양보한 노드를 다른 로봇이 쓰는 중
        if not self.bot.fp.server_is_ready():
            self.driver.m.scan_wait(self.bot.id, motion["no"], "FollowPath 서버 응답 대기")
            return
        goal = FollowPath.Goal(path=path, controller_id="FollowPath", goal_checker_id="general_goal_checker")
        motion["phase"] = "pending"
        try:
            self.bot.fp.send_goal_async(goal).add_done_callback(lambda f: self._accepted(motion, f))
        except Exception:
            self.driver.m.scan_wait(self.bot.id, motion["no"], "FollowPath 전송 상태 미확인")

    def _cancel(self, motion):
        try:
            motion["handle"].cancel_goal_async()
        except Exception:
            self.driver.m.scan_wait(self.bot.id, motion["no"], "FollowPath 취소 전송 상태 미확인")

    def _accepted(self, motion, future):
        try:
            handle = future.result()
        except Exception:
            self.driver.m.scan_wait(self.bot.id, motion["no"], "FollowPath 수락 응답 미확인")
            return
        if handle is None or not handle.accepted:
            return self._finish(motion, False)
        motion["handle"] = handle
        if motion["phase"] == "canceling":
            self._cancel(motion)
        else:
            motion["phase"] = "running"
            self.driver.m.scan_running(self.bot.id, motion["no"])
        try:
            handle.get_result_async().add_done_callback(lambda f: self._terminal(motion, f))
        except Exception:
            self.driver.m.scan_wait(self.bot.id, motion["no"], "FollowPath 종료 응답 미확인")

    def _terminal(self, motion, future):
        try:
            result = future.result()
            status = result.status if result is not None else None
        except Exception:
            status = None
        if status not in (GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_SUCCEEDED):
            self.driver.m.scan_wait(self.bot.id, motion["no"], "FollowPath 종료 응답 미확인")
            return
        if motion.get("arrived"):
            return self._arrived(motion)
        reason = self._reason(time.monotonic(), self.driver.get_clock().now().nanoseconds)
        hold = (reason is not None if status == GoalStatus.STATUS_SUCCEEDED
                else reason is not None and self.map_ok and self.monitor.trigger == "obstacle"
                and status == GoalStatus.STATUS_ABORTED)
        if hold:
            trigger = self._wait_for_scan(motion, reason)
            motion.setdefault("stop_trigger", trigger)
        if motion["phase"] == "canceling" or hold:
            motion.update(phase="waiting", handle=None, resume=True, completed=status == GoalStatus.STATUS_SUCCEEDED)
            self.driver.m.robot_sent(self.bot.id, "SCAN_STOPPED", {"no": motion["no"], "status": status,
                                     "trigger": motion.pop("stop_trigger", None), "tracking": self._tracking_detail()})
            return
        self._finish(motion, status == GoalStatus.STATUS_SUCCEEDED)

    def _arrived(self, motion):
        self.driver.m.robot_sent(self.bot.id, "PATH_END_OVERSHOOT", {"no": motion["no"], "tracking": self._tracking_detail()})
        self._finish(motion, True)

    def _finish(self, motion, ok):
        if self.motion is not motion:
            return                                        # 041: 이미 끝난 옛 주행의 늦은 응답
        self.motion = None
        self.monitor.clear_tracking()
        self.driver.m.scan_finished(self.bot.id, motion["no"], ok)
