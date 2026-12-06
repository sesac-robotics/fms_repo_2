from collections import deque
from dataclasses import replace
from datetime import datetime, timezone
from io import BytesIO
from pathlib import Path
from threading import Condition, Event
from time import monotonic, time_ns
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from experiments.person_following.control_interface.controller_guard import ObservationWatchdog
from person_following.control import controls
from person_following.sensor_fusion.fusion import Fusion, Projection, clusters
from person_following.sensor_fusion.mjpeg import CLOCK, TimestampedVideo, parts
from person_following.sensor_fusion.scan import Scan, ScanBuffer, load_source
from person_following.session import Session
from person_following.settings import PACKAGE, read_yaml
from person_following.video import Frame

CONFIG = PACKAGE/"sensor_fusion/mate1.yaml"
SPATIAL = read_yaml(PACKAGE/"control.yaml")["spatial"]
IMAGE = np.zeros((480, 640, 3), dtype=np.uint8)
BOX = [170, 90, 450, 460]


def config():
    return dict(load_source(read_yaml(CONFIG)["sources"][0], CONFIG), sync_wait_ms=0, system_clocks_verified=True)


def scan_at(ts, ranges=None, **kw):
    values = np.full(360, np.inf) if ranges is None else ranges
    return Scan(ts, "rplidar_link", -np.pi, np.pi/180, .08, 8, .10, .10/360, tuple(values),
                time_ns(), monotonic(), **kw)


def make_frame(ns):
    return Frame(0, .1, IMAGE, 0., monotonic(), metadata=dict(frame_id=12, capture_ns=ns,
                                                             clock_domain=CLOCK, receive_ns=time_ns()))


class ProjectionTests(unittest.TestCase):
    def setUp(self):
        cfg = config()
        cfg["static_extrinsic"]["enabled"] = True
        self.buffer = ScanBuffer(cfg)
        self.fusion = Fusion(cfg, SPATIAL["lidar"], self.buffer)
        self.now = time_ns()

    def test_projection_yaw_and_bearing(self):
        ranges = np.full(360, np.inf)
        ranges[[0, 5, 180, 355]] = 1.5
        ranges[10] = np.nan
        ranges[13] = .01
        projection = self.fusion.calibration.project(scan_at(self.now, ranges), *self.fusion.static)
        self.assertEqual(list(projection.index), [0, 5, 355])
        self.assertGreater(projection.base[1,1], 0)
        self.assertLess(projection.pixel[1,0], projection.pixel[0,0])
        self.assertLess(projection.base[2,1], 0)
        self.assertGreater(projection.pixel[2,0], projection.pixel[0,0])

    def test_original_coordinates_required(self):
        frame = replace(make_frame(self.now-60_000_000), image=np.zeros((480, 480, 3), np.uint8))
        scan = scan_at(self.now-100_000_000)
        fields, _, _ = self.fusion.evaluate(frame, BOX, [], 1, (scan, 0., None, 0.))
        self.assertEqual(fields["fusion_reason"], "calibrated_image_size_mismatch")

    def test_seam_and_two_legs(self):
        ranges = np.full(360, np.inf)
        ranges[[358, 359, 0, 1, 2]] = 1.5
        stamp = self.now-200_000_000
        scan = scan_at(stamp, ranges)
        projected = self.fusion.calibration.project(scan, *self.fusion.static)
        self.assertEqual(len(clusters(projected, np.arange(5), scan, SPATIAL["lidar"])), 1)
        ranges[:] = np.inf
        ranges[[6, 7, 8, 352, 353, 354]] = 1.5
        for i in range(2):
            scan = scan_at(stamp+i*100_000_000, ranges)
            frame = make_frame(scan.representative_ns)
            fields, _, _ = self.fusion.evaluate(frame, BOX, [], 1, (scan, 0., None, 0.))
        self.assertEqual(fields["lidar_point_count"], 6)
        self.assertAlmostEqual(fields["target_y_m"], 0, places=5)
        self.assertIsNone(fields["fusion_reason"])

    def test_person_overlap_background_and_obstacle(self):
        scan = scan_at(self.now-100_000_000)
        group_a = [[1.3, -.08, 0], [1.3, 0, 0], [1.3, .08, 0]]
        points = np.array(group_a+[[2.7, -.08, 0], [2.7, 0, 0], [2.7, .08, 0]])
        projection = Projection(np.array([10,11,12,25,26,27]), np.array([[201,200],[210,200],[221,200],
                                [250,200],[260,200],[270,200]]), points, points[:,0])
        self.assertEqual(self.fusion.associate(projection, scan, BOX, [[194,190,222,230]], 1)[3],
                         "overlapping_person_boxes")
        self.assertEqual(self.fusion.associate(projection, scan, BOX, [], 1)[3], "ambiguous_lidar_clusters")
        clipped = replace(projection, index=np.array([10,11,12,13,26,27]),
                          pixel=np.array([[185,200],[210,200],[221,200],[235,200],[490,200],[510,200]]),
                          base=np.array(group_a+[[1.3,.10,0],[2.7,0,0],[2.7,.08,0]]),
                          ranges=np.array([1.3]*4+[2.7]*2))
        self.assertEqual(self.fusion.associate(clipped, scan, [200,90,450,460], [], 1)[3],
                         "surface_extends_beyond_target")

    def test_insufficient_and_range_jump(self):
        ranges = np.full(360, np.inf)
        ranges[:2] = 1.5
        scan = scan_at(self.now-200_000_000, ranges)
        projection = self.fusion.calibration.project(scan, *self.fusion.static)
        self.assertEqual(self.fusion.associate(projection, scan, BOX, [], 1)[3], "insufficient_lidar_points")
        ranges[:7] = 1.5
        scan = scan_at(self.now-200_000_000, ranges)
        projection = self.fusion.calibration.project(scan, *self.fusion.static)
        self.assertEqual(self.fusion.associate(projection, scan, BOX, [], 1)[3], "lidar_confirmation_pending")
        self.assertEqual(self.fusion.associate(projection, scan, BOX, [], 1)[3], "lidar_confirmation_pending")
        ranges[:7] = 2.
        scan = scan_at(self.now-100_000_000, ranges)
        projection = self.fusion.calibration.project(scan, *self.fusion.static)
        self.assertEqual(self.fusion.associate(projection, scan, BOX, [], 1)[3], "lidar_position_discontinuity")

    def test_far_clipped_background_does_not_hide_unique_interior_cluster(self):
        indexes = np.array([10,11,12,13,40,41,42])
        pixels = np.array([[165,200],[191,200],[205,200],[215,200],
                           [290,200],[310,200],[330,200]])
        base = np.array([[3.,-.12,0],[3.,-.08,0],[3.,-.04,0],[3.,0.,0],
                         [1.5,-.08,0],[1.5,0,0],[1.5,.08,0]])
        projection = Projection(indexes,pixels,base,base[:,0])
        stamp = self.now-200_000_000
        _, selected, position, reason = self.fusion.associate(projection,scan_at(stamp),BOX,[],1)
        self.assertEqual(list(selected),[4,5,6])
        self.assertIsNone(position)
        self.assertEqual(reason,"lidar_confirmation_pending")
        _, _, position, reason = self.fusion.associate(projection,scan_at(stamp+100_000_000),BOX,[],1)
        self.assertIsNone(reason)
        np.testing.assert_allclose(position,[1.5,0.])
        nearer = base.copy()
        nearer[:4,0] = 1.3
        blocking = replace(projection,base=nearer,ranges=nearer[:,0])
        self.assertEqual(self.fusion.associate(blocking,scan_at(stamp+200_000_000),BOX,[],1)[3],
                         "surface_extends_beyond_target")

    def test_temporal_association_keeps_confirmed_target_and_rejects_foreground(self):
        pixels = np.array([[270, 220], [280, 220], [290, 220], [320, 220], [330, 220], [340, 220]])
        base = np.array([[1.5, -.08, 0], [1.5, 0, 0], [1.5, .08, 0],
                         [2.2, -.08, 0], [2.2, 0, 0], [2.2, .08, 0]])
        indexes = np.array([10, 11, 12, 25, 26, 27])
        target_only = Projection(indexes[:3], pixels[:3], base[:3], base[:3, 0])
        both = Projection(indexes, pixels, base, base[:, 0])
        for i in range(2):
            scan = scan_at(self.now+i*100_000_000)
            _, _, _, reason = self.fusion.associate(target_only, scan, BOX, [], 1)
        self.assertIsNone(reason)
        scan = scan_at(self.now+200_000_000)
        _, rows, position, reason = self.fusion.associate(both, scan, BOX, [], 1)
        self.assertIsNone(reason)
        np.testing.assert_allclose(position, [1.5, 0])
        self.assertEqual(list(rows), [0, 1, 2])
        self.assertEqual(self.fusion.association_debug["clusters"][1]["reason"], "farther_background")
        foreground = base.copy()
        foreground[3:, 0] = 1.2
        both = replace(both, base=foreground, ranges=foreground[:, 0])
        _, _, position, reason = self.fusion.associate(both, scan_at(self.now+300_000_000), BOX, [], 1)
        self.assertIsNone(position)
        self.assertEqual(reason, "ambiguous_lidar_clusters")
        _, _, position, reason = self.fusion.associate(both, scan, BOX, [[319, 215, 350, 225]], 1)
        self.assertIsNone(position)
        self.assertEqual(reason, "overlapping_person_boxes")

    def test_two_weak_legs_pair_with_balanced_centroids(self):
        indexes = np.array([10, 11, 24, 25, 26])
        points = np.array([[1.5, -.12, 0], [1.5, -.09, 0], [1.5, .08, 0], [1.5, .12, 0], [1.5, .16, 0]])
        image = np.array([[260, 310], [269, 310], [334, 311], [345, 311], [353, 311]])
        projection = Projection(indexes, image, points, points[:, 0])
        for i in range(2):
            _, rows, position, reason = self.fusion.associate(
                projection, scan_at(self.now+i*100_000_000), BOX, [], 1)
        self.assertEqual(list(rows), list(range(5)))
        self.assertIsNone(reason)
        self.assertAlmostEqual(position[1], .0075)

    def test_reuse_revalidates_box_and_keeps_original_stamp(self):
        ranges = np.full(360, np.inf)
        ranges[:7] = 1.5
        def evaluate(scan, captured=None, rivals=()):
            frame = make_frame(captured if captured is not None else scan.representative_ns)
            return self.fusion.evaluate(frame, BOX, rivals, 1, (scan, 0., None, 0.))[0]

        first = scan_at(self.now-202_000_000, ranges)
        second = scan_at(self.now-102_000_000, ranges)
        self.assertEqual(evaluate(first)["fusion_reason"], "lidar_confirmation_pending")
        self.assertEqual(evaluate(first)["fusion_reason"], "lidar_confirmation_pending")
        new = evaluate(second)
        reused = evaluate(second, second.representative_ns+21_000_000)
        self.assertEqual(new["scan_use"], "new")
        self.assertEqual(reused["scan_use"], "reused")
        self.assertEqual(reused["observation_scan_ns"], new["observation_scan_ns"])
        self.assertEqual(reused["last_valid_robot_observation"], new["last_valid_robot_observation"])
        self.assertEqual(evaluate(second, rivals=[BOX])["fusion_reason"], "overlapping_person_boxes")
        self.assertEqual(evaluate(second)["fusion_reason"], "lidar_confirmation_pending")
        stale = scan_at(self.now-310_000_000, ranges)
        self.assertIsNone(evaluate(stale, self.now-90_000_000)["target_x_m"])

    def test_minor_overhang_requires_recent_confirmed_target_and_rejects_wider_surface(self):
        base = np.array([[1.5, y, 0] for y in np.linspace(-.10, .10, 8)])
        pixels = np.array([[164,250],[192,250],[220,250],[248,250],[274,250],
                           [300,250],[326,250],[354,250]])
        p = Projection(np.arange(10,18), pixels, base, base[:,0])
        stamp = self.now-250_000_000
        self.assertEqual(self.fusion.associate(p, scan_at(stamp), BOX, [], 1)[3],
                         "surface_extends_beyond_target")
        uncut = [150, *BOX[1:]]
        self.fusion.associate(p, scan_at(stamp), uncut, [], 1)
        self.assertIsNone(self.fusion.associate(p, scan_at(stamp+100_000_000), uncut, [], 1)[3])
        scan = scan_at(stamp+200_000_000)
        _, _, measured, reason = self.fusion.associate(p, scan, BOX, [], 1)
        self.assertIsNone(reason)
        self.assertIsNotNone(measured)
        summary = self.fusion.association_debug["clusters"][0]
        self.assertEqual((summary["points"], summary["outside_points"], summary["full_points"]), (7, 1, 8))
        self.assertTrue(summary["limited_overhang"])
        wide = replace(p, pixel=np.array([[100,250], *pixels[1:]]))
        self.assertEqual(self.fusion.associate(wide, scan, BOX, [], 1)[3], "surface_extends_beyond_target")
        self.assertEqual(self.fusion.associate(p, scan, BOX, [[151,245,168,255]], 1)[3],
                         "surface_extends_beyond_target")

    def test_reused_scan_with_one_ray_change_keeps_same_reference(self):
        base = np.array([[1.5, y, 0] for y in np.linspace(-.10, .10, 9)])
        p = Projection(np.arange(10,19), np.array([[x,250] for x in range(164,390,27)]), base, base[:,0])
        stamp = self.now-230_000_000
        self.fusion.associate(p, scan_at(stamp), [150, *BOX[1:]], [], 1)
        scan = scan_at(stamp+100_000_000)
        self.assertIsNone(self.fusion.associate(p, scan, [150, *BOX[1:]], [], 1)[3])
        reference = self.fusion.valid_reference
        self.assertIsNone(self.fusion.associate(p, scan, BOX, [], 1)[3])
        self.assertEqual(self.fusion.association_debug["scan_use"], "reused")
        self.assertIs(self.fusion.valid_reference, reference)

    def test_missing_transform(self):
        self.fusion.static = None
        scan = scan_at(self.now-100_000_000)
        fields, _, _ = self.fusion.evaluate(make_frame(scan.representative_ns), BOX, [], 1,
                                            (scan, 0., None, 0.))
        self.assertEqual(fields["fusion_reason"], "sensor_transform_unavailable")

    def test_unsynchronized_scan_projects_for_debug_only(self):
        ranges = np.full(360, np.inf)
        ranges[:7] = 1.5
        scan = scan_at(self.now-100_000_000, ranges)
        self.buffer.add(scan)
        fields, _, _ = self.fusion.evaluate(make_frame(scan.representative_ns), BOX, [], 1,
                                            (None, 110., "sensor_timestamp_mismatch", 0.))
        self.assertTrue(fields["projection_debug_only"])
        self.assertGreater(fields["projection_counts"]["in_image"], 0)
        self.assertEqual(fields["projection_counts"]["selected"], 0)
        self.assertIsNone(fields["target_x_m"])
        self.assertFalse(fields["sensor_sync_valid"])

    def test_diagnostic_ranges_and_candidates_do_not_validate_unsynced_target(self):
        ranges = np.full(360, np.inf)
        ranges[:7] = 1.5
        scan = scan_at(self.now-100_000_000, ranges)
        self.buffer.add(scan)
        fields, _, _ = self.fusion.evaluate(make_frame(self.now-50_000_000), BOX, [], 1,
                                            (None, 110., "sensor_timestamp_mismatch", 0.))
        self.assertTrue(fields["association_debug"]["preview_only"])
        self.assertIsNone(self.fusion.previous)
        self.assertIsNone(fields["target_x_m"])
        self.assertEqual(fields["fusion_reason"], "sensor_timestamp_mismatch")
        self.assertGreater(fields["lidar_debug"]["candidate_point_count"], 0)
        for point, distance in zip(fields["lidar_overlay"], fields["lidar_raw_ranges_m"], strict=True):
            self.assertEqual(distance, ranges[point[0]])
            self.assertNotEqual(point[3], 3)

    def test_target_unavailable_then_reconfirmation(self):
        ranges = np.full(360, np.inf)
        ranges[:7] = 1.5
        scan = scan_at(self.now-100_000_000, ranges)
        frame = make_frame(scan.representative_ns)
        fields, _, _ = self.fusion.evaluate(frame, BOX, [], 1, (scan, 0., None, 0.))
        self.assertEqual(fields["fusion_reason"], "lidar_confirmation_pending")
        for state in ("LOST", "RECOVERY_CANDIDATE"):
            with self.subTest(state=state):
                fields, _, _ = self.fusion.evaluate(frame, None, [], None, (scan, 0., None, 0.))
                self.assertIsNone(fields["target_x_m"])
                self.assertEqual(fields["fusion_reason"], "target_unavailable")
                self.assertEqual(controls(SPATIAL, fields, visible=False, source_mode="mjpeg_lidar",
                                          data_age_ms=50)["control_state"], "STOP")
        self.assertIsNone(self.fusion.previous)


class SyncTests(unittest.TestCase):
    def setUp(self):
        self.buffer = ScanBuffer(config())
        self.now = time_ns()

    def match(self, age_ms, domain=CLOCK):
        return self.buffer.match(dict(capture_ns=self.now-age_ms*1_000_000, clock_domain=domain),
                                 monotonic(), self.now)

    def test_nearest_midpoint(self):
        older = scan_at(self.now-204_000_000)
        newer = scan_at(self.now-104_000_000)
        self.buffer.add(older)
        self.buffer.add(newer)
        scan, delta, reason = self.match(70)
        self.assertIs(scan, newer)
        self.assertAlmostEqual(delta, -15.861111, places=5)
        self.assertIsNone(reason)

    def test_robot_clock_independent_of_server_wall_time_and_bound(self):
        cfg = dict(config(), same_robot_clock=True, system_clocks_verified=False)
        buffer = ScanBuffer(cfg)
        remote = self.now + 2_000_000_000
        arrival = monotonic()
        scan = scan_at(remote-100_000_000)
        buffer.add(scan)
        meta = dict(capture_ns=scan.representative_ns, clock_domain=CLOCK)
        self.assertEqual(buffer.match(meta, arrival, self.now)[2], "robot_clock_sample_unavailable")
        buffer.observe_clock(remote, arrival-.020, arrival)
        self.assertIs(buffer.match(meta, arrival, self.now)[0], scan)
        meta["capture_ns"] = remote-290_000_000
        self.assertEqual(buffer.match(meta, arrival, self.now)[2], "stale_camera")

    def test_bounded_slow_clock_reply_and_expired_sample(self):
        cfg = dict(config(), same_robot_clock=True, system_clocks_verified=False)
        buffer = ScanBuffer(cfg)
        now = monotonic()
        buffer.observe_clock(self.now, now-.182, now)
        self.assertAlmostEqual(buffer.ages(self.now-25_000_000, now)[1], 208., places=3)
        buffer.observe_clock(self.now+20_000_000, now-.012, now+.02)
        self.assertLess(buffer.ages(self.now-25_000_000, now+.02)[1], 80.)
        # Disjoint newer interval may indicate a clock step; old narrow bounds are discarded.
        buffer.observe_clock(self.now+400_000_000, now+.03, now+.05)
        self.assertGreater(buffer.ages(self.now, now+.05)[0], 399)
        self.assertIsNone(buffer.ages(self.now, now+.351))

    def test_unavailable_incompatible_clocks_and_stale(self):
        self.assertEqual(self.match(70)[2], "lidar_unavailable")
        self.assertEqual(self.match(70, "boottime")[2], "camera_capture_timestamp_unavailable")
        self.assertEqual(self.match(301)[2], "stale_camera")
        self.buffer.add(scan_at(self.now-301_000_000))
        self.assertEqual(self.match(70)[2], "stale_lidar")
        self.buffer.add(scan_at(self.now-270_000_000))
        self.assertEqual(self.match(70)[2], "sensor_timestamp_mismatch")
        self.buffer.cfg["system_clocks_verified"] = False
        self.assertEqual(self.match(70)[2], "system_clock_unverified")

    def test_legacy_and_timestamped_multipart(self):
        ok, data = cv2.imencode(".jpg", IMAGE)
        self.assertTrue(ok)
        jpeg = data.tobytes()
        for header in (b"", f"Content-Length: {len(jpeg)}\r\nX-Frame-ID: 7\r\n".encode()):
            response = BytesIO(b"--frame\r\nContent-Type: image/jpeg\r\n"+header+b"\r\n"+jpeg+b"\r\n")
            response.headers = {"Content-Type": 'multipart/x-mixed-replace; boundary="frame"'}
            headers, payload = next(parts(response))
            self.assertTrue(payload.startswith(jpeg))
            self.assertEqual(headers.get("x-frame-id"), "7" if header else None)


    def test_camera_reconnect_rejects_old_capture_and_accepts_reset_sequence(self):
        first_read = Event()
        second_read = Event()
        source_index = iter(range(2))
        _, image = cv2.imencode(".jpg", IMAGE)

        def open_stream(*args, **kwargs):
            index = next(source_index, None)
            if index is None:
                raise OSError("test source ended")
            return BytesIO(bytes([index]))

        def stream(response):
            index = response.getvalue()[0]
            if index == 1:
                yield {"x-frame-id": "1", "x-capture-timestamp-ns": str(self.now-1),
                       "x-clock-domain": CLOCK}, image.tobytes()
            yield {"x-frame-id": "99" if index == 0 else "2",
                   "x-capture-timestamp-ns": str(self.now+index),
                   "x-clock-domain": CLOCK}, image.tobytes()
            (first_read if index == 0 else second_read).wait(2)

        with patch("person_following.sensor_fusion.mjpeg.urlopen", open_stream), patch(
            "person_following.sensor_fusion.mjpeg.parts", stream
        ):
            video = TimestampedVideo("test")
            try:
                first = video.read()
                first_read.set()
                second = video.read()
                self.assertEqual((first.index, second.index), (0, 1))
                self.assertEqual(second.metadata["camera_stream_epoch"], 2)
                self.assertEqual(second.metadata["frame_id"], 2)
                self.assertEqual(video.duplicates, 1)
            finally:
                first_read.set()
                second_read.set()
                video.close()


class ControlTests(unittest.TestCase):
    def observation(self, ns):
        base = dict(robot_id="mate1", frame_index=8, target_visible=True, distance_valid=True,
                    distance_m=1.4, distance_method="camera_lidar_fusion", target_state="TRACKING",
                    bearing_deg=3., camera_bearing_deg=-2., stale=False, distance_age_ms=40.,
                    sensor_sync_valid=True, target_frame_id="base_link", target_x_m=1.4, target_y_m=.06,
                    fusion_reason=None, last_seen={"bbox": BOX}, time_since_last_seen_s=0.,
                    scan_header_ns=str(ns-50_000_000), camera_capture_ns=str(ns-20_000_000),
                    capture_utc=datetime.fromtimestamp((ns-20_000_000)/1e9, timezone.utc).isoformat())
        base.update(controls(SPATIAL, base, visible=True, source_mode="mjpeg_lidar", data_age_ms=20.))
        return base

    def test_ros_only_watchdog_rejects_mjpeg_lidar(self):
        now = time_ns()
        data = self.observation(now)
        clock = datetime.fromtimestamp(now/1e9, timezone.utc)
        watch = ObservationWatchdog("mate1", .3, .3)
        self.assertEqual(data["control_status"], "REDUCE_DISTANCE")
        watch.receive(data, 10., clock)
        self.assertEqual(watch.current(10.), "STOP")
        self.assertEqual(watch.current(10.31), "STOP")
        watch.receive(dict(data, control_input_valid=False), 10.1, clock)
        self.assertEqual(watch.current(10.1), "STOP")

    def test_dry_run_conversion(self):
        try:
            from experiments.sensor_fusion.follow_command_dry_run import convert
        except ModuleNotFoundError as error:
            if error.name != "experiments.sensor_fusion.follow_command_dry_run":
                raise
            self.skipTest("follow_command_dry_run is missing from this checkout")
        now = time_ns()
        data = self.observation(now)
        clock = datetime.fromtimestamp(now/1e9, timezone.utc)

        class FixtureMessage:
            @classmethod
            def get_fields_and_field_types(cls):
                return {"fixture_range": "double"}
        self.assertEqual(convert(data, {"fixture_range": "distance_m"}, FixtureMessage, clock).fixture_range, 1.4)
        with self.assertRaises(ValueError):
            convert(data, {"unknown": "distance_m"}, FixtureMessage, clock)

    def test_coverage_counts_frames_and_scans_and_times_stop_from_original_deadline(self):
        session = object.__new__(Session)
        session.play = True
        session.video = None
        session.distance_coverage = deque()
        session.stop_since = session.last_ready_deadline = None
        session.fusion_max_camera_age_s = session.fusion_max_scan_age_s = .3
        first = dict(locked_track_id=4, frame_index=1, distance_valid=True,
                     observation_evaluated_at=50., observation_scan_ns="1", camera_receive_age_ms=50.,
                     camera_capture_age_ms=70., scan_age_ms=100., scan_receive_age_ms=50.)
        session.record_coverage(50., first)
        second = dict(first, frame_index=2, observation_evaluated_at=50.1, scan_age_ms=200.)
        session.record_coverage(50.1, second)
        session.record_coverage(50.1, second)
        windows, stopped_for = session.coverage_snapshot(50.3, dict(second, control_state="STOP"))
        self.assertEqual(windows["5"], dict(valid=2, total=2, ratio=1., distinct_valid_scans=1))
        self.assertAlmostEqual(stopped_for, .1, places=7)
        bad = dict(second, frame_index=3, distance_valid=False)
        session.record_coverage(50.3, bad)
        windows, stopped_for = session.coverage_snapshot(50.4, dict(bad, control_state="STOP"))
        self.assertEqual(windows["30"]["ratio"], 2/3)
        self.assertAlmostEqual(stopped_for, .2, places=7)

    def test_snapshot_safety_on_camera_or_scan_disconnect(self):
        session = object.__new__(Session)
        session.condition = Condition()
        session.source = {"mode":"mjpeg_lidar"}
        session.cfg = {"spatial":SPATIAL}
        session.error = None
        session.stopped = session.end = False
        session.play = True
        session.awaiting_live_frame = False
        session.fusion_max_camera_age_s = session.fusion_max_scan_age_s = .3
        session.jpeg = session.raw_jpeg = session.source_frames = session.source_fps = session.rate = None
        session.revision = 1
        session.timeline = []
        session.desired_distance_m = 1.
        session.last_capture = monotonic()
        session.video = SimpleNamespace(video=SimpleNamespace(ended=False))
        session.data = self.observation(time_ns())
        self.assertEqual(session.snapshot()[0]["control_state"], "FOLLOW_READY")
        session.data["scan_header_ns"] = str(time_ns()-310_000_000)
        lost_scan = session.snapshot()[0]["telemetry"]
        self.assertEqual(lost_scan["control_state"], "STOP")
        self.assertTrue(lost_scan["observation_expired"])
        for field in ("distance_m", "bearing_deg", "target_x_m", "target_y_m", "target_frame_id"):
            self.assertIsNone(lost_scan[field])
        session.data = self.observation(time_ns())
        session.video.video.ended = True
        disconnected = session.snapshot()[0]["telemetry"]
        self.assertEqual(disconnected["control_state"], "STOP")
        self.assertEqual(disconnected["target_state"], "LOST")
        self.assertFalse(disconnected["sensor_sync_valid"])


if __name__ == "__main__":
    unittest.main()
