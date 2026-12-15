"""Geometry, conservative association, loss and controller watchdog regression tests."""
from dataclasses import replace
from datetime import datetime, timedelta, timezone
from pathlib import Path
import sys
import unittest

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
from person_following.control import LossAnalyzer, controls
from person_following.geometry import Camera
from person_following.lidar import CameraLidarEstimator, LidarSample
from controller_guard import ObservationWatchdog

OPTIONS = yaml.safe_load((ROOT/"person_following/control.yaml").read_text())["spatial"]
SHAPE = (480, 640, 3)
BOX = [260, 80, 380, 320]


class SpatialTests(unittest.TestCase):
    def test_calibrated_directions_and_missing_bearing(self):
        camera = Camera(dict(size=[640,480],fx=400,fy=400,cx=320,cy=240,
                             distortion=[.1,-.05,.01,0.,0.]))
        pixels = camera.project(np.array([[-.25,0.,1.],[.25,0.,1.]]))
        for (x,y), sign in zip(pixels,(-1,1)):
            self.assertAlmostEqual(camera.ray(x,y,SHAPE)[0], sign*.25, places=6)
        self.assertIsNone(Camera().position(BOX,SHAPE)["bearing_deg"])
        self.assertLess(camera.position([10,100,90,250], SHAPE)["bearing_deg"],0)

    def test_fusion_requires_distinct_scans_and_rejects_conflicts(self):
        camera = Camera(dict(size=[640,480],fx=400,fy=400,cx=320,cy=240))
        optical = np.array([[0.,-1,0,0],[0,0,-1,0],[1,0,0,0],[0,0,0,1]])
        sample = LidarSample(camera,(float("inf"),2.,2.,2.,2.,2.,float("inf")),-.06,.02,.1,10.,
                             10.,10.02,10.01,optical,np.eye(4))
        fusion = CameraLidarEstimator(OPTIONS["lidar"])
        self.assertEqual(fusion.estimate(sample,BOX,SHAPE,[],4).reason,"lidar_confirmation_pending")
        self.assertIsNone(fusion.estimate(replace(sample,image_stamp_s=10.018),BOX,SHAPE,[],4).value)
        next_scan = replace(sample,scan_start_s=10.1,scan_end_s=10.12,image_stamp_s=10.11)
        self.assertAlmostEqual(fusion.estimate(next_scan,BOX,SHAPE,[],4).value,2.)
        self.assertIsNone(fusion.estimate(next_scan,BOX,SHAPE,[[275,100,390,330]],4).value)
        self.assertEqual(fusion.estimate(replace(next_scan,image_stamp_s=10.3),BOX,SHAPE,[],4).reason,
                         "sensor_timestamp_mismatch")

    def test_loss_uses_multiple_recent_observations(self):
        edge = {"edge_fraction":.12,"min_outward_px_s":25}
        for xs, expected in (([100,85,70,55],"LEFT"),([530,545,560,575],"RIGHT"),([340,325,310,295],"UNKNOWN"),
                             ([70,90,65,58],"UNKNOWN")):
            loss = LossAnalyzer(OPTIONS,edge)
            for i,x in enumerate(xs):
                loss.observe(dict(timestamp=i*.05,bbox=[x-20,0,x+20,250],center_x=x))
            self.assertEqual(loss.lost(640,.2,.5)[0],expected)
            self.assertEqual(loss.lost(640,1.,.5)[0],"UNKNOWN")

    def test_offline_direction_and_ros_watchdog(self):
        data = dict(distance_m=1.8, distance_method="camera_lidar_fusion", bearing_deg=12., image_region="RIGHT")
        self.assertEqual(controls(OPTIONS,data,visible=True,source_mode="offline",data_age_ms=None)["control_status"],"STOP")
        self.assertEqual(controls(OPTIONS,data,visible=True,source_mode="ros",data_age_ms=20)["control_status"],"ALIGN")
        data["bearing_deg"] = 0.
        control = controls(OPTIONS,data,visible=True,source_mode="ros",data_age_ms=20)
        self.assertAlmostEqual(control["distance_error_m"],.8)
        self.assertEqual(control["control_status"],"REDUCE_DISTANCE")
        now = datetime.now(timezone.utc)
        packet = dict(data, **control, robot_id="pinky",frame_index=3,target_state="TRACKING",target_visible=True,
                      stale=False,distance_valid=True,distance_age_ms=40,
                      capture_utc=(now-timedelta(milliseconds=20)).isoformat())
        guard = ObservationWatchdog("pinky")
        guard.receive(packet,10.,now)
        self.assertEqual(guard.current(10.1),"REDUCE_DISTANCE")
        guard.receive(packet,10.19,now+timedelta(seconds=.19))
        self.assertEqual(guard.current(10.22),"STOP")
        guard.receive(dict(packet,frame_index=4,control_input_valid=False),10.23,now)
        self.assertEqual(guard.current(10.23),"STOP")


if __name__ == "__main__":
    unittest.main()
