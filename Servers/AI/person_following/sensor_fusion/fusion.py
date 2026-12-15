"""Project a timestamp-matched scan and associate it to the final locked target."""
from dataclasses import dataclass
import logging
from math import atan2, degrees, hypot
from time import monotonic, perf_counter

import cv2
import numpy as np

from ..geometry import Camera
from ..lidar import transform
from ..settings import read_yaml
from .mjpeg import TimestampedVideo
from .scan import BridgeScans, OPTICAL_FROM_CAMERA, RosScans, ScanBuffer, checked_transform

LOG = logging.getLogger(__name__)


@dataclass
class Projection:
    index: np.ndarray
    pixel: np.ndarray
    base: np.ndarray
    ranges: np.ndarray
    counts: dict | None = None


@dataclass
class AssociationObservation:
    track_id: int
    stamp_ns: int
    position: np.ndarray
    confirmations: int
    rays: tuple
    image_x: float


class Calibration:
    def __init__(self, path):
        data = read_yaml(path)
        self.width, self.height = int(data["image_width"]), int(data["image_height"])
        self.k = np.asarray(data["camera_matrix"]["data"], dtype=float).reshape(3, 3)
        self.d = np.asarray(data["distortion_coefficients"]["data"], dtype=float)
        if (data["distortion_model"] != "plumb_bob" or self.d.shape != (5,) or
            not np.isfinite(self.d).all() or not np.isfinite(self.k).all() or
            min(self.k[0, 0], self.k[1, 1], self.width, self.height) <= 0):
            raise ValueError("Invalid OpenCV camera calibration")
        self.camera = Camera(dict(size=[self.width, self.height], fx=self.k[0,0], fy=self.k[1,1],
                                  cx=self.k[0,2], cy=self.k[1,2], distortion=self.d.tolist(),
                                  distortion_model="plumb_bob"))
        # Restrict rays before applying the polynomial. Include the calibrated image edges.
        x, y = np.meshgrid(np.linspace(0, self.width-1, 20), np.linspace(0, self.height-1, 20))
        grid = np.stack((x.ravel(), y.ravel()), axis=-1)
        rays = cv2.undistortPoints(grid[:, None, :], self.k, self.d).reshape(-1, 2)
        self.ray_bound = np.max(np.abs(rays), axis=0) + .03

    def project(self, scan, camera_from_scan, base_from_scan):
        ranges = np.asarray(scan.ranges)
        index = np.flatnonzero(np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max))
        angle = scan.angle_min + index*scan.angle_increment
        points = np.column_stack((ranges[index]*np.cos(angle), ranges[index]*np.sin(angle), np.zeros(len(index))))
        optical = transform(points, OPTICAL_FROM_CAMERA @ camera_from_scan)
        front = optical[:, 2] > 1e-4
        counts = dict(raw=len(ranges), valid_range=len(index), camera_forward=int(front.sum()), in_image=0)
        optical, points, index = optical[front], points[front], index[front]
        in_view = np.all(np.abs(optical[:, :2]/optical[:, 2, None]) <= self.ray_bound, axis=1)
        optical, points, index = optical[in_view], points[in_view], index[in_view]
        if not len(index):
            return Projection(index, np.empty((0, 2)), points, ranges[index], counts)
        pixel = cv2.projectPoints(optical, np.zeros(3), np.zeros(3), self.k, self.d)[0].reshape(-1, 2)
        valid = ((pixel[:, 0] >= 0) & (pixel[:, 0] < self.width) &
                 (pixel[:, 1] >= 0) & (pixel[:, 1] < self.height))
        counts["in_image"] = int(valid.sum())
        return Projection(index[valid], pixel[valid], transform(points[valid], base_from_scan), ranges[index[valid]], counts)


def inside(pixel, box):
    return np.all((pixel >= box[:2]) & (pixel <= box[2:]), axis=1)


def clusters(projection, rows, scan, cfg):
    index = projection.index[rows]
    points = projection.base[rows]
    distance = projection.ranges[rows]
    splits = np.flatnonzero((np.diff(index) != 1) |
                            (np.linalg.norm(np.diff(points, axis=0), axis=1) > cfg["cluster_gap_m"]) |
                            (np.abs(np.diff(distance)) > cfg["cluster_gap_m"])) + 1
    groups = list(np.split(rows, splits))
    circular = abs(len(scan.ranges)*abs(scan.angle_increment)-2*np.pi) <= 2*abs(scan.angle_increment)
    if (len(groups) > 1 and circular and index[0] == 0 and index[-1] == len(scan.ranges)-1
        and np.linalg.norm(points[0]-points[-1]) <= cfg["cluster_gap_m"]
        and abs(distance[0]-distance[-1]) <= cfg["cluster_gap_m"]):
        groups = [np.r_[groups[-1], groups[0]], *groups[1:-1]]
    return groups


class Fusion:
    def __init__(self, cfg, association, buffer):
        self.cfg, self.association, self.buffer = cfg, association, buffer
        self.calibration = Calibration(cfg["calibration_yaml"])
        self.previous = None
        self.valid_reference = None
        self.association_debug = {}
        self.last_matched_scan_ns = None
        self.camera_stream_epoch = None
        self.last_valid = None
        self.cached = None
        static = cfg.get("static_extrinsic") or {}
        self.static = None
        if static.get("enabled") is True:
            if cfg["robot_id"] != "mate1" or any(static[k] != cfg[k] for k in (
                "robot_id", "scan_frame", "camera_frame", "base_frame"
            )):
                raise ValueError("Static extrinsic is scoped to the calibrated mate1 frame IDs")
            self.static = tuple(checked_transform(static[k]) for k in ("camera_from_scan", "base_from_scan"))
        self.using_static = False

    def match(self, frame):
        started = perf_counter()
        scan, delta, reason = self.buffer.match(frame.metadata, frame.arrival)
        return scan, delta, reason, (perf_counter()-started)*1000

    def associate(self, projected, scan, box, rivals, track_id, *, preview=False):
        cfg = self.association
        count = cfg["min_points"]
        candidates = np.flatnonzero(inside(projected.pixel, box) & (projected.base[:, 0] > 0))
        empty = np.array([], dtype=int)
        in_column = ((projected.pixel[:, 0] >= box[0]) & (projected.pixel[:, 0] <= box[2])
                     & (projected.base[:, 0] > 0))
        debug = self.association_debug = dict(raw_cluster_count=0, candidate_cluster_count=0, clusters=[],
                                             selected_clusters=[], scan_use=None,
                                             above_bbox=int((in_column & (projected.pixel[:, 1] < box[1])).sum()),
                                             below_bbox=int((in_column & (projected.pixel[:, 1] > box[3])).sum()))
        if not len(candidates):
            return candidates, empty, None, "no_target_lidar_candidate"

        last = self.previous
        if last is not None and last.track_id != track_id:
            if not preview:
                self.reset_association()
            last = None
        prior = self.valid_reference if last is not None else None
        if prior is not None and not 0 <= (scan.stamp_ns-prior.stamp_ns)/1e9 <= cfg["max_continuity_gap_s"]:
            prior = None
        group_rows = clusters(projected, candidates, scan, cfg)
        full_groups = clusters(projected, np.arange(len(projected.index)), scan, cfg)
        full_group_for_row = np.empty(len(projected.index), dtype=int)
        for i, group in enumerate(full_groups):
            full_group_for_row[group] = i
        in_target = np.zeros(len(projected.index), dtype=bool)
        in_target[candidates] = True
        summaries, interior, boundary = debug["clusters"], [], []
        box_width = max(1., box[2]-box[0])

        def continuation(position, image_x):
            elapsed = (scan.stamp_ns-prior.stamp_ns)/1e9
            allowance = min(cfg["max_jump_m"], .08+cfg["max_speed_m_s"]*elapsed)
            spatial = float(np.linalg.norm(position-prior.position))/allowance
            image = abs(image_x-prior.image_x)/.28
            return max(spatial, image)

        for number, group in enumerate(group_rows):
            pixels = projected.pixel[group]
            points = projected.base[group, :2]
            position = np.median(points, axis=0)
            center_px = np.median(pixels, axis=0)
            image_x = (center_px[0]-box[0])/box_width
            full_group = full_groups[full_group_for_row[group[0]]]
            full_pixels = projected.pixel[full_group]
            full_points = projected.base[full_group, :2]
            outside_count = int((~in_target[full_group]).sum())
            clipped = outside_count > 0
            full_width = float(np.linalg.norm(np.ptp(full_points, axis=0)))
            outside_px = np.maximum(0., np.maximum(np.asarray(box[:2])-full_pixels.min(axis=0),
                                                   full_pixels.max(axis=0)-np.asarray(box[2:])))
            shift = float(np.linalg.norm(position-prior.position)) if prior is not None else None
            rival_overlap = any(inside(pixels, rival).any() for rival in rivals)
            full_rival_overlap = clipped and any(inside(full_pixels, rival).any() for rival in rivals)
            # Limit recovery to a small horizontal overhang on a bounded foreground
            # surface that still agrees with the already confirmed target.
            keep_clipped = (clipped and prior is not None and not full_rival_overlap and
                            len(group) >= count and outside_count <= len(full_group)*.20 and
                            cfg["min_width_m"] <= full_width <= cfg["max_width_m"] and
                            0 < outside_px[0] <= min(32., .12*box_width) and outside_px[1] == 0 and
                            .15 <= image_x <= .85 and shift <= .12 and
                            full_pixels[:, 0].min() > 2 and full_pixels[:, 0].max() < self.calibration.width-3 and
                            continuation(position, image_x) <= 1)
            blocked = clipped and not keep_clipped
            reason = ("overlapping_person_boxes" if rival_overlap else
                      "surface_extends_beyond_target" if blocked else
                      "insufficient_lidar_points" if len(group) < count else None)
            summaries.append(dict(id=number, points=len(group), center_base_m=position.tolist(),
                                  center_px=center_px.tolist(), distance_m=hypot(*position),
                                  min_distance_m=float(np.min(np.linalg.norm(full_points, axis=1))),
                                  width_m=float(np.linalg.norm(np.ptp(points, axis=0))),
                                  full_points=len(full_group), outside_points=outside_count, full_width_m=full_width,
                                  prior_delta_m=shift, bbox_overhang_px=outside_px.tolist(),
                                  limited_overhang=bool(keep_clipped),
                                  score=continuation(position, image_x) if prior is not None else None,
                                  reason=reason))
            if blocked:
                boundary.append(number)
            elif len(group) >= 2:
                interior.append(number)
        debug.update(raw_cluster_count=len(group_rows), candidate_cluster_count=len(interior))
        if len(candidates) < count:
            return candidates, empty, None, "insufficient_lidar_points"
        if any(row["reason"] == "overlapping_person_boxes" for row in summaries):
            return candidates, empty, None, "overlapping_person_boxes"

        def pair(a, b):
            if full_group_for_row[group_rows[a][0]] == full_group_for_row[group_rows[b][0]]:
                return False
            first, second = summaries[a], summaries[b]
            pa, pb = (np.array(row["center_base_m"]) for row in (first, second))
            xa, xb = sorted(row["center_px"][0] for row in (first, second))
            bx = (box[0]+box[2])/2
            return (abs(first["distance_m"]-second["distance_m"]) <= .12
                    and .08 <= np.linalg.norm(pa-pb) <= .42
                    and abs(pa[1]-pb[1]) >= abs(pa[0]-pb[0])
                    and xb-xa >= max(3., .06*box_width)
                    and xa <= bx+.10*box_width and xb >= bx-.10*box_width
                    and abs((xa+xb)/2-bx) <= .23*box_width)

        pairs = [(a, b) for i, a in enumerate(interior) for b in interior[i+1:] if pair(a, b)]
        paired = {i for group in pairs for i in group}
        hypotheses = pairs + [(i,) for i in interior if i not in paired and len(group_rows[i]) >= count]
        options = []
        for ids in hypotheses:
            rows = np.concatenate([group_rows[i] for i in ids])
            points = projected.base[rows, :2]
            position = (np.mean([summaries[i]["center_base_m"] for i in ids], axis=0)
                        if len(ids) == 2 else np.median(points, axis=0))
            pixel_x = float(np.mean([summaries[i]["center_px"][0] for i in ids]))
            image_x = (pixel_x-box[0])/box_width
            width = np.linalg.norm(np.ptp(points, axis=0))
            score = continuation(position, image_x) if prior is not None else None
            if cfg["min_width_m"] <= width <= cfg["max_width_m"]:
                options.append((ids, rows, position, image_x, score))
            else:
                for i in ids:
                    summaries[i]["reason"] = "implausible_cluster_width"

        # Earlier returns or an equally deep competing return can occlude the person.
        # Only a confirmed continuation can disambiguate a clearly farther return.
        def background_is_clear(option, competitors):
            ids, _, position, _, _ = option
            return all(summaries[i]["min_distance_m"] > hypot(*position)+.12 for i in competitors if i not in ids)

        if not options:
            if boundary:
                reason = "surface_extends_beyond_target"
            elif hypotheses:
                reason = "implausible_cluster_width"
            else:
                reason = "insufficient_lidar_points"
            return candidates, empty, None, reason
        if len(options) > 1:
            plausible = [option for option in options if option[4] is not None and option[4] <= 1]
            if (len(plausible) != 1 or not background_is_clear(plausible[0], interior)):
                for row in summaries:
                    row["reason"] = row["reason"] or "ambiguous_lidar_clusters"
                return candidates, empty, None, "ambiguous_lidar_clusters"
            option = plausible[0]
        else:
            option = options[0]
        ids, selected, position, image_x, score = option
        if not background_is_clear(option, boundary):
            return candidates, empty, None, "surface_extends_beyond_target"
        # Narrow or low-support groups can still block a hypothesis near the target.
        if not background_is_clear(option, interior):
            return candidates, empty, None, "ambiguous_lidar_clusters"
        debug.update(selected_clusters=list(ids), selected_distance_m=hypot(*position), selected_score=score)
        for row in summaries:
            i = row["id"]
            row["reason"] = None if i in ids else (
                "farther_background" if background_is_clear(option, [i]) else row["reason"] or "not_selected"
            )
        if preview:
            return candidates, selected, None, None
        rays = tuple(sorted(int(ray) for ray in projected.index[selected]))
        elapsed = (scan.stamp_ns-last.stamp_ns)/1e9 if last else None
        if last and elapsed == 0:
            common = len(set(rays).intersection(last.rays))
            if common < .85*max(len(rays), len(last.rays)) or np.linalg.norm(position-last.position) > .05:
                return candidates, empty, None, "lidar_position_discontinuity"
        if last and elapsed < 0:
            return candidates, empty, None, "lidar_position_discontinuity"
        if score is not None and score > 1 or (last and 0 < elapsed <= cfg["max_continuity_gap_s"]
                and np.linalg.norm(position-last.position) > min(cfg["max_jump_m"], .08+cfg["max_speed_m_s"]*elapsed)):
            return candidates, empty, None, "lidar_position_discontinuity"
        confirmations = 1
        if last and elapsed <= cfg["max_continuity_gap_s"]:
            confirmations = last.confirmations+int(elapsed > 0)
        if elapsed != 0:
            self.previous = AssociationObservation(track_id, scan.stamp_ns, position, confirmations, rays, image_x)
        debug["scan_use"] = "reused" if elapsed == 0 else "new"
        if confirmations < cfg["confirmation_count"]:
            return candidates, selected, None, "lidar_confirmation_pending"
        if elapsed != 0:
            self.valid_reference = self.previous
        return candidates, selected, position, None

    def reset_association(self):
        self.previous = self.valid_reference = None

    def evaluate(self, frame, box, rivals, track_id, matched):
        scan, delta, reason, match_ms = matched
        metadata = frame.metadata
        epoch = metadata.get("camera_stream_epoch")
        if epoch != self.camera_stream_epoch:
            self.reset_association()
            self.last_matched_scan_ns = None
            self.camera_stream_epoch = epoch
        now = monotonic()
        same_clock = self.cfg.get("same_robot_clock") is True
        camera_age = self.buffer.ages(metadata["capture_ns"], now)
        camera_age = camera_age[1] if camera_age is not None else None
        display_scan = scan or self.buffer.recent_scan(now)
        scan_age = self.buffer.ages(display_scan.stamp_ns, now) if display_scan else None
        scan_age = scan_age[1] if scan_age is not None else None
        camera_receive_age = (now-frame.arrival)*1000
        scan_receive_age = (now-display_scan.received)*1000 if display_scan else None
        if camera_receive_age > self.cfg["max_camera_age_ms"] or (
            camera_age is not None and not 0 <= camera_age <= self.cfg["max_camera_age_ms"]
        ):
            reason = reason or "stale_camera"
        if scan is not None and (scan_age is None or not 0 <= scan_age <= self.cfg["max_scan_age_ms"]
                                 or scan_receive_age > self.cfg["max_scan_age_ms"]):
            reason = reason or "stale_lidar"
        synchronized = scan is not None and reason is None
        clock_age, clock_rtt = self.buffer.clock_diagnostics(now)
        matched_scan_use = None
        if synchronized:
            matched_scan_use = "reused" if scan.stamp_ns == self.last_matched_scan_ns else "new"
            self.last_matched_scan_ns = scan.stamp_ns
        fields = dict(camera_frame_id=metadata["frame_id"], camera_stream_epoch=epoch,
                      camera_capture_ns=str(metadata["capture_ns"]) if metadata["capture_ns"] else None,
                      camera_clock_domain=metadata["clock_domain"], camera_receive_ns=str(metadata["receive_ns"]),
                      scan_header_ns=str(display_scan.stamp_ns) if display_scan else None,
                      scan_frame_id=display_scan.frame_id if display_scan else None,
                      scan_representative_ns=str(display_scan.representative_ns) if display_scan else None,
                      scan_receive_ns=str(display_scan.receive_ns) if display_scan else None,
                      scan_bridge_receive_ns=str(display_scan.publisher_receive_ns) if display_scan and display_scan.publisher_receive_ns else None,
                      scan_time_s=display_scan.scan_time if display_scan else None,
                      time_increment_s=display_scan.time_increment if display_scan else None,
                      sync_difference_ms=delta, sensor_sync_valid=synchronized, fusion_reason=reason,
                      camera_receive_age_ms=camera_receive_age, scan_receive_age_ms=scan_receive_age,
                      scan_age_ms=scan_age, observation_age_ms=None, observation_scan_ns=None,
                      observation_evaluated_at=now, observation_expired=False, scan_use=None, matched_scan_use=matched_scan_use,
                      association_debug=None, sensor_match_reason=reason,
                      robot_clock_sample_age_ms=clock_age, robot_clock_rtt_ms=clock_rtt,
                      camera_capture_age_ms=camera_age, sensor_clock_basis="robot_realtime" if same_clock else "verified_system_realtime",
                      inference_queue_delay_ms=metadata.get("inference_queue_delay_ms"),
                      duplicate_frame_count=metadata.get("duplicate_frame_count",0),
                      dropped_frame_count=metadata.get("dropped_frame_count",0),
                      scan_buffer_count=len(self.buffer.scans), scan_buffer_capacity=self.cfg["scan_buffer_size"],
                      projection_counts=dict(raw=len(display_scan.ranges) if display_scan else 0,
                                             valid_range=0,camera_forward=0,in_image=0,candidates=0,selected=0,rejected=0),
                      projection_debug_only=not synchronized, projection_reason=None,
                      extrinsic_source=None, target_x_m=None, target_y_m=None, target_frame_id=None,
                      lidar_point_count=0, lidar_overlay=[], lidar_raw_ranges_m=[], lidar_debug=None,
                      last_valid_robot_observation=self.last_valid,
                      camera_input_fps=metadata.get("input_fps"), lidar_frequency_hz=self.buffer.frequency)
        timing = dict(timestamp_matching_ms=match_ms, lidar_projection_ms=0., point_association_ms=0.)
        if display_scan:
            self.evaluate_scan(fields, timing, frame, display_scan, box, rivals, track_id)
        if box is None or track_id is None or fields["fusion_reason"] in (
            "overlapping_person_boxes", "sensor_transform_unavailable", "calibrated_image_size_mismatch"
        ):
            self.reset_association()
        elif synchronized and fields["fusion_reason"] not in (None, "lidar_confirmation_pending"):
            # An unsuccessful scan cannot advance confirmation. A recent confirmed
            # position remains a spatial reference for the next distinct scan.
            self.previous = self.valid_reference
        return fields, timing, scan_age

    def evaluate_scan(self, fields, timing, frame, scan, box, rivals, track_id):
        calibration = self.calibration
        if frame.image.shape[:2] != (calibration.height, calibration.width):
            fields["projection_reason"] = "calibrated_image_size_mismatch"
            fields["fusion_reason"] = fields["fusion_reason"] or fields["projection_reason"]
            return
        if scan.camera_from_scan is not None and scan.base_from_scan is not None:
            extrinsic = scan.camera_from_scan, scan.base_from_scan
            fields["extrinsic_source"] = "tf2"
        elif self.static is not None:
            extrinsic = self.static
            fields["extrinsic_source"] = "mate1_static"
            if not self.using_static:
                LOG.warning("Using configured mate1 static Camera–LiDAR extrinsic")
        else:
            fields["projection_reason"] = "sensor_transform_unavailable"
            fields["fusion_reason"] = fields["fusion_reason"] or fields["projection_reason"]
            return
        self.using_static = fields["extrinsic_source"] == "mate1_static"
        started = perf_counter()
        if self.cached is None or self.cached[0] is not scan:
            self.cached = scan, calibration.project(scan, *extrinsic)
        projection = self.cached[1]
        timing["lidar_projection_ms"] = (perf_counter()-started)*1000
        started = perf_counter()
        candidate, selected = (), ()
        if fields["sensor_sync_valid"] and (box is None or track_id is None):
            fields["fusion_reason"] = "target_unavailable"
        elif fields["sensor_sync_valid"]:
            candidate, selected, position, fields["fusion_reason"] = self.associate(projection, scan, box, rivals, track_id)
            fields["association_debug"] = self.association_debug
            fields["scan_use"] = self.association_debug["scan_use"]
            if position is not None:
                fields.update(observation_age_ms=max(fields["scan_age_ms"], fields["camera_receive_age_ms"],
                                                     fields["camera_capture_age_ms"] or 0.),
                              observation_scan_ns=str(scan.stamp_ns))
                x, y = map(float, position)
                fields.update(target_x_m=x, target_y_m=y, target_frame_id=self.cfg["base_frame"],
                              lidar_point_count=len(selected))
                if fields["scan_use"] == "new" or self.last_valid is None:
                    self.last_valid = dict(target_x_m=x, target_y_m=y, distance_m=hypot(x, y),
                                           bearing_deg=degrees(atan2(y, x)), frame_id=self.cfg["base_frame"],
                                           timestamp=frame.timestamp, capture_ns=fields["camera_capture_ns"],
                                           scan_ns=str(scan.stamp_ns), bbox=list(box), track_id=track_id)
                fields["last_valid_robot_observation"] = self.last_valid
        elif box is not None and track_id is not None:
            candidate, selected, _, preview_reason = self.associate(projection, scan, box, rivals, track_id, preview=True)
            fields["association_debug"] = dict(self.association_debug, preview_only=True,
                                               preview_reason=preview_reason)
        ranges = fields["lidar_raw_ranges_m"] = projection.ranges.tolist()
        info = fields["association_debug"] or {}
        fields["lidar_debug"] = dict(raw_projected_min_m=min(ranges, default=None),
                                    raw_projected_max_m=max(ranges, default=None),
                                    candidate_point_count=len(candidate),
                                    candidate_cluster_count=info.get("candidate_cluster_count", 0),
                                    candidate_cluster_distances_m=[{"id": group["id"], "distance_m": group["distance_m"]}
                                                                   for group in info.get("clusters", [])],
                                    selected_cluster_distance_m=info.get("selected_distance_m"))
        timing["point_association_ms"] = (perf_counter()-started)*1000
        labels = np.zeros(len(projection.index), dtype=int)
        labels[list(candidate)] = 2
        labels[list(selected)] = 3 if fields["fusion_reason"] is None else 1
        fields["projection_counts"].update(projection.counts or {}, candidates=len(candidate),
                                           selected=int((labels == 3).sum()), rejected=int((labels == 2).sum()))
        fields["lidar_overlay"] = [[int(index), round(float(x), 1), round(float(y), 1), int(label)]
                                  for index, (x, y), label in zip(projection.index, projection.pixel, labels)]


class FusionVideo:
    def __init__(self, cfg, association, *, match_on_read=True):
        self.match_on_read = match_on_read
        self.buffer = ScanBuffer(cfg)
        self.fusion = Fusion(cfg, association, self.buffer)
        self.scans = None
        try:
            self.scans = BridgeScans(cfg, self.buffer) if cfg.get("scan_bridge_url") else RosScans(cfg, self.buffer)
        except ImportError:
            LOG.warning("ROS2 Python dependencies unavailable. Camera preview remains available.")
            self.buffer.error = "ros2_runtime_unavailable"
        self.video = TimestampedVideo(cfg["camera_url"])

    def read(self):
        frame = self.video.read()
        if frame is not None:
            frame.metadata["input_fps"] = self.video.input_fps
            frame.metadata["duplicate_frame_count"] = self.video.duplicates
            frame.metadata["dropped_frame_count"] = self.video.sequence_gaps + self.video.overwritten
            frame.metadata["inference_queue_delay_ms"] = (monotonic()-frame.arrival)*1000
            if self.match_on_read:
                frame.metadata["matched"] = self.fusion.match(frame)
        return frame

    def close(self):
        self.video.close()
        if self.scans is not None:
            self.scans.close()
