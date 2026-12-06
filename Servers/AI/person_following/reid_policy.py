"""Frame-local appearance gating at the actual Deep OC-SORT association boundary."""
from dataclasses import dataclass
from math import hypot
from time import perf_counter

import numpy as np
from ultralytics.trackers.utils import matching

from pipeline import ExternalDeepOCSORT
from review_groups import overlap


POLICIES = ("tracking_only", "every_frame", "periodic_2", "periodic_5", "event_driven", "hybrid")


@dataclass(frozen=True)
class AppearancePolicy:
    mode: str = "every_frame"
    overlap_iou: float = 0.20
    center_proximity: float = 0.10
    hold_s: float = 0.25
    verify_s: float = 0.50
    cost_margin: float = 0.08
    cost_headroom: float = 0.10

    def __post_init__(self):
        if self.mode not in POLICIES:
            raise ValueError(f"Unknown Re-ID policy: {self.mode}")
        if not all(0 <= value <= 1 for value in
                   (self.overlap_iou, self.center_proximity, self.cost_margin, self.cost_headroom)):
            raise ValueError("Overlap, center and cost thresholds must lie in [0, 1]")
        if not (0 <= self.hold_s < float("inf") and 0 < self.verify_s < float("inf")):
            raise ValueError("Invalid Re-ID time interval")


class AppearanceGate:
    def __init__(self, policy):
        self.policy = policy
        self.last_reid = None
        self.hold_until = None

    def decide(self, frame, target, detections, motion):
        mode = self.policy.mode
        reasons = []
        elapsed = None if self.last_reid is None else frame.timestamp - self.last_reid
        active = self.hold_until is not None and frame.timestamp < self.hold_until
        if mode != "tracking_only" and detections:
            if target.initial and target.initial[0] == frame.index:
                reasons.append("initialization")
            if target.state in {"LOST", "RECOVERY_CANDIDATE"}:
                reasons.append("lost_reappearance")
            if mode == "every_frame":
                reasons.append("every_frame")
            elif mode in {"periodic_2", "periodic_5"}:
                if frame.index % int(mode[-1]) == 0:
                    reasons.append("periodic")
            elif target.state == "TRACKING":
                for event in ("crossing", "association_ambiguity", "track_id_change"):
                    if motion.get(event):
                        reasons.append(event)
                if reasons:
                    self.hold_until = frame.timestamp + self.policy.hold_s
                    active = True
                elif active:
                    reasons.append("event_hold")
                if mode == "hybrid" and (elapsed is None or elapsed >= self.policy.verify_s):
                    reasons.append("periodic_verification")
        return dict(trigger_reasons=reasons, event_active=active or any(reason in reasons for reason in ("initialization", "lost_reappearance", "periodic_verification")), time_since_last_reid=elapsed, **motion)


class GatedDeepOCSORT(ExternalDeepOCSORT):
    """Run the installed update once and attach new features before its first assignment."""

    def __init__(self, policy):
        super().__init__(policy.mode != "tracking_only")
        self.policy = policy
        self.use_appearance = False
        self.pending = None

    def frame_with_gate(self, detections, image, target, callback):
        self.pending = (detections, target, callback)
        self.batches = []
        self.use_appearance = False
        try:
            return super().frame(detections, image, None)
        finally:
            self.pending = None
            self.batches.clear()

    def init_track(self, results, img=None):
        tracks = super().init_track(results, img)
        if self.pending is not None:
            self.batches.append(tracks)
        return tracks

    def _fuse_appearance(self, dists, tracks, detections, iou_dists=None):
        if not self.use_appearance:
            return dists
        return super()._fuse_appearance(dists, tracks, detections, iou_dists)

    def _pre_first_associate(self, pool, unconfirmed, image, results_high):
        super()._pre_first_associate(pool, unconfirmed, image, results_high)
        if self.pending is None:
            return
        detections, target, callback = self.pending
        motion = dict(crossing=False, association_ambiguity=False, track_id_change=False,
                      target_bbox_overlap=None, target_center_proximity=None,
                      motion_best_cost=None, motion_cost_gap=None, motion_competitor_gap=None)
        start = perf_counter()
        if detections and target.state == "TRACKING" and self.policy.mode in {"event_driven", "hybrid"}:
            motion.update(self.motion_evidence(pool, unconfirmed, detections, image, target.lock_id))
        vectors = callback(motion, (perf_counter() - start) * 1000)
        if vectors is not None:
            for batch in self.batches:
                for detection in batch:
                    vector = vectors[detection.idx]
                    if np.isfinite(vector).all():
                        detection.update_features(vector, detection.score)
            self.use_appearance = True

    def motion_evidence(self, pool, unconfirmed, detections, image, lock_id):
        high = self.batches[0]
        row = next((i for i, track in enumerate(pool) if track.track_id == lock_id), None)
        target_box = None
        best = gap = competitor = None
        changed, ambiguous = True, False
        if row is not None:
            target_box = pool[row].xyxy
            if high:
                # Exactly the installed first-pass cost before the appearance term.
                costs = self.get_dists(pool, high)
                matches, _, _ = matching.linear_assignment(costs, thresh=self.args.match_thresh)
                assigned = next((j for i, j in matches if i == row), None)
                changed = assigned is None
                ranked = np.argsort(costs[row], kind="stable")
                j = int(ranked[0])
                best = float(costs[row, j])
                gap = float(costs[row, ranked[1]] - best) if len(ranked) > 1 else None
                rivals = np.delete(costs[:, j], row)
                competitor = float(rivals.min() - best) if rivals.size else None
                limit = self.args.match_thresh
                ambiguous = (best >= limit - self.policy.cost_headroom or
                             gap is not None and gap <= self.policy.cost_margin or
                             competitor is not None and competitor <= self.policy.cost_margin or
                             assigned is not None and assigned != j)
                if assigned is not None:
                    target_box = detections[high[assigned].idx]["bbox"]
        else:
            unconfirmed_target = next((track for track in unconfirmed if track.track_id == lock_id), None)
            if unconfirmed_target is not None:
                target_box = unconfirmed_target.xyxy
        if target_box is None:
            return dict(track_id_change=bool(changed), association_ambiguity=bool(ambiguous))
        diagonal = hypot(*image.shape[:2])
        ranked_boxes = sorted(((overlap(target_box, d["bbox"]), pos) for pos, d in enumerate(detections)), reverse=True)
        primary = ranked_boxes[0][1]
        left, top, right, bottom = target_box
        others = [d["bbox"] for pos, d in enumerate(detections) if pos != primary]
        iou = max((overlap(target_box, box) for box in others), default=0.0)
        distance = min((hypot(left + right - x1 - x2, top + bottom - y1 - y2) / (2 * diagonal)
                        for x1, y1, x2, y2 in others), default=None)
        crossing = bool(others) and (iou >= self.policy.overlap_iou or
                                       distance is not None and distance <= self.policy.center_proximity)
        return dict(crossing=bool(crossing), association_ambiguity=bool(ambiguous),
                    track_id_change=bool(changed), target_bbox_overlap=float(iou),
                    target_center_proximity=distance, motion_best_cost=best, motion_cost_gap=gap,
                    motion_competitor_gap=competitor)
