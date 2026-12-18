"""Match a capture-time camera pose to the configured directed inspection lanes."""
from __future__ import annotations

import math


def _finite(value):
    return type(value) in (int, float) and math.isfinite(value)


class InspectionMap:
    def __init__(self, layout):
        self.layout = layout or {}
        self.lanes = []
        self.faces = {}
        for rack in self.layout.get("racks", []):
            for face, label in rack["faces"].items():
                self.faces[(rack["id"], face)] = (rack["label"], label)
        for lane in self.layout.get("lanes", []):
            parts = []
            distance = 0
            for start, end in zip(lane["points"], lane["points"][1:]):
                dx, dy = end[0] - start[0], end[1] - start[1]
                length = math.hypot(dx, dy)
                if not length:
                    raise ValueError("Inspection lane has a zero-length edge")
                parts.append((*start, dx / length, dy / length, length, distance))
                distance += length
            forward, reverse = (tuple(lane[key]) if lane[key] else None for key in ("forward", "reverse"))
            if any(face is not None and face not in self.faces for face in (forward, reverse)):
                raise ValueError("Inspection lane refers to an unknown rack face")
            self.lanes.append((parts, distance, forward, reverse))

    def locate(self, metadata):
        if self.layout.get("verified") is not True or metadata.get("pose_valid") is not True:
            return None
        side = metadata.get("camera_side")
        if side not in ("left", "right") or metadata.get("coordinate_frame") != self.layout["coordinate_frame"]:
            return None
        x, y, yaw, capture, pose = (metadata.get(k) for k in ("x", "y", "yaw", "capture_timestamp", "pose_timestamp"))
        if not all(map(_finite, (x, y, yaw, capture, pose))) or not 0 <= capture - pose <= self.layout["max_pose_age_s"]:
            return None

        # The sender uses the robot map. Use the same inverse transform as FM navigation.
        vx, vy = math.cos(yaw), math.sin(yaw)
        transform = self.layout.get("transforms", {}).get(str(metadata.get("robot_id")))
        if transform:
            (a, b), (c, d) = transform["inverse"]
            u, v = x - transform["offset"][0], y - transform["offset"][1]
            x, y = a * u + b * v, c * u + d * v
            vx, vy = a * vx + b * vy, c * vx + d * vy
            norm = math.hypot(vx, vy)
            vx, vy = vx / norm, vy / norm
        # Mirroring the camera side exchanges which face a given heading sees.
        if side == "right":
            vx, vy = -vx, -vy
        margin = self.layout["turn_margin_m"]
        alignment = math.cos(math.radians(self.layout["heading_tolerance_deg"]))
        matches = set()
        for parts, length, forward, reverse in self.lanes:
            for ax, ay, ux, uy, segment, offset in parts:
                dx, dy = x - ax, y - ay
                along = dx * ux + dy * uy
                if not 0 <= along <= segment or not margin <= along + offset <= length - margin:
                    continue
                if abs(dx * uy - dy * ux) > self.layout["max_offset_m"]:
                    continue
                direction = ux * vx + uy * vy
                if direction >= alignment:
                    matches.add(forward)
                elif direction <= -alignment:
                    matches.add(reverse)
        return next(iter(matches)) if len(matches) == 1 else None

    def describe(self, rack, face):
        labels = self.faces.get((rack, face))
        if labels:
            return {"rack_id": rack, "face_id": face, "rack_label": labels[0], "face_label": labels[1]}
        return None
