"""Summarize persisted inspection objects across every stored session of a patrol."""
from __future__ import annotations

import json

CLASSES = {
    "ripeness": ("ripe", "semiripe", "unripe"),
    "disease": ("정상", "잿빛곰팡이병", "흰가루병"),
}
EXTRA = ("uncertain", "failed", "not_inspected")
OBJECTS = """
    WITH patrol_objects AS (
        SELECT o.*, ROW_NUMBER() OVER (PARTITION BY o.object_uuid ORDER BY o.finalized, o.session_id) AS occurrence
        FROM StrawberryObject o JOIN StrawberrySession s USING(session_id)
        WHERE s.phase = 'STORED' AND s.task_id = ?
    )
"""


def group():
    return {"finalized_count": 0, "frames": 0, "completed_count": 0, "failed_count": 0,
            "uncertain_count": 0, "not_inspected_count": 0,
            "attributes": {kind: dict.fromkeys(labels + EXTRA, 0) for kind, labels in CLASSES.items()}}


def bucket(attr, kind):
    if not attr.get("state") or attr.get("inspection_executed") is False:
        return "not_inspected"
    if attr["state"] == "FAILED":
        return "failed"
    if attr["state"] == "COMPLETED":
        values = (attr.get("result") or {}).get("attributes") or {}
        label = values.get("ripeness", {}).get("label") if kind == "ripeness" else values.get("class_name")
        if label in CLASSES[kind]:
            return label
    return "uncertain"


OBSERVATIONS = OBJECTS + """SELECT rack_id,face_id,json_extract(result,'$.attributes')
                           FROM patrol_objects WHERE occurrence=1"""


def summarize(rows, sessions):
    farm, unclassified = group(), group()
    racks, faces, paths = {}, {}, []
    verified = False
    for session in reversed(sessions):
        layout = json.loads(session["inspection_map"]) if session["inspection_map"] else {}
        verified |= bool(layout.get("verified"))
        for rack in layout.get("racks", []):
            rack_id = rack["id"]
            racks.setdefault(rack_id, dict(group(), id=rack_id, label=rack["label"]))
            for face, label in rack["faces"].items():
                faces.setdefault((rack_id, face), dict(group(), rack_id=rack_id, id=face, label=label,
                                                     inspection_status="unconfigured"))
        for lane in layout.get("lanes", []):
            for direction in ("forward", "reverse"):
                face = lane[direction]
                if face:
                    points = lane["points"] if direction == "forward" else lane["points"][::-1]
                    path = {"rack_id": face[0], "face_id": face[1], "points": points,
                            "verified": layout["verified"], "nodes": lane["nodes"]}
                    if path not in paths:
                        paths.append(path)
        if not layout.get("verified"):
            continue
        coverage = json.loads(session["coverage"]) if session["coverage"] and session["phase"] == "STORED" else {}
        for rack in layout["racks"]:
            for face in rack["faces"]:
                face_group = faces[rack["id"], face]
                frames = coverage.get(f'{rack["id"]}/{face}', 0)
                face_group["frames"] += frames
                if frames and session["completion"] != "completed":
                    face_group["inspection_status"] = "partial"
                elif frames and face_group["inspection_status"] != "partial":
                    face_group["inspection_status"] = "inspected"
                elif face_group["inspection_status"] == "unconfigured" and session["phase"] in ("STORED", "FAILED"):
                    face_group["inspection_status"] = "not_inspected"

    for rack, face, attributes in rows:
        attributes = json.loads(attributes or "{}")
        states = {kind: bucket(attributes.get(kind) or {}, kind) for kind in CLASSES}
        location_groups = (racks[rack], faces[rack, face]) if (rack, face) in faces else (unclassified,)
        for aggregate in (farm, *location_groups):
            aggregate["finalized_count"] += 1
            aggregate["completed_count"] += all(states[kind] in CLASSES[kind] for kind in CLASSES)
            aggregate["failed_count"] += "failed" in states.values()
            aggregate["uncertain_count"] += "uncertain" in states.values()
            aggregate["not_inspected_count"] += "not_inspected" in states.values()
            for kind, state in states.items():
                aggregate["attributes"][kind][state] += 1
    for face in faces.values():
        if face["finalized_count"] and face["inspection_status"] == "not_inspected":
            # After a worker restart the recovered objects can outlive the frame counters.
            face["inspection_status"] = "partial"
    for rack in racks.values():
        rack["faces"] = [face for (rid, _), face in faces.items() if rid == rack["id"]]
        rack["frames"] = sum(face["frames"] for face in rack["faces"])
        statuses = {face["inspection_status"] for face in rack["faces"]}
        if "partial" in statuses:
            rack["inspection_status"] = "partial"
        elif len(statuses) == 1:
            rack["inspection_status"] = next(iter(statuses))
        else:
            rack["inspection_status"] = "partial_coverage"
    farm["frames"] = sum(rack["frames"] for rack in racks.values())
    for aggregate in (farm, unclassified, *racks.values(), *faces.values()):
        total = aggregate["finalized_count"]
        aggregate["normal_count"] = aggregate["attributes"]["disease"]["정상"]
        aggregate["ratios"] = {kind: {label: count / total if total else None for label, count in counts.items()}
                                for kind, counts in aggregate["attributes"].items()}
    return {"farm": farm, "unclassified": unclassified, "racks": list(racks.values()), "paths": paths,
            "verified_layout": verified}


def objects(db, task, limit, offset, rack, face, unclassified, disease):
    sql = """SELECT session_id,object_uuid,result,finalized,rack_id,face_id
             FROM patrol_objects WHERE occurrence=1"""
    params = [task]
    if unclassified:
        sql += " AND rack_id IS NULL"
    if rack:
        sql += " AND rack_id=?"
        params.append(rack)
    if face:
        sql += " AND face_id=?"
        params.append(face)
    if disease:
        sql += """ AND json_extract(result,'$.attributes.disease.state')='COMPLETED'
                   AND json_extract(result,'$.attributes.disease.result.attributes.class_name') IN (?,?)"""
        params.extend(CLASSES["disease"][1:])
    rows, _ = db.q(OBJECTS + sql + " ORDER BY finalized,object_uuid LIMIT ? OFFSET ?", *params, limit + 1, offset)
    return {"results": [{"session": "run_" + sid, "object_uuid": uid, "result": json.loads(result),
                         "finalized": ts, "rack_id": rid, "face_id": fid}
                        for sid, uid, result, ts, rid, fid in rows[:limit]],
            "more": len(rows) > limit}
