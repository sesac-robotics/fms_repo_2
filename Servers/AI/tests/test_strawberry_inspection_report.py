import json
import math
from itertools import groupby
from pathlib import Path

import pytest

from strawberry_transport.inspection_map import InspectionMap

FM = Path(__file__).resolve().parents[2] / "FM"


@pytest.fixture
def layout():
    config = json.loads((FM / "map/strawberry_inspection.json").read_text())
    graph = json.loads((FM / "map/course_graph.json").read_text())
    for lane in config["lanes"]:
        lane["points"] = [graph["nodes"][node] for node in lane["nodes"]]
    return config


def pose(y, yaw, **kwargs):
    return dict(dict(x=0.91, y=y, yaw=yaw, robot_id=3, camera_side="left", coordinate_frame="map",
                     pose_valid=True, capture_timestamp=10., pose_timestamp=9.9), **kwargs)


def test_candidate_layout_and_directional_faces(layout):
    layout["verified"] = False
    assert InspectionMap(layout).locate(pose(2.57, math.pi)) is None
    layout["verified"] = True
    mapper = InspectionMap(layout)
    assert mapper.locate(pose(2.57, math.pi)) == ("north", "north")
    assert mapper.locate(pose(2.22, 0.)) == ("north", "south")
    assert mapper.locate(pose(2.22, math.pi)) == ("south", "north")
    assert mapper.locate(pose(1.873, 0.)) == ("south", "south")
    assert mapper.locate(pose(1.873, math.pi)) is None
    assert mapper.locate(pose(2.22, 0., camera_side="right")) == ("south", "north")
    assert mapper.locate(pose(2.22, math.pi / 2)) is None
    assert mapper.locate(pose(2.22, 0., x=0.19)) is None
    assert mapper.locate(pose(2.22, 0., pose_timestamp=9.)) is None
    assert mapper.locate(pose(2.22, 0., pose_valid=False)) is None
    assert mapper.locate(pose(2.22, 0., x=float("nan"))) is None
    layout["transforms"] = {"3": {"inverse": [[0, 1], [-1, 0]], "offset": [10, 1]}}
    assert InspectionMap(layout).locate(pose(1.91, math.pi / 2, x=7.78)) == ("north", "south")


def test_all_patrol_visits_four_left_camera_faces_in_order(layout):
    graph = json.loads((FM / "map/course_graph.json").read_text())
    routes = json.loads((FM / "map/patrol_routes.json").read_text())
    assert graph["routes"] == routes
    points = next(route["points"] for route in routes if route["id"] == "ALL")
    farm = points[:points.index("O1", 1) + 1]
    assert farm == ["O1", "F2E", "F2M", "F2W", "F3W", "F3M", "F3E", "F2E",
                    "F1E", "F1M", "F1W", "F2W", "F2M", "F2E", "O1"]
    assert all(n in graph["areas"]["farm"] for n in farm[1:-1])
    layout["verified"] = True  # This test uses map geometry with simulated camera orientation.
    mapper = InspectionMap(layout)
    seen = []
    for start, end in zip(farm, farm[1:]):
        x1, y1 = graph["nodes"][start]
        x2, y2 = graph["nodes"][end]
        face = mapper.locate(pose((y1 + y2) / 2, math.atan2(y2 - y1, x2 - x1), x=(x1 + x2) / 2))
        if face:
            seen.append(face)
    assert [face for face, _ in groupby(seen)] == [
        ("south", "north"), ("south", "south"), ("north", "north"), ("north", "south"),
    ]


def test_migration_and_aggregate_existing_objects_across_sessions(tmp_path, monkeypatch, layout):
    monkeypatch.syspath_prepend(str(FM))
    from db import Db
    from strawberry_archive import StrawberryArchive
    from strawberry_patrol import StrawberryPatrol

    path = tmp_path / "FM.db"
    old = Db(path, {3: "C3"})
    for table, columns in (("StrawberrySession", ("inspection_map", "coverage")),
                           ("StrawberryObject", ("rack_id", "face_id"))):
        for column in columns:
            old.q(f"ALTER TABLE {table} DROP COLUMN {column}")
    old.c.close()
    db = Db(path, {3: "C3"})
    try:
        db.q("INSERT INTO TaskInfo(task_id,user_id,task_type,requested_at) VALUES (1,1,'patrol','now')")
        archive = StrawberryArchive(db)
        layout["verified"] = True
        archives = []
        for sid, frames in (("aa", {"north/north": 7, "south/south": 3}), ("bb", {"north/south": 4})):
            archive.create(sid, 1, 3, "farm", layout=layout)
            archive.update(sid, phase="TRANSFERRING", completion="completed", ai_status="COMPLETED",
                           coverage=json.dumps(frames), summary='{"finalized_count":2}')
            archives.append(sid)

        def result(sid, digit, capture, later):
            uid = digit * 32
            attributes = {"ripeness": {"state": "COMPLETED", "result": {"attributes": {"ripeness": {"label": "ripe"}}}},
                          "disease": {"state": "COMPLETED", "result": {"attributes": {"class_name": "흰가루병"},
                                                                      "frame_metadata": later}}}
            return {"object_uuid": uid, "finalized": int(digit),
                    "result": {"object_uuid": uid, "session_id": sid, "observation_id": None,
                               "frame_metadata": capture, "attributes": attributes}}

        class Source:
            def results(self, session, limit, offset):
                sid = session[4:]
                first = result(sid, "1" if sid == "aa" else "3",
                               pose(2.57, math.pi) if sid == "aa" else pose(2.22, 0.), pose(2.22, math.pi))
                second = result(sid, "2", {}, {})
                second["result"]["attributes"] = {"ripeness": {"state": "FAILED"},
                                                  "disease": {"state": "UNKNOWN", "inspection_executed": False}}
                return {"session": session, "results": [first, second]}

            def read(self, path):
                return {"object_uuid": path.rsplit("/", 1)[1], "observations": []}

        for sid in archives:
            StrawberryPatrol(Source(), archive, None).collect(archive.get("run_" + sid))
        report = archive.report(1)
        north, south = report["racks"]
        assert report["farm"]["finalized_count"] == 3
        assert report["unclassified"]["finalized_count"] == 1
        assert report["farm"]["attributes"]["disease"]["not_inspected"] == 1
        assert report["farm"]["attributes"]["ripeness"]["failed"] == 1
        assert north["finalized_count"] == 2
        assert north["faces"][0]["finalized_count"] == north["faces"][1]["finalized_count"] == 1
        assert south["faces"][0]["inspection_status"] == "not_inspected"
        assert south["faces"][1]["inspection_status"] == "inspected"
        assert south["faces"][1]["finalized_count"] == 0
        assert archive.object("aa", "1" * 32)["location"]["face_id"] == "north"
        page = archive.report_objects(1, 1, 0, "north", None, False, True)
        assert page["more"] and page["results"][0]["object_uuid"] == "1" * 32
    finally:
        db.c.close()


def test_archive_verification_rejects_unstored_or_missing_observation(tmp_path, monkeypatch):
    from durable import Spool

    monkeypatch.syspath_prepend(str(FM))
    from db import Db
    from strawberry_archive import StrawberryArchive
    from verify_strawberry_archive import verify

    sid, uid, oid = "abcd", "1" * 32, "a" * 32
    run = tmp_path / ("run_" + sid)
    spool = Spool(run / "durable_spool")
    spool.finalize_uninspectable({"object_id": uid, "session_id": sid})
    result, finalized = spool.db.execute("SELECT result,finalized FROM final_results").fetchone()
    spool.close()
    (run / "session_status.json").write_text(json.dumps({"status": "COMPLETED", "completion": "completed",
        "archive_ready": True, "pending": 0, "session_id": sid, "task_id": "1", "robot_id": "mate3", "location_id": "farm"}))
    (run / "objects.jsonl").write_text(json.dumps({"object_id": uid, "session_id": sid,
                                                  "selected_observations": [{"observation_id": oid}]}) + "\n")
    selected = run / "selected" / uid / (oid + ".png")
    selected.parent.mkdir(parents=True)
    selected.write_bytes(b"example")
    db = Db(tmp_path / "FM.db", {3: "C3"})
    try:
        db.q("INSERT INTO TaskInfo(task_id,user_id,task_type,requested_at) VALUES (1,1,'patrol','now')")
        archive = StrawberryArchive(db)
        archive.create(sid, 1, 3, "farm")
        with pytest.raises(ValueError, match="fully stored"):
            verify(tmp_path, tmp_path / "FM.db", sid)
        archive.update(sid, completion="completed", ai_status="COMPLETED", summary='{"finalized_count":1}')
        archive.save_page(sid, 0, [({"object_uuid": uid, "result": json.loads(result), "finalized": finalized},
                                     [], None)], 1)
        with pytest.raises(ValueError, match="missing observation"):
            verify(tmp_path, tmp_path / "FM.db", sid)
        db.q("INSERT INTO StrawberryImage VALUES (?,?,?,?,?)", sid, uid, oid, "representative", b"example")
        assert verify(tmp_path, tmp_path / "FM.db", sid)["fm_storage_verified"]
        from app import archive_cleanup
        from app.archive_manifest import ai_manifest
        state = json.loads((run / "session_status.json").read_text())
        state["archive_managed"] = True
        (run / "session_status.json").write_text(json.dumps(state))
        manifest = ai_manifest(run, sid, managed=True)
        incorrect = dict(manifest, images=2)
        with pytest.raises(ValueError):
            archive_cleanup.confirm(tmp_path, sid, incorrect)
        assert selected.exists()
        archive.update(sid, cleanup_state="MANAGED")
        fm_manifest = archive.confirmable_manifest(sid)
        real_purge = archive_cleanup._purge
        monkeypatch.setattr(archive_cleanup, "_purge", lambda *_: (_ for _ in ()).throw(OSError("interrupted")))
        with pytest.raises(OSError, match="interrupted"):
            archive_cleanup.confirm(tmp_path, sid, fm_manifest)
        assert selected.exists()
        monkeypatch.setattr(archive_cleanup, "_purge", real_purge)
        archive_cleanup.resume(tmp_path)
        assert list(run.iterdir()) == [run / "archive_receipt.json"]
        assert archive_cleanup.confirm(tmp_path, sid, fm_manifest)["state"] == "PURGED"
        assert archive.image(sid, uid, oid) == b"example"
        from strawberry_patrol import StrawberryPatrol
        import httpx

        class LostResponse:
            archive_headers = {"test": "enabled"}

            def __init__(self):
                self.first = True

            def confirm_archive(self, current):
                receipt = archive_cleanup.confirm(tmp_path, sid, current)
                if self.first:
                    self.first = False
                    raise httpx.ReadTimeout("confirmation response lost")
                return receipt

        coordinator = StrawberryPatrol(LostResponse(), archive, None)
        coordinator.cleanup_next()
        assert archive.get("run_" + sid)["cleanup_state"] == "RETRY"
        coordinator.cleanup_retry_at[sid] = 0
        coordinator.cleanup_next()
        assert archive.get("run_" + sid)["cleanup_state"] == "CONFIRMED"
        archive.update(sid, completion="partial")
        assert not archive.cleanup_candidates()
    finally:
        db.c.close()
