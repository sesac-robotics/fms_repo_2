from contextlib import closing
from pathlib import Path
from types import SimpleNamespace

import httpx
import pytest
from fastapi.testclient import TestClient


@pytest.fixture
def setup(tmp_path, monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[2] / "FM"))
    from db import Db
    from strawberry_archive import StrawberryArchive
    from strawberry_patrol import StrawberryPatrol

    path = tmp_path / "fm.db"
    db = Db(path, {3: "C3"})
    for task_id in (1, 2):
        db.q("""INSERT INTO TaskInfo(task_id,user_id,task_type,robot_id,requested_at,task_state)
                VALUES (?,1,'patrol',3,'now','IN_PROGRESS')""", task_id)
    archive = StrawberryArchive(db)
    ai = Remote()
    cameras = []
    control = StrawberryPatrol(ai, archive, lambda robot, on: cameras.append((robot, on)))
    yield control, ai, archive, cameras, path
    db.c.close()


PNG = b"\x89PNG\r\n\x1a\nexample"
OBSERVATION = "a" * 32
VISIT = (1, 3, "farm")


class Remote:
    relay_args = (("127.0.0.1", 5100), ("127.0.0.1", 5101))

    def __init__(self):
        self.session = None
        self.available = True
        self.start_calls = []
        self.stop_calls = []
        self.offsets = []
        self.total = 3
        self.fail_image = None

    def sessions(self, task_id):
        if not self.available:
            raise httpx.ConnectError("offline")
        return {"sessions": [dict(self.session)] if self.session else []}

    def start_session(self, payload):
        self.start_calls.append(payload)
        self.session = dict(payload, status="RUNNING")
        return self.session

    def stop_session(self, session_id):
        self.stop_calls.append(session_id)
        assert session_id == self.session["session_id"]
        return {"status": "STOPPING"}

    def read(self, path, params=None):
        if not self.available:
            raise httpx.ConnectError("offline")
        if path == "/health":
            return {"strawberry": {"input": "running", "session_id": self.session["session_id"]}}
        if path.endswith("/monitor"):
            return {"summary": {"finalized_count": self.total, "attributes": {}}}
        uid = path.rsplit("/", 1)[-1]
        return {"object_uuid": uid, "observations": [] if uid.endswith("2") else
                [{"observation_id": OBSERVATION, "role": "representative"}]}

    def results(self, session, limit, offset):
        self.offsets.append(offset)
        results = []
        for number in range(offset, min(offset + limit, self.total)):
            uid = f"{number:032x}"
            results.append({"object_uuid": uid, "finalized": number,
                            "result": {"session_id": self.session["session_id"], "object_uuid": uid,
                                       "observation_id": None if number == 2 else OBSERVATION,
                                       "attributes": {"ripeness": {"state": "UNKNOWN" if number == 2 else "COMPLETED"}}}})
        return {"session": session, "results": results}

    def open_media(self, path):
        if self.fail_image and self.fail_image in path:
            raise httpx.ReadError("missing image response")
        return httpx.Response(200, content=PNG)


def start(control, archive):
    control.observe([VISIT])
    for _ in range(3):
        control.step()
    row = archive.rows()[0]
    assert row["phase"] == "RUNNING"
    return row["session_id"]


def test_continue_inside_and_checkpoint_then_serve_offline(setup, monkeypatch):
    from api import make_app
    from db import Db
    from strawberry_archive import StrawberryArchive
    from strawberry_patrol import StrawberryPatrol

    control, ai, archive, cameras, path = setup
    monkeypatch.setattr("strawberry_patrol.PAGE_SIZE", 1)
    sid = start(control, archive)
    route = "run_" + sid
    for _ in range(5):
        control.observe([VISIT])
        control.step()
    assert len(ai.start_calls) == 1 and cameras == [(3, True)]
    control.observe([])
    control.step()
    control.step()
    assert ai.stop_calls and set(ai.stop_calls) == {sid}
    assert cameras == [(3, True), (3, False)]
    ai.session.update(status="COMPLETED", archive_ready=True)
    control.step()
    assert archive.get(route)["phase"] == "TRANSFERRING"
    control.transfer_next()
    assert archive.get(route)["offset"] == 1

    ai.fail_image = f"{1:032x}"
    control.transfer_next()
    assert archive.get(route)["phase"] == "TRANSFER_RETRY"
    assert archive.get(route)["offset"] == 1

    reopened = Db(path)
    try:
        preserved = StrawberryArchive(reopened)
        after_restart = StrawberryPatrol(ai, preserved, None)
        ai.fail_image = None
        after_restart.transfer_next()
        after_restart.transfer_next()
        assert ai.offsets == [0, 1, 1, 2]
        assert preserved.get(route)["phase"] == "STORED"
        after_restart.transfer_next()
        assert len(preserved.results(sid, 100, 0)) == 3
        assert preserved.object(sid, f"{2:032x}")["observations"] == []
        app = make_app(SimpleNamespace(), {}, strawberry_archive=preserved)
        with closing(TestClient(app)) as client:
            assert client.get("/strawberry/sessions?task_id=1").json()["sessions"][0]["phase"] == "STORED"
            parent = "/strawberry/sessions/" + route
            assert client.get(parent + "/monitor?view=summary").json()["summary"]["finalized_count"] == 3
            assert len(client.get(parent + "/results?limit=1&offset=1").json()["results"]) == 1
            assert client.get(parent + "/objects/" + f"{0:032x}").json()["result"]["session_id"] == sid
            assert client.get(parent + "/crops/" + f"{0:032x}/" + OBSERVATION).content == PNG
    finally:
        reopened.c.close()


def test_ai_connection_failure_does_not_fabricate_zero_results(setup):
    control, ai, archive, cameras, _ = setup
    ai.available = False
    control.observe([VISIT])
    control.step()
    control.step()
    control.deadline = 0
    control.step()
    row = archive.rows()[0]
    assert row["phase"] == "STOPPING" and row["completion"] == "timed_out"
    assert row["summary"] is None and not cameras
    ai.available = True
    ai.session = {"session_id": "another"}
    control.step()
    assert archive.rows()[0]["phase"] == "FAILED"
    assert ai.stop_calls == []


def test_cancel_or_disconnect_inside_drains_without_restarting_same_visit(setup):
    control, ai, archive, cameras, _ = setup
    sid = start(control, archive)
    control.observe([VISIT], [])
    control.step()
    ai.session.update(status="FAILED", completion="timed_out", archive_ready=False)
    control.step()
    assert archive.rows()[0]["phase"] == "STOP_TIMEOUT"
    assert ai.offsets == []
    ai.session.update(archive_ready=True)
    control.step()
    ai.total = 0
    control.transfer_next()
    control.observe([VISIT])
    control.step()
    assert len(ai.start_calls) == 1 and len(archive.rows()) == 1
    control.observe([])  # Exit, cancellation or administrator recall removes the patrol visit.
    control.step()
    control.observe([(2, 3, "farm")])
    control.step()
    assert archive.rows()[0]["task_id"] == 2
    assert archive.get("run_" + sid)["completion"] == "timed_out"
    assert cameras == [(3, True), (3, False)]


def test_camera_lease_renewal_failure_stops_session(setup):
    control, ai, archive, cameras, _ = setup
    sid = start(control, archive)
    control.camera_renew_at = 0
    control.step()
    assert cameras == [(3, True), (3, True)]

    def lost_camera(robot, enabled):
        raise TimeoutError("ROS link lost")

    control.camera = lost_camera
    control.camera_renew_at = 0
    control.step()
    row = archive.get("run_" + sid)
    assert row["phase"] == "STOPPING"
    assert "camera_renew_failed" in row["error"]
    control.step()
    assert ai.stop_calls == [sid]


def test_video_input_failure_has_distinct_archive_state(setup):
    control, ai, archive, _, _ = setup
    sid = start(control, archive)
    ai.session.update(status="FAILED", completion="failed", error="input_no_frames", archive_ready=True)
    ai.total = 0
    control.step()
    control.transfer_next()
    row = archive.get("run_" + sid)
    assert row["phase"] == "STORED" and row["ai_status"] == "FAILED"
    assert row["error"] == "input_no_frames" and row["offset"] == 0


def test_farm_turns_off_legacy_photo_inspection_but_outside_still_uses_it(setup):
    from manager import Manager
    from navgraph import load_testbed

    graph, _ = load_testbed(Path(__file__).resolve().parents[2] / "FM/map/course_graph.json")
    calls = []
    manager = SimpleNamespace(g=graph, ai=SimpleNamespace(stream=lambda *args: calls.append(args)),
                              _node=lambda node: node, _online=lambda robot: True, clock=lambda: 1, places={})
    task = SimpleNamespace(id=1, type="patrol", points=["O1", "F2E", "N1"], current=0)
    robot = SimpleNamespace(task=task, id=3, node="O1", state="TO_POINT", ai_stream=None)
    Manager._ask_ai(manager, robot)
    task.current = 1
    Manager._ask_ai(manager, robot)
    robot.node, task.current = "F2E", 2
    Manager._ask_ai(manager, robot)
    robot.node = "O1"
    Manager._ask_ai(manager, robot)
    assert calls == [(3, "O1", 1, None), (3, None), (3, "N1", 1, None)]
