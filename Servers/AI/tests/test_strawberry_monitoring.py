import json
import sqlite3
from contextlib import closing
from pathlib import Path

from fastapi.testclient import TestClient

from app.main import app
from app.monitoring import monitor
from durable import Spool

PRIMARY = "a" * 32
BACKUP = "b" * 32


def test_monitor_uses_existing_wal_snapshot_and_object_identity(tmp_path, monkeypatch):
    monkeypatch.setenv("STRAWBERRY_RUNS_DIR", str(tmp_path))
    root = tmp_path / "run_12ab"
    spool = root / "durable_spool"
    Spool(spool).close()
    (root / "session_status.json").write_text(json.dumps({"status": "RUNNING", "task_id": "3"}))
    object_ids = [f"{index:032x}" for index in range(6)]
    with (root / "objects.jsonl").open("w") as journal:
        for uid in object_ids[:4]:
            selected = root / "selected" / uid
            selected.mkdir(parents=True)
            for image in (PRIMARY, BACKUP):
                (selected / (image + ".png")).write_bytes(b"crop")
            row = {"object_id": uid, "track_id": "7", "selected_observations": [
                {"observation_id": PRIMARY, "quality": {"score": 90}, "frame_id": 3},
                {"observation_id": BACKUP, "quality": {"score": 80}, "frame_id": 4},
            ]}
            journal.write(json.dumps(row) + "\n")
        journal.write('{"object_id":')
    uid_ok, uid_running, uid_queued, uid_checking, uid_unknown, uid_failed = object_ids
    missing_image = root / "selected" / uid_checking / (BACKUP + ".png")
    missing_image.unlink()
    missing_image.symlink_to(Path(__file__))

    def job(uid, state, attempt, kind):
        return (f"{uid}-{kind}-{attempt}", json.dumps({"object_uuid": uid, "inspection_type": kind, "attempt": attempt,
                            "observation_id": BACKUP if attempt else PRIMARY,
                            "backups": [] if attempt else [{"observation_id": BACKUP}]}), state)

    def result(ripeness, disease):
        return json.dumps({"attributes": {"ripeness": ripeness, "disease": disease}})

    with closing(sqlite3.connect(spool / "spool.sqlite")) as writer, closing(TestClient(app)) as client:
        writer.executemany("INSERT INTO jobs (key,info,state,created,updated) VALUES (?,?,?,0,0)", [
            job(uid_ok, "UNKNOWN", 0, "ripeness"), job(uid_ok, "COMPLETED", 1, "ripeness"),
            job(uid_running, "COMPLETED", 0, "ripeness"), job(uid_running, "QUEUED", 1, "disease"),
            job(uid_queued, "QUEUED", 0, "ripeness"), job(uid_queued, "QUEUED", 0, "disease"),
        ])
        writer.executemany("INSERT INTO final_results VALUES (?,?,1)", [
            (uid_ok, result({"state": "COMPLETED", "result": {"observation_id": BACKUP, "attributes": {
                "ripeness": {"label": "ripe"}}}}, {"state": "UNKNOWN", "result": {"attributes": {"class_name": "정상"}}})),
            (uid_unknown, result(*[{"state": "UNKNOWN", "inspection_executed": False}] * 2)),
            (uid_failed, result({"state": "FAILED"}, {"state": "FAILED"})),
        ])
        writer.commit()
        writer.execute("UPDATE jobs SET state='RUNNING' WHERE state='QUEUED'")
        url = "/strawberry/sessions/run_12ab"
        first = client.get(url + "/monitor").json()
        assert client.get(url + "/monitor").json() == first
        assert client.get(url + "/monitor?view=summary").json() == {
            key: first[key] for key in ("session", "summary")}
        assert {x["object_uuid"]: x["progress"] for x in first["recent"]} == {
            uid_ok: "completed", uid_running: "running", uid_queued: "queued", uid_checking: "checking"}
        assert first["summary"]["finalized_count"] == 3
        attrs = first["summary"]["attributes"]
        assert attrs["ripeness"]["ripe"] == 1
        assert attrs["disease"]["정상"] == 0
        assert attrs["disease"]["uncertain"] == attrs["disease"]["failed"] == attrs["disease"]["not_inspected"] == 1
        assert all(sum(counts.values()) == 3 for counts in attrs.values())
        detail = client.get(url + "/objects/" + uid_ok).json()
        assert detail["observations"] == [{"observation_id": PRIMARY, "role": "representative"},
                                          {"observation_id": BACKUP, "role": "alternate"}]
        assert detail["result"]["attributes"]["ripeness"]["result"]["observation_id"] == BACKUP
        assert client.get(f"{url}/crops/{uid_ok}/{PRIMARY}").content == b"crop"
        assert client.get(f"{url}/crops/{uid_checking}/{BACKUP}").status_code == 404
        assert client.get(f"{url}/crops/{uid_ok}/not-an-observation").status_code == 400
        writer.rollback()
        assert client.get("/strawberry/sessions?task_id=3").json()["sessions"][0]["session"] == root.name
        assert client.get("/strawberry/sessions?task_id=4").json()["sessions"] == []


def test_empty_session_and_archived_video(tmp_path, monkeypatch):
    monkeypatch.setenv("STRAWBERRY_RUNS_DIR", str(tmp_path))
    root = tmp_path / "run_aa"
    root.mkdir()
    assert monitor(root)["summary"]["finalized_count"] == 0
    assert not (root / "durable_spool").exists()
    url = "/strawberry/sessions/run_aa/preview.mjpg"
    (root / "preview.jpg").write_bytes(b"jpeg")
    (root / "preview.json").write_text('{"objects":[]}')
    with closing(TestClient(app)) as client:
        assert client.get(url).status_code == 404
        (root / "preview.json").write_text('{"objects":[],"preview_overlay":"boxes"}')
        (root / "session_status.json").write_text('{"status":"RUNNING"}')
        data = client.get("/strawberry/sessions/run_aa/monitor?view=video").json()
        assert set(data) == {"session", "video"}
        assert data["video"] == {"available": True, "live": True, "overlay": "boxes"}
        (root / "session_status.json").write_text('{"status":"COMPLETED"}')
        video = client.get(url)
        assert video.headers["Content-Type"] == "multipart/x-mixed-replace; boundary=frame"
        assert b"\r\n\r\njpeg\r\n--frame--" in video.content


def test_web_and_fm_forward_distinct_crop_ids_with_admin_auth(tmp_path, monkeypatch):
    import httpx

    servers = Path(__file__).resolve().parents[2]
    monkeypatch.syspath_prepend(str(servers / "FM"))
    monkeypatch.syspath_prepend(str(servers / "Web"))
    from api import make_app as make_fm
    from server import make_app as make_web
    from strawberry_service import StrawberryService

    monkeypatch.setenv("STRAWBERRY_RUNS_DIR", str(tmp_path))
    uid = "c" * 32
    selected = tmp_path / "run_bb" / "selected" / uid
    selected.mkdir(parents=True)
    (selected / f"{PRIMARY}.png").write_bytes(b"crop")
    service = StrawberryService("http://ai", "127.0.0.1", 5100, "127.0.0.1", 5101)
    service.http.close()
    with closing(TestClient(app)) as ai, closing(TestClient(make_fm(None, {}, strawberry=service))) as fm:
        def forward(client, request):
            reply = client.request(request.method, request.url.raw_path.decode(), content=request.content)
            return httpx.Response(reply.status_code, headers=reply.headers, stream=httpx.ByteStream(reply.content))

        service.http = httpx.Client(base_url="http://ai", transport=httpx.MockTransport(lambda request: forward(ai, request)))
        web_app = make_web(str(tmp_path / "web.db"), "test-key",
                           transport=httpx.MockTransport(lambda request: forward(fm, request)))
        with service.http, closing(TestClient(web_app)) as web:
            url = f"/api/strawberry/sessions/run_bb/crops/{uid}/{PRIMARY}"
            assert web.get(url).status_code == 401
            assert web.post("/login/admin", json={"nick_name": "관리자", "key": "test-key"}).status_code == 200
            response = web.get(url)
            assert response.status_code == 200
            assert response.content == b"crop"
            assert response.headers["Content-Type"] == "image/png"
            assert response.headers["Cache-Control"].startswith("private")
            assert web.get(url.replace(PRIMARY, BACKUP)).status_code == 404
            assert web.get("/api/strawberry/sessions/run_bb/monitor").json()["summary"]["finalized_count"] == 0
            assert set(web.get("/api/strawberry/sessions/run_bb/monitor?view=video").json()) == {"session", "video"}
