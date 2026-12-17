"""Serialize patrol inspection control outside the FM driving loop."""
from __future__ import annotations

import json
import logging
import sqlite3
import threading
import time
import uuid
from contextlib import closing

import httpx

from strawberry_archive import CONTROL, TERMINAL
from strawberry_transport.inspection_map import InspectionMap

LOG = logging.getLogger(__name__)
PAGE_SIZE = 12
START_TIMEOUT = 12
STOP_TIMEOUT = 55


class StrawberryPatrol:
    def __init__(self, service, archive, camera, layout=None):
        self.service = service
        self.archive = archive
        self.camera = camera
        self.layout = layout
        self.observed = ((), ())
        self.changed = threading.Event()
        self.attempted = set()
        self.closed = threading.Event()
        self.active = None
        self.deadline = 0
        self.retry_at = {}
        self.cleanup_enabled = bool(getattr(service, "archive_headers", None))
        self.cleanup_retry_at = {}
        self.camera_renew_at = 0

    def observe(self, visits, eligible=None):
        # Only replace an immutable snapshot here. This runs under the driving lock.
        visits = tuple(visits)
        snapshot = (visits, visits if eligible is None else tuple(eligible))
        if snapshot != self.observed:
            self.observed = snapshot
            self.changed.set()

    def start(self):
        self.thread = threading.Thread(target=self.run, name="strawberry-patrol", daemon=True)
        self.thread.start()
        self.transfer_thread = threading.Thread(target=self.run_transfer, name="strawberry-transfer", daemon=True)
        self.transfer_thread.start()
        if self.cleanup_enabled:
            self.cleanup_thread = threading.Thread(target=self.run_cleanup, name="strawberry-cleanup", daemon=True)
            self.cleanup_thread.start()

    def close(self):
        self.closed.set()
        self.changed.set()
        self.thread.join(8)
        self.transfer_thread.join(4)
        if self.cleanup_enabled:
            self.cleanup_thread.join(4)

    def run(self):
        # FM marks in-flight tasks interrupted on startup. Reconcile any owned AI session.
        for row in self.archive.rows("WHERE phase IN (?,?,?,?)", CONTROL):
            self.archive.update(row["session_id"], phase="STOPPING", error=row["error"] or "fm_restarted")
        while not self.closed.is_set():
            self.changed.clear()
            try:
                self.step()
            except Exception:
                LOG.exception("Strawberry inspection control error")
            self.changed.wait(.4)
        # Keep DB checkpoints for restart even if AI is unavailable during shutdown.
        for row in self.archive.rows("WHERE phase IN (?,?,?,?)", CONTROL):
            self.archive.update(row["session_id"], phase="STOPPING", error=row["error"] or "fm_shutdown")
            try:
                self.service.stop_session(row["session_id"])
            except httpx.HTTPError:
                LOG.warning("Strawberry shutdown stop will be retried at startup")
            self.disable_camera(row)

    def step(self):
        visits, eligible = self.observed
        self.attempted.intersection_update(visits)
        work = self.archive.rows("WHERE phase IN (?,?,?,?)", CONTROL)
        if work:
            row = work[-1]
            sid = row["session_id"]
            if sid != self.active:
                self.active = sid
                self.deadline = time.monotonic() + (START_TIMEOUT if row["phase"] == "STARTING" else STOP_TIMEOUT)
            self.control(row)
            return

        # Release any camera for which a prior disable was not acknowledged.
        pending_camera = self.archive.rows("WHERE camera_pending=1")
        if pending_camera and not self.disable_camera(pending_camera[-1]):
            return
        for visit in eligible:
            if visit not in self.attempted:
                self.archive.create(uuid.uuid4().hex, *visit, layout=self.layout, managed=self.cleanup_enabled)
                self.attempted.add(visit)
                return

    def run_transfer(self):
        while not self.closed.is_set():
            try:
                self.transfer_next()
            except Exception:
                LOG.exception("Strawberry archive transfer error")
            self.closed.wait(.4)

    def transfer_next(self):
        for row in reversed(self.archive.rows("WHERE phase IN ('TRANSFERRING','TRANSFER_RETRY')")):
            sid = row["session_id"]
            if time.monotonic() >= self.retry_at.get(sid, 0):
                try:
                    self.collect(row)
                except (httpx.HTTPError, ValueError, KeyError, OSError, sqlite3.Error) as exc:
                    self.archive.update(sid, phase="TRANSFER_RETRY", transfer_error=str(exc))
                    self.retry_at[sid] = time.monotonic() + 3
                else:
                    self.retry_at.pop(sid, None)
                break

    def run_cleanup(self):
        while not self.closed.is_set():
            try:
                self.cleanup_next()
            except Exception:
                LOG.exception("Strawberry archive cleanup error")
            self.closed.wait(1)

    def cleanup_next(self):
        for sid in self.archive.cleanup_candidates():
            if time.monotonic() < self.cleanup_retry_at.get(sid, 0):
                continue
            try:
                manifest = self.archive.confirmable_manifest(sid)
                receipt = self.service.confirm_archive(manifest)
                if not isinstance(receipt, dict) or receipt.get("state") != "PURGED" or receipt.get("manifest") != manifest:
                    raise ValueError("AI returned an unexpected archive confirmation")
            except (httpx.HTTPError, ValueError, KeyError, OSError, sqlite3.Error) as exc:
                self.archive.update(sid, cleanup_state="RETRY", cleanup_detail=str(exc))
                self.cleanup_retry_at[sid] = time.monotonic() + 10
            else:
                self.archive.update(sid, cleanup_state="CONFIRMED", cleanup_detail=json.dumps(receipt, ensure_ascii=False))
                self.cleanup_retry_at.pop(sid, None)
            break

    def remote(self, row):
        return next((item for item in self.service.sessions(str(row["task_id"]))["sessions"]
                     if item.get("session_id") == row["session_id"]), None)

    def control(self, row):
        sid = row["session_id"]
        visit = tuple(row[key] for key in ("task_id", "robot_id", "location_id"))
        phase = row["phase"]
        if phase in ("STARTING", "RUNNING") and visit not in self.observed[1]:
            self.archive.update(sid, phase="STOPPING")
            phase = "STOPPING"
            self.deadline = time.monotonic() + STOP_TIMEOUT
            try:
                self.service.stop_session(sid)
            except httpx.HTTPError:
                pass
            self.disable_camera(row)
            row = self.archive.get("run_" + sid)

        try:
            remote = self.remote(row)
            if remote and remote["status"] in TERMINAL:
                self.disable_camera(row)
                if not remote.get("archive_ready", True):
                    self.archive.update(sid, phase="STOP_TIMEOUT", ai_status=remote["status"], completion="timed_out",
                                        error=remote.get("error") or "inspection_drain_timeout")
                    return
                self.archive.update(sid, phase="TRANSFERRING", ai_status=remote["status"],
                                    completion=row["completion"] or remote.get("completion") or
                                    ("completed" if remote["status"] == "COMPLETED" else "failed"),
                                    error=row["error"] or remote.get("error") or ("; ".join(remote.get("problems") or []) or None),
                                    transfer_error=None, coverage=json.dumps(remote.get("coverage", {})))
                return

            if phase == "STARTING":
                if time.monotonic() >= self.deadline:
                    self.archive.update(sid, phase="STOPPING" if remote else "FAILED",
                                        completion="timed_out", error="inspection_start_timeout")
                    self.deadline = time.monotonic() + STOP_TIMEOUT
                    return
                if not remote:
                    if visit in self.observed[1]:
                        payload = {
                            "session_id": sid, "task_id": str(row["task_id"]), "robot_id": f'mate{row["robot_id"]}',
                            "location_id": row["location_id"], "input": f'udp://0.0.0.0:{self.service.relay_args[1][1]}',
                            "inspection_map": json.loads(row["inspection_map"]) if row["inspection_map"] else None,
                        }
                        if self.cleanup_enabled and row["cleanup_state"] == "MANAGED":
                            response = self.service.start_session(payload, managed=True)
                        else:
                            response = self.service.start_session(payload)
                        if response.get("session_id") != sid:
                            raise ValueError("AI returned a different inspection session ID")
                    return
                health = self.service.read("/health")["strawberry"]
                if health.get("session_id") == sid and health.get("input") == "running" and visit in self.observed[1]:
                    self.archive.update(sid, camera_pending=1)
                    try:
                        self.camera(row["robot_id"], True)
                    except (RuntimeError, TimeoutError) as exc:
                        self.archive.update(sid, phase="STOPPING", error=f"camera_enable_failed: {exc}")
                        self.deadline = time.monotonic() + STOP_TIMEOUT
                    else:
                        self.archive.update(sid, phase="RUNNING", ai_status="RUNNING", transfer_error=None)
                        self.camera_renew_at = time.monotonic() + 4
                return

            if phase == "RUNNING" and time.monotonic() >= self.camera_renew_at:
                try:
                    self.camera(row["robot_id"], True)
                except (RuntimeError, TimeoutError) as exc:
                    self.archive.update(sid, phase="STOPPING", error=f"camera_renew_failed: {exc}")
                    self.deadline = time.monotonic() + STOP_TIMEOUT
                else:
                    self.camera_renew_at = time.monotonic() + 4
                return

            if phase in ("STOPPING", "STOP_TIMEOUT"):
                if not remote and self.service.read("/health")["strawberry"].get("session_id") != sid:
                    self.disable_camera(row)
                    self.archive.update(sid, phase="FAILED", completion=row["completion"] or "failed",
                                        error=row["error"] or "inspection_never_started")
                else:
                    self.service.stop_session(sid)
                    self.disable_camera(row)
                    self.check_stop_timeout(sid, phase)
        except (httpx.HTTPError, ValueError, KeyError) as exc:
            if phase in ("STOPPING", "STOP_TIMEOUT"):
                self.disable_camera(row)
                self.check_stop_timeout(sid, phase)
            elif phase == "STARTING" and time.monotonic() >= self.deadline:
                # A lost response may hide a successfully created remote session.
                self.archive.update(sid, phase="STOPPING", completion="timed_out", error=f"ai_start_failed: {exc}")
                self.deadline = time.monotonic() + STOP_TIMEOUT
            else:
                self.archive.update(sid, transfer_error=str(exc))

    def check_stop_timeout(self, sid, phase):
        if phase == "STOPPING" and time.monotonic() >= self.deadline:
            self.archive.update(sid, phase="STOP_TIMEOUT", completion="timed_out", error="inspection_stop_timeout")

    def disable_camera(self, row):
        if not row["camera_pending"]:
            return True
        try:
            self.camera(row["robot_id"], False)
        except (RuntimeError, TimeoutError) as exc:
            LOG.warning("Camera disable for mate%d will retry: %s", row["robot_id"], exc)
            return False
        self.archive.update(row["session_id"], camera_pending=0)
        return True

    def collect(self, row):
        sid = row["session_id"]
        session = "run_" + sid
        summary = json.loads(row["summary"]) if row["summary"] else self.service.read(
            f"/strawberry/sessions/{session}/monitor", params={"view": "summary"})["summary"]
        if row["summary"] is None:
            self.archive.update(sid, summary=json.dumps(summary, ensure_ascii=False))
        total = summary["finalized_count"]
        layout = InspectionMap(json.loads(row["inspection_map"]) if row["inspection_map"] else None)
        offset = row["offset"]
        # A full sequence is visible only after the last page and all its PNGs commit together.
        response = self.service.results(session, PAGE_SIZE, offset)
        if response.get("session") != session:
            raise ValueError("Result page belongs to a different inspection")
        objects = []
        for item in response["results"]:
            uid = item["object_uuid"]
            result = item["result"]
            if result["session_id"] != sid or result["object_uuid"] != uid:
                raise ValueError("Object result belongs to a different inspection")
            detail = self.service.read(f"/strawberry/sessions/{session}/objects/{uid}")
            if detail["object_uuid"] != uid:
                raise ValueError("Observation detail belongs to a different object")
            images = []
            for obs in detail["observations"]:
                oid = obs["observation_id"]
                with closing(self.service.open_media(f"/strawberry/sessions/{session}/crops/{uid}/{oid}")) as media:
                    content = media.read()
                if not content.startswith(b"\x89PNG\r\n\x1a\n"):
                    raise ValueError("Invalid observation PNG")
                images.append((oid, obs["role"], content))
            if result.get("observation_id") and not any(role == "representative" for _, role, _ in images):
                raise ValueError("Expected representative observation is missing")
            position = layout.locate(result.get("frame_metadata") or {})
            objects.append((item, images, position))
        self.archive.save_page(sid, offset, objects, total)
