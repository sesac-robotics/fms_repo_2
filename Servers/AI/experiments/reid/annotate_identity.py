"""Review crops and save anonymous, human-verified identity annotations."""
import argparse
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, HTTPServer
import json
from pathlib import Path
import re
import secrets
from urllib.parse import urlsplit

from annotation_actions import ReviewHistory
from common import DATA, HERE, VIDEO, approved_videos, read_csv
from review_groups import group_id, ordered_groups

VISIBILITIES = ("full", "partial", "occluded")
IMAGE_QUALITIES = ("normal", "low", "unknown")
BODY_COVERAGES = ("full_body", "partial_body", "unknown")
STATUSES = ("verified", "false_positive", "unknown")
ANONYMOUS_ID = re.compile(r"P[0-9]{3,8}")


def review(ids, payload, crops):
    if not isinstance(ids, list) or not ids or len(ids) > len(crops) or len(set(ids)) != len(ids):
        raise ValueError("현재 영상에서 검토한 Crop을 하나 이상 선택하세요.")
    if any(key not in crops for key in ids) or len({crops[key]["video"] for key in ids}) != 1:
        raise ValueError("Select crops from a single video")
    status, visibility, person = (payload[key] for key in ("annotation_status", "visibility", "person_id"))
    quality, coverage = payload.get("image_quality", "unknown"), payload.get("body_coverage", "unknown")
    reviewer = payload["reviewer"]
    if payload["confirmed"] is not True or not re.fullmatch(r"R[0-9]{3,8}", reviewer):
        raise ValueError("Confirm each selected crop and use an anonymous reviewer code such as R001")
    if status not in STATUSES or (status == "verified" and (not ANONYMOUS_ID.fullmatch(person)
                                                            or visibility not in VISIBILITIES
                                                            or quality not in IMAGE_QUALITIES
                                                            or coverage not in BODY_COVERAGES)):
        raise ValueError("Verified labels require an ID such as P001 and valid review grades")
    if status != "verified":
        person, visibility, quality, coverage = "", "", "", ""
    timestamp = datetime.now(timezone.utc).isoformat()
    return {key: dict(crop_id=key, person_id=person, visibility=visibility,
                      annotation_status=status, reviewer=reviewer, reviewed_at=timestamp,
                      image_quality=quality, body_coverage=coverage) for key in ids}


def frame_image(row, detections, video_root):
    import cv2

    capture = cv2.VideoCapture(str(video_root / row["video"]))
    try:
        capture.set(cv2.CAP_PROP_POS_FRAMES, int(row["frame_index"]))
        ok, image = capture.read()
        if not ok:
            raise OSError("Video frame could not be decoded")
    finally:
        capture.release()
    for detection in detections:
        x1, y1, x2, y2 = json.loads(detection["bbox"])
        selected = detection["crop_id"] == row["crop_id"]
        color = (0, 230, 255) if selected else (80, 190, 80)
        cv2.rectangle(image, (x1, y1), (x2-1, y2-1), color, 2)
        cv2.putText(image, detection["detection_index"], (x1, max(15, y1)),
                    cv2.FONT_HERSHEY_SIMPLEX, .5, color, 2)
    ok, buffer = cv2.imencode(".jpg", image)
    if not ok:
        raise OSError("Annotated frame could not be encoded")
    return buffer.tobytes()


def serve(dataset, video_root, port, consent=None):
    import fcntl

    dataset.mkdir(parents=True, exist_ok=True)
    with (dataset / ".annotation.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        run_server(dataset, video_root, port, consent)


def run_server(dataset, video_root, port, consent):
    approval_path = consent or dataset / "consented_videos.csv"
    manifest_path = dataset / "crop_manifest.csv"
    suggestion_path = dataset / "review_groups.csv"
    history = ReviewHistory(dataset)
    cache = {}
    token = secrets.token_urlsafe(32)

    def entries(file):
        if not file.is_file():
            return {}
        stat = file.stat()
        version = stat.st_ino, stat.st_mtime_ns, stat.st_size
        if file not in cache or cache[file][0] != version:
            cache[file] = (version, {row["crop_id"]: row for row in read_csv(file)})
        return cache[file][1]

    def current_groups():
        approved = approved_videos(approval_path)
        active = [row for row in entries(manifest_path).values() if row["video"] in approved]
        overrides = {key: row["review_group"] for key, row in history.rows("groups").items()}
        return approved, ordered_groups(active, entries(suggestion_path), overrides)

    def action_response(video, kind, changes):
        if kind == "labels":
            return {"labels": changes, "undo": history.heads().get(video)}
        suggestions = entries(suggestion_path)
        changed_groups = {key: row["review_group"] if row is not None
                          else suggestions.get(key, {}).get("suggested_group") or group_id(key)
                          for key, row in changes.items()}
        return {"groups": changed_groups, "undo": history.heads().get(video)}

    class Handler(BaseHTTPRequestHandler):
        def respond(self, body, kind="application/json", code=200):
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def as_json(self, value, code=200):
            self.respond(json.dumps(value, ensure_ascii=False).encode(), code=code)

        def do_GET(self):
            route = urlsplit(self.path).path
            try:
                if self.headers.get("Host", "").partition(":")[0] not in {"127.0.0.1", "localhost"}:
                    self.as_json({"error": "Use the localhost annotation address"}, 403)
                    return
                if route == "/":
                    html = (HERE / "annotation.html").read_text(encoding="utf-8").replace("__ANNOTATION_TOKEN__", token)
                    self.respond(html.encode(), "text/html; charset=utf-8")
                elif route == "/manifest":
                    history.recover()
                    approved, groups = current_groups()
                    active = {row["crop_id"] for group in groups for row in group}
                    labels = {key: row for key, row in history.rows("labels").items() if key in active}
                    undo = {video: item for video, item in history.heads().items() if video in approved}
                    summary_path = dataset / "dataset_summary.json"
                    plan = json.loads(summary_path.read_text(encoding="utf-8")) if summary_path.exists() else {}
                    state = "ready" if groups else "awaiting_extraction" if approved else "awaiting_consent"
                    self.as_json({"groups": groups, "labels": labels, "undo": undo, "state": state,
                                  "approved_count": len(approved), "planned_candidates": plan.get("planned_candidates")})
                elif route == "/annotation.js":
                    self.respond((HERE / "annotation.js").read_bytes(), "text/javascript; charset=utf-8")
                elif route in {"/health", "/favicon.ico"}:
                    self.as_json({"status": "running", "interface": "video-review"})
                else:
                    mode, crop_id = route.strip("/").split("/")
                    rows = entries(manifest_path)
                    row = rows[crop_id]
                    if row["video"] not in approved_videos(approval_path):
                        raise KeyError("Crop is unavailable")
                    if mode == "crop":
                        content = (dataset / row["crop_path"]).read_bytes()
                    elif mode == "frame":
                        frame = [item for item in rows.values()
                                 if (item["video"], item["frame_index"]) == (row["video"], row["frame_index"])]
                        content = frame_image(row, frame, video_root)
                    else:
                        raise KeyError(mode)
                    self.respond(content, "image/jpeg")
            except (ValueError, KeyError, OSError) as error:
                self.as_json({"error": str(error)}, 404)

        def do_POST(self):
            host = self.headers.get("Host", "").partition(":")[0]
            if (host not in {"127.0.0.1", "localhost"} or
                    self.path not in {"/review", "/split-group", "/merge-groups", "/undo"} or
                    self.headers.get("X-Annotation-Token") != token):
                self.as_json({"error": "Invalid request"}, 403)
                return
            try:
                length = int(self.headers.get("Content-Length", 0))
                if not 0 < length < 65536:
                    raise ValueError("Invalid request length")
                payload = json.loads(self.rfile.read(length))
                history.recover()
                approved, groups = current_groups()
                video = payload["video"]
                if video not in approved:
                    raise ValueError("이 영상은 검토 범위에 없습니다.")
                groups = {rows[0]["review_group"]: rows for rows in groups if rows[0]["video"] == video}
                if self.path == "/undo":
                    kind, changes = history.undo(video, payload["action_id"])
                    self.as_json(action_response(video, kind, changes))
                    return
                if self.path == "/review":
                    crops = {row["crop_id"]: row for group in groups.values() for row in group}
                    updates = review(payload["ids"], payload, crops)
                    changes = history.commit(video, "labels", updates, f"Crop {len(updates)}개 라벨 저장")
                    self.as_json(action_response(video, "labels", changes))
                    return
                if self.path == "/split-group":
                    group = groups[payload["group_id"]]
                    members = [row["crop_id"] for row in group]
                    index = members.index(payload["start_crop"])
                    if not index:
                        raise ValueError("그룹의 첫 Crop 뒤에서 분할하세요.")
                    new_group, keys = "G" + secrets.token_hex(12), members[index:]
                    description = f"Crop {len(keys)}개를 새 그룹으로 분할"
                else:
                    ids = payload["group_ids"]
                    if not isinstance(ids, list) or len(set(ids)) < 2 or any(key not in groups for key in ids):
                        raise ValueError("현재 영상에서 병합할 그룹을 둘 이상 선택하세요.")
                    selected_groups = {key: rows for key, rows in groups.items() if key in ids}
                    new_group = next(iter(selected_groups))
                    keys = [row["crop_id"] for key, rows in selected_groups.items() if key != new_group for row in rows]
                    description = f"Track Group {len(selected_groups)}개 병합"
                updates = {key: {"crop_id": key, "review_group": new_group} for key in keys}
                changes = history.commit(video, "groups", updates, description)
                self.as_json(action_response(video, "groups", changes))
            except (ValueError, TypeError, KeyError, OSError) as error:
                self.as_json({"error": str(error)}, 400)

    with HTTPServer(("127.0.0.1", port), Handler) as server:
        print(f"Annotation UI: http://127.0.0.1:{server.server_port}", flush=True)
        server.serve_forever()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, default=DATA)
    parser.add_argument("--video-root", type=Path, default=VIDEO)
    parser.add_argument("--consent-list", type=Path, help="Same confirmed video CSV used for crop extraction")
    parser.add_argument("--port", type=int, default=8765)
    options = parser.parse_args()
    serve(options.dataset, options.video_root, options.port, options.consent_list)
