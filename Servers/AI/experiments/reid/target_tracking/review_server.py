"""Local human target initialization, verification and synchronized replay viewer."""
import argparse
from datetime import datetime, timezone
import fcntl
from functools import lru_cache
from http.server import BaseHTTPRequestHandler, HTTPServer
import json
from pathlib import Path
import re
import secrets
from urllib.parse import parse_qs, urlsplit

import cv2

from io_data import (DATA, EVENTS, EVENT_FIELDS, GT_FIELDS, HERE, INIT_FIELDS, OUT, REVIEW, SPLIT_FIELDS, STATUSES,
                     VIDEO, approved_videos, clip, load_videos, read_csv, records, settings, suggested_frames, write_csv, write_json)


def save_row(folder, file, fields, key_columns, row):
    path = folder / file
    old = read_csv(path) if path.is_file() else []
    key = tuple(row[k] for k in key_columns)
    combined = [r for r in old if tuple(str(r[k]) for k in key_columns) != tuple(map(str,key))]
    write_csv(path, [*combined, row], fields)


def serve(port, review=REVIEW, video_root=VIDEO):
    cfg, videos = settings(), load_videos(video_root=video_root)
    token = secrets.token_urlsafe(32)
    consent = DATA / "consented_videos.csv"

    def active(video):
        if video not in videos or video not in approved_videos(consent):
            raise KeyError("영상이 검토 목록에 없습니다.")
        return videos[video]

    @lru_cache(maxsize=12)
    def frame_bytes(video, frame):
        capture = cv2.VideoCapture(str(video_root / video))
        try:
            capture.set(cv2.CAP_PROP_POS_FRAMES, frame)
            ok, image = capture.read()
            if not ok:
                raise OSError("프레임을 읽을 수 없습니다.")
            success, buffer = cv2.imencode(".jpg", image)
            if not success:
                raise OSError("JPEG 인코딩 실패")
            return buffer.tobytes(), image.shape
        finally:
            capture.release()

    @lru_cache(maxsize=10)
    def compare_rows(file):
        return {int(row["frame_index"]): row for row in read_csv(Path(file))}

    def run_choices():
        return sorted(p.parent.name for p in (OUT/"runs").glob("*/run_manifest.json")
                      if json.loads(p.read_text(encoding="utf-8")).get("state") == "complete")

    def review_status():
        data = records(review)
        approved = approved_videos(consent)
        data = {key: [r for r in rows if r["video"] in approved] for key, rows in data.items()}
        info = []
        for video, item in videos.items():
            if video not in approved:
                continue
            initial = next((r for r in data["initialization"] if r["video"] == video), None)
            schedule = suggested_frames(item, initial, [r for r in data["events"] if r["video"]==video], cfg) if initial else []
            info.append(dict(video=video, category=item["category"], scenario=item["scenario"], frames=len(item["frames"]),
                             first_detection=next((i for i, d in item["frames"].items() if d), 0), schedule=schedule))
        return dict(videos=info, runs=run_choices(), **data)

    def write_action(route, body):
        video, frame = body["video"], int(body.get("frame", 0))
        item = active(video)
        if item["category"] != "dynamic" or frame not in item["frames"]:
            raise ValueError("Dynamic 영상의 유효한 프레임을 선택하세요.")
        data = records(review)
        prior = next((r for r in data["initialization"] if r["video"] == video), None)
        raw = item["frames"][frame]
        index = body.get("detection_index")
        if index is not None and (type(index) is not int or not 0 <= index < len(raw)):
            raise ValueError("검출 상자를 선택하세요.")
        bbox = raw[index]["bbox"] if index is not None else body.get("bbox")
        if bbox is not None:
            _, shape = frame_bytes(video, frame)
            clip(bbox, shape[1], shape[0])
        if route == "/initialize":
            if index is None:
                raise ValueError("초기 대상은 고정 Detection BBox를 클릭해 선택하세요.")
            if frame == len(item["frames"])-1:
                raise ValueError("마지막 프레임은 후속 추종을 평가할 수 없습니다. 대상이 분명히 보이는 앞 프레임을 선택하세요.")
            if prior and (int(prior["initialization_frame"]),int(prior["detection_index"])) != (frame,index):
                if body.get("replace_initial") is not True:
                    raise ValueError("기존 초기 대상은 잠겨 있습니다. 초기 대상 변경을 선택하세요.")
                related = [r for r in data["ground_truth"]+data["events"] if r["video"]==video]
                if related and body.get("archive_previous") is not True:
                    raise ValueError("이 영상의 검증 이력이 있습니다. 기존 검증 보관 옵션을 선택하세요.")
                stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
                write_json(review/"archive"/f"{stamp}.json",dict(initialization=prior, records=related))
                if related:
                    for key, file, fields in (("ground_truth","target_ground_truth.csv",GT_FIELDS),
                                              ("events","target_events.csv",EVENT_FIELDS)):
                        write_csv(review/file, [r for r in data[key] if r["video"] != video], fields)
            save_row(review,"target_initialization.csv",INIT_FIELDS,("video",),
                     dict(video=video,target_id="target-1",initialization_frame=frame,detection_index=index,bbox=json.dumps(bbox)))
        elif route == "/role":
            role = body["role"]
            if role not in {"calibration","test"}:
                raise ValueError("유효한 영상 역할을 선택하세요.")
            save_row(review,"video_roles.csv",SPLIT_FIELDS,("video",),dict(video=video,role=role))
        else:
            if not prior or frame < int(prior["initialization_frame"]):
                raise ValueError("이 영상의 최초 대상부터 지정하세요.")
            if route == "/verify":
                status = body["status"]
                if status not in STATUSES or (status=="present" and bbox is None):
                    raise ValueError("대상 있음에는 Detection 또는 수동 BBox가 필요합니다.")
                if frame == int(prior["initialization_frame"]) and (status!="present" or str(index)!=prior["detection_index"]):
                    raise ValueError("초기 지정 프레임에는 확정한 대상 Detection을 사용하세요.")
                save_row(review,"target_ground_truth.csv",GT_FIELDS,("video","frame_index"),
                         dict(video=video,frame_index=frame,status=status,detection_index=index if status=="present" else "",
                              bbox=json.dumps(bbox) if status=="present" else ""))
            else:
                event = body["event"]
                end = int(body["end"])
                if event not in EVENTS or not frame <= end < len(item["frames"]):
                    raise ValueError("이벤트 시작과 끝 프레임을 확인하세요.")
                path = review/"target_events.csv"
                if body.get("delete") is True:
                    existing = [r for r in data["events"] if (r["video"],r["event"],int(r["start"]),int(r["end"]))
                                != (video,event,frame,end)]
                    write_csv(path,existing,EVENT_FIELDS)
                else:
                    save_row(review,path.name,EVENT_FIELDS,("video","event","start"),
                             dict(video=video,event=event,start=frame,end=end))

    class Handler(BaseHTTPRequestHandler):
        def respond(self, value, kind="application/json", code=200):
            body = json.dumps(value,ensure_ascii=False).encode() if kind == "application/json" else value
            self.send_response(code)
            self.send_header("Content-Type",kind)
            self.send_header("Cache-Control","no-store")
            self.send_header("X-Content-Type-Options","nosniff")
            self.send_header("Content-Length",str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def host_allowed(self):
            return self.headers.get("Host","").partition(":")[0] in {"127.0.0.1","localhost"}

        def do_GET(self):
            target = urlsplit(self.path)
            args = {key: values[0] for key, values in parse_qs(target.query).items()}
            try:
                if not self.host_allowed():
                    self.respond({"error":"Use localhost"},code=403)
                elif target.path == "/":
                    html = (HERE/"review.html").read_text(encoding="utf-8").replace("__TOKEN__",token)
                    self.respond(html.encode(),"text/html; charset=utf-8")
                elif target.path == "/health":
                    self.respond({"status":"running","interface":"target-centric"})
                elif target.path == "/api/review":
                    self.respond(review_status())
                elif target.path in {"/api/frame","/api/detections","/api/compare"}:
                    video, frame = args["video"], int(args["frame"])
                    item = active(video)
                    raw = item["frames"][frame]
                    if target.path == "/api/frame":
                        self.respond(frame_bytes(video,frame)[0],"image/jpeg")
                    elif target.path == "/api/detections":
                        self.respond(raw)
                    else:
                        run = args["run"]
                        if not re.fullmatch(r"[0-9]{8}T[0-9]{12}Z",run) or run not in run_choices():
                            raise KeyError("완료된 실행이 없습니다.")
                        slug = item["scenario"]
                        root = OUT/"runs"/run/"comparison"
                        self.respond({file.parent.parent.name: compare_rows(str(file)).get(frame)
                                      for file in sorted(root.glob(f"*/{slug}/frames.csv"))})
                else:
                    self.respond({"error":"Not found"},code=404)
            except (ValueError,TypeError,KeyError,OSError) as error:
                self.respond({"error":str(error)},code=400)

        def do_POST(self):
            if (not self.host_allowed() or self.headers.get("X-Annotation-Token") != token or
                    self.path not in {"/initialize","/verify","/event","/role"}):
                self.respond({"error":"Invalid request"},code=403)
                return
            try:
                size = int(self.headers.get("Content-Length",0))
                if not 0 < size < 10000:
                    raise ValueError("Invalid body size")
                write_action(self.path,json.loads(self.rfile.read(size)))
                self.respond(review_status())
            except (ValueError,TypeError,KeyError,OSError) as error:
                self.respond({"error":str(error)},code=400)

    review.mkdir(parents=True,exist_ok=True)
    with (review/".review.lock").open("a") as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        with HTTPServer(("127.0.0.1",port), Handler) as server:
            print(f"Target-centric tool: http://127.0.0.1:{server.server_port}/",flush=True)
            server.serve_forever()


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port",type=int,default=8766)
    serve(parser.parse_args().port)
