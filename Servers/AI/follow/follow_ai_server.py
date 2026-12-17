#!/usr/bin/env python3
"""Follow model service for the FM AI server (photo card mode). The team AI server (Servers/AI) forwards
/follow/register and /follow/track here unchanged when it runs with FOLLOW_AI_URL=http://127.0.0.1:9000.

  FM -> AI server -> this:  {robot_id, mode, image: base64 JPEG, task_id (register) | person_id (track)}
  this -> AI server -> FM:  {found, person_id (register), theta_deg (left +), distance_m (from the camera), detections}
  FM main reads: found is True and theta_deg / distance_m finite (manager._seen_person); register needs the same
  person_id REGISTER_N times in a row, so the id is fixed per robot + task.

Same rules as the robot running alone (vision.py, config.py photo values), only the camera is the FM's copy:
  register: exactly one card, whole card in view -> remember its colour, id "card-<robot>-<task>"
  track:    the box overlapping the last one (within 1 s), else the closest colour within reid_thresh
  bearing / distance: vision.observe with the camera only (a card is too low for the LiDAR)
The image is the cam_udp.py JPEG (640x480, already turned 180 like the robot's own camera).

  python3 follow_ai_server.py [--port 9000] [--model-dir DIR]     (needs: pip install ncnn fastapi uvicorn)
Uses config.py / vision.py / ncnn_adapter.py of the robot follow folder Hardware/Mate/person_following_v3/photo
(12-17: moved here from that folder so the robot branch deploy/mate holds no server code; see README.md here).
"""
import argparse
import base64
import math
import os
import sys
import threading
import time
from pathlib import Path

# HERE = Path(__file__).resolve().parent   # before 12-17: this file lived in the photo folder
HERE = Path(__file__).resolve().parents[3] / 'Hardware' / 'Mate' / 'person_following_v3' / 'photo'
sys.path.insert(0, str(HERE))
import config  # noqa: E402
from vision import appearance, appearance_dist, full_view, iou, observe, same_target  # noqa: E402

TRACK_KEEP_S = 1.0      # use box overlap only if the last sighting is this recent  [Claude 임시값]
A = config.parse([])    # photo defaults (card 0.091 m, conf_lock 0.35, conf_track 0.25, ...)


class Follower:
    def __init__(self, model_dir):
        from ncnn_adapter import DirectNCNN
        d = Path(model_dir)
        self.model = DirectNCNN(d / 'model.ncnn.param', d / 'model.ncnn.bin', 'in0', 'out0', verified_raw=True, threads=2)
        self.lock = threading.Lock()
        self.robots = {}     # robot_id -> dict(pid, ref, box, t)

    def _boxes(self, frame, conf):
        dets = self.model.detect(frame, confidence=conf)
        return [d['bbox_xyxy'] for d in dets       # same narrow-box filter as main.py
                if (d['bbox_xyxy'][2] - d['bbox_xyxy'][0]) * 640 <= A.max_aspect * (d['bbox_xyxy'][3] - d['bbox_xyxy'][1]) * 480]

    @staticmethod
    def _sighting(box):
        b, d, _, _ = observe(box, A, None)          # distance_mode camera: sensors not used
        return dict(found=True, theta_deg=round(math.degrees(b), 2), distance_m=round(d, 3))

    def register(self, rid, task_id, frame):
        with self.lock:
            boxes = self._boxes(frame, A.conf_lock)
            out = dict(found=False, detections=[[round(v, 3) for v in b] for b in boxes])
            if len(boxes) != 1 or not full_view(boxes[0]):
                out['reason'] = f'{len(boxes)} card(s), need exactly one whole card'
                return out
            sig = appearance(frame, boxes[0])
            if sig is None:
                out['reason'] = 'card too small'
                return out
            pid = f'card-{rid}-{task_id}'
            st = self.robots.get(rid)
            if st is None or st['pid'] != pid:
                st = self.robots[rid] = dict(pid=pid, ref=sig)
            st.update(box=boxes[0], t=time.monotonic())
            return {**out, **self._sighting(boxes[0]), 'person_id': pid}

    def track(self, rid, pid, frame):
        with self.lock:
            st = self.robots.get(rid)
            boxes = self._boxes(frame, A.conf_track)
            out = dict(found=False, detections=[[round(v, 3) for v in b] for b in boxes])
            if st is None or st['pid'] != pid:
                out['reason'] = 'unknown person_id (register first)'
                return out
            now, seen, how = time.monotonic(), None, ''
            if st.get('box') is not None and now - st['t'] < TRACK_KEEP_S:
                near = [b for b in boxes if same_target(st['box'], b)]
                if near:
                    seen, how = max(near, key=lambda b: iou(b, st['box'])), 'overlap'
            if seen is None:
                scored = [(appearance_dist(st['ref'], appearance(frame, b)), b) for b in boxes
                          if b[3] - b[1] > A.relock_min_h and full_view(b)]
                if scored:
                    diff, b = min(scored)
                    if diff < A.reid_thresh:
                        seen, how = b, f'colour {diff:.0f}'
            if seen is None:
                out['reason'] = 'card not found'
                return out
            if full_view(seen):                     # slow light changes, as on the robot
                sig = appearance(frame, seen)
                if sig is not None and appearance_dist(st['ref'], sig) < A.reid_thresh:
                    st['ref'] = [0.9 * r + 0.1 * g for r, g in zip(st['ref'], sig)]
            st.update(box=seen, t=now)
            return {**out, **self._sighting(seen), 'person_id': pid, 'how': how}


def decode(image_b64):
    import cv2
    import numpy as np
    try:
        frame = cv2.imdecode(np.frombuffer(base64.b64decode(image_b64, validate=True), np.uint8), cv2.IMREAD_COLOR)
    except ValueError:
        frame = None
    return frame


def make_app(follower):
    from fastapi import FastAPI, HTTPException
    from pydantic import BaseModel, ConfigDict, Field

    class Req(BaseModel):
        model_config = ConfigDict(extra='allow')
        robot_id: int = Field(gt=0)
        image: str = Field(min_length=1)

    class RegisterReq(Req):
        task_id: int | str

    class TrackReq(Req):
        person_id: str = Field(min_length=1)

    app = FastAPI(title='Pinky photo-card follow model')

    def frame_of(req):
        f = decode(req.image)
        if f is None:
            raise HTTPException(400, 'image is not a JPEG')
        return f

    @app.get('/health')
    def health():
        return dict(status='ok', robots=sorted(follower.robots))

    @app.post('/follow/register')
    def register(req: RegisterReq):
        return follower.register(req.robot_id, req.task_id, frame_of(req))

    @app.post('/follow/track')
    def track(req: TrackReq):
        return follower.track(req.robot_id, req.person_id, frame_of(req))

    return app


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('--host', default='127.0.0.1')
    p.add_argument('--port', type=int, default=9000)
    p.add_argument('--model-dir', default=os.environ.get('FOLLOW_MODEL_DIR', A.model_dir))
    a = p.parse_args()
    import uvicorn
    uvicorn.run(make_app(Follower(a.model_dir)), host=a.host, port=a.port, log_level='warning')


if __name__ == '__main__':
    main()
