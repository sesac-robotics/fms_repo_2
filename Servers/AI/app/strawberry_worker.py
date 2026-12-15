"""Dedicated inference process; retains the validated object pipeline and durable spool."""
import ctypes
import inspect
import json
import os
import signal
import shutil
import sys
import textwrap
import threading
import time
import uuid
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CODE = ROOT / 'app' / 'strawberry'
ASSETS = Path(os.environ.get('STRAWBERRY_ASSETS_DIR', str(ROOT / 'assets' / 'strawberry'))).expanduser().resolve()
sys.path.insert(0, str(CODE))
sys.path.insert(0, str(ROOT.parents[1]))
os.environ.setdefault('YOLO_CONFIG_DIR', str(Path(os.environ.get('STRAWBERRY_RUNS_DIR', '/tmp/farmmate-ai')) / '.ultralytics'))
os.environ.setdefault('MPLCONFIGDIR', str(Path(os.environ.get('STRAWBERRY_RUNS_DIR', '/tmp/farmmate-ai')) / '.matplotlib'))
os.environ['YOLO_AUTOINSTALL'] = 'false'


def main():
    # If the server dies unexpectedly, request the same graceful worker shutdown.
    parent = os.getppid()
    libc = ctypes.CDLL(None, use_errno=True)
    if libc.prctl(1, signal.SIGTERM) != 0:
        raise OSError(ctypes.get_errno(), 'cannot set parent-death signal')
    if os.getppid() != parent:
        raise RuntimeError('server exited during worker startup')
    import cv2
    import numpy as np
    import torch
    from ultralytics import YOLO
    from cropai.configuration import load_config
    from cropai.adapters import FruitDetector, Tracker
    import cropai.adapters as adapters
    import cropai.object_pipeline as op
    from cropai.contracts import FramePacket
    from candidate import Gate, GateDetector, ArchivePipeline
    from dispatcher_v2 import Dispatcher
    from motion import MotionTracker
    from quality import capture_edge
    from durable import atomic_write

    status_file = Path(os.environ['STRAWBERRY_STATUS_FILE'])
    runs = Path(os.environ['STRAWBERRY_RUNS_DIR']).expanduser().resolve()
    out = runs / 'run_active'
    out.mkdir(parents=True, exist_ok=True)
    for name in ('preview.json', 'preview.jpg'):
        (out / name).unlink(missing_ok=True)
    def status(state, **extra):
        atomic_write(status_file, json.dumps({'state': state, **extra}, ensure_ascii=False).encode())
    def session_status(state, **extra):
        atomic_write(out / 'session_status.json', json.dumps({'status': state, **extra}, ensure_ascii=False).encode())

    stop = threading.Event()
    def stop_signal(*_): stop.set()
    signal.signal(signal.SIGTERM, stop_signal)
    signal.signal(signal.SIGINT, stop_signal)
    dispatcher = pipeline = source = None
    processing_error = None
    try:
        status('initializing')
        if not torch.cuda.is_available():
            raise RuntimeError('CUDA is unavailable in the inference process')
        os.chdir(ROOT)
        cfg = load_config(str(Path(os.environ.get('STRAWBERRY_CONFIG', str(ROOT / 'config' / 'strawberry.yaml')))))
        cfg['detector']['weights'] = str(ASSETS / 'T02.pt')
        torch.set_num_threads(4)
        source_code = textwrap.dedent(inspect.getsource(FruitDetector.infer)).replace("head=self.model.model.model[-1] if hasattr(self.model,'model') else None", 'head=None')
        namespace = {}
        exec(compile(source_code, 'detector_engine', 'exec'), adapters.__dict__, namespace)
        class Engine(FruitDetector):
            infer = namespace['infer']
        detector = Engine(cfg['detector'])
        detector.model = YOLO(str(ASSETS / 'T02.engine'), task='detect')
        detector.config = {**detector.config, 'predict_args': {**detector.config.get('predict_args', {}), 'rect': False}}
        gate = Gate()
        dispatcher = Dispatcher(out, gate, {'t05': ASSETS / 'T05.pt', 'resnet': ASSETS / 'disease_resnet50.pt', 't05_engine': ASSETS / 'T05.engine', 'resnet_engine': ASSETS / 'resnet50_fp16.engine'}, quota=int(os.environ.get('STRAWBERRY_SPOOL_QUOTA', 536870912)), min_free=int(os.environ.get('STRAWBERRY_MIN_FREE', 67108864)), finish_timeout=float(os.environ.get('STRAWBERRY_FINISH_TIMEOUT', 30)))
        # Recovery can already be active; serialize model warmup with its GPU work.
        with gate.lock:
            detector.model.predict(np.zeros((640, 640, 3), dtype=np.uint8), device='cuda', imgsz=640, verbose=False, rect=False)
            dispatcher.t.model.predict(np.zeros((224, 224, 3), dtype=np.uint8), device='cuda', imgsz=224, verbose=False)
            from types import SimpleNamespace
            from cropai.contracts import InspectionRequest
            from cropai.object_models import Job
            sample = np.zeros((80, 80, 3), dtype=np.uint8)
            request = InspectionRequest('warmup', 'warmup', 'warmup', 1, sample, track_id='warmup', kind='disease')
            dispatcher.d.infer_many([Job(request, SimpleNamespace(image=sample, object_id='warmup'), 'warmup', 0)])
            torch.cuda.synchronize()
        if dispatcher.fatal or dispatcher.recovery_errors or dispatcher.spool.problems:
            raise RuntimeError('spool recovery errors: ' + str(dispatcher.fatal or dispatcher.recovery_errors or dispatcher.spool.problems))
        status('ready', input='idle')
        input_path = os.environ.get('STRAWBERRY_INPUT', '')
        if not input_path:
            while not stop.wait(0.25):
                if dispatcher.fatal: raise RuntimeError(dispatcher.fatal)
            return
        rotation = int(os.environ.get('STRAWBERRY_CAMERA_ROTATION', '0'))
        if rotation not in (0, 180): raise ValueError('STRAWBERRY_CAMERA_ROTATION must be 0 or 180')
        sid = uuid.uuid4().hex
        session_status('RUNNING', session_id=sid)
        class Track:
            def __init__(self, t): self.t=t
            def reset(self): self.t.reset()
            def update(self, *args): return self.t.update(*args)
        class Detector:
            def __init__(self, wrapped): self.wrapped=wrapped; self.ms=[]
            def infer(self, packet):
                t=time.monotonic(); result=self.wrapped.infer(packet); self.ms.append((time.monotonic()-t)*1000); return result
        class Pipeline(ArchivePipeline):
            def finalize(self, record, reason):
                record.update(robot_id=os.environ.get('STRAWBERRY_ROBOT_ID', 'mate3'), robot_pose=None, coordinate_frame=None, pose_valid=False)
                super().finalize(record, reason)
        tracker = Track(MotionTracker(Tracker(cfg.get('tracker', {}).get('type', 'botsort'), cfg.get('tracker', {}).get('config'))))
        op.capture = capture_edge
        pipeline = Pipeline(GateDetector(Detector(detector), gate), tracker, [], {**cfg['object'], 'mode':cfg['mode'], 'lost_seconds':1.0}, out, dispatcher=dispatcher)
        # A single receiver thread owns VideoCapture; inference always consumes the latest frame.
        latest = {'frame': None, 'id': 0, 'done': False, 'error': None}
        lock = threading.Lock()
        is_file = Path(input_path).is_file()
        def read_frames():
            if input_path.startswith('udp://'):
                from urllib.parse import urlparse
                from strawberry_transport.receiver import Receiver
                parsed = urlparse(input_path)
                receiver = None
                try:
                    receiver = Receiver(parsed.hostname or '0.0.0.0', parsed.port or 5101,
                        robot_id=os.environ.get('STRAWBERRY_ROBOT_ID', 'mate3').removeprefix('mate')).start()
                    seen = stream_id = None
                    last_at = time.monotonic()
                    timeout = float(os.environ.get('STRAWBERRY_INPUT_TIMEOUT', '5'))
                    while not stop.is_set():
                        got = receiver.get()
                        if got is None or (got[0].get('stream_id'), got[0].get('frame_id')) == seen:
                            if seen is not None and time.monotonic() - last_at > timeout:
                                with lock: latest.update(error='stream_disconnected')
                                break
                            stop.wait(.01); continue
                        meta, jpeg, received = got
                        if stream_id is None: stream_id = meta.get('stream_id')
                        if meta.get('stream_id') != stream_id:
                            with lock: latest.update(error='stream_changed')
                            break
                        image = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
                        if image is None: continue
                        fid = meta.get('frame_id')
                        if not isinstance(fid, int) or fid < 0: continue
                        if rotation == 180: image = cv2.rotate(image, cv2.ROTATE_180)
                        seen = (stream_id, fid); last_at = time.monotonic()
                        with lock: latest.update(frame=(received, image, dict(meta)), id=fid+1)
                except Exception as exc:
                    with lock: latest.update(error='input_error: '+repr(exc))
                finally:
                    if receiver: receiver.close()
                    with lock: latest['done']=True
                return
            try:
                cap=cv2.VideoCapture(input_path)
            except Exception as exc:
                with lock: latest.update(done=True, error='input_error: '+repr(exc))
                return
            if not cap.isOpened():
                with lock: latest.update(done=True, error='input_open_failed')
                return
            writer=None
            recording=os.environ.get('STRAWBERRY_RECORD_VIDEO', '1') == '1'
            try:
                with (out/'input_frames.jsonl').open('a') as log:
                    while not stop.is_set():
                        ok, image=cap.read()
                        received=time.monotonic()
                        if not ok:
                            with lock: latest.update(done=True, error=None if is_file else 'stream_disconnected')
                            return
                        if rotation == 180: image=cv2.rotate(image, cv2.ROTATE_180)
                        if recording:
                            if shutil.disk_usage(out).free < int(os.environ.get('STRAWBERRY_RECORD_MIN_FREE', 536870912)):
                                with lock: latest.update(done=True, error='record_low_disk')
                                return
                            if writer is None:
                                writer=cv2.VideoWriter(str(out/('received_'+sid+'.mp4')),cv2.VideoWriter_fourcc(*'mp4v'),float(os.environ.get('STRAWBERRY_INPUT_FPS',30)),(image.shape[1],image.shape[0]))
                                if not writer.isOpened():
                                    with lock: latest.update(done=True, error='video_writer_failed')
                                    return
                            writer.write(image)
                        with lock:
                            latest.update(frame=(received, image, {}), id=latest['id']+1)
                            frame_id=latest['id']
                        log.write(json.dumps({'session_id':sid,'frame_id':frame_id,'received_monotonic':received,'received_unix':time.time(),'source_capture_timestamp':None,'width':image.shape[1],'height':image.shape[0]})+'\n')
                        log.flush()
                        if is_file: stop.wait(1 / float(os.environ.get('STRAWBERRY_INPUT_FPS', 30)))
            except Exception as exc:
                with lock: latest.update(done=True, error='input_error: '+repr(exc))
            finally:
                if writer: writer.release()
                cap.release()
                with lock: latest['done']=True
        source=threading.Thread(target=read_frames, daemon=True)
        source.start()
        status('ready', input='running', session_id=sid)
        last=0
        period=1 / float(os.environ.get('STRAWBERRY_PROCESSING_FPS', 15))
        while not stop.is_set():
            with lock: frame, fid, done, error=latest['frame'], latest['id'], latest['done'], latest['error']
            if frame is not None and fid != last:
                stamp, image, metadata=frame; last=fid; gate.next_deadline=time.monotonic()+period
                result=pipeline.process(FramePacket('camera', sid, fid, stamp, image, robot_id=os.environ.get('STRAWBERRY_ROBOT_ID', 'mate3'), metadata=metadata), media_timestamp=stamp)
                if result:
                    for obj in result['objects']:
                        observations=pipeline.pool.for_object(obj['object_id'])
                        if observations: dispatcher.request_preview(obj['object_id'], max(observations, key=lambda x:x.quality['score']))
                    with dispatcher.preview_lock: preview=dict(dispatcher.preview_results)
                    with dispatcher.spool.lock:
                        jobs = dict(dispatcher.spool.db.execute('SELECT state, count(*) FROM jobs GROUP BY state').fetchall())
                        finalized = dispatcher.spool.db.execute('SELECT count(*) FROM final_results').fetchone()[0]
                    frame_result={'session_id': sid, 'frame_id': fid, 'objects': result['objects'], 'previews': preview, 'jobs': jobs, 'finalized_count': finalized}
                    atomic_write(out/'preview.json', json.dumps(frame_result, ensure_ascii=False, default=str).encode())
                    with (out/'frames_ai.jsonl').open('a') as journal:
                        journal.write(json.dumps(frame_result, ensure_ascii=False, default=str)+'\n')
                    view=image.copy()
                    for obj in result['objects']:
                        x1,y1,x2,y2=map(int,obj['bbox'])
                        cv2.rectangle(view,(x1,y1),(x2,y2),(0,255,0),1)
                        uid=obj['object_id']; pv=preview.get(uid, {})
                        rip=pv.get('ripeness', {}); disease=pv.get('disease', {})
                        r='unknown' if rip.get('uncertain') else str(rip.get('ripeness',{}).get('label','pending'))
                        d='unknown' if disease.get('uncertain') else str(disease.get('class_name','pending'))
                        cv2.putText(view, str(obj['track_id'])+' '+uid[:6]+' R:'+r+' D:'+d, (x1,max(18,y1)), cv2.FONT_HERSHEY_SIMPLEX, .4, (255,255,255), 1, cv2.LINE_AA)
                    ok,jpeg=cv2.imencode('.jpg',view)
                    if ok: atomic_write(out/'preview.jpg',jpeg.tobytes())
                stop.wait(max(0, gate.next_deadline-time.monotonic()))
            elif done:
                processing_error=error
                break
            else: stop.wait(.01)
            if dispatcher.fatal: raise RuntimeError(dispatcher.fatal)
        if last == 0 and not stop.is_set() and processing_error is None:
            processing_error='input_no_frames'
        status('failed' if processing_error else 'ready', input='failed' if processing_error else 'draining', session_id=sid, error=processing_error)
    except Exception as exc:
        processing_error = repr(exc)
        status('failed', error=processing_error)
        raise
    finally:
        requested = stop.is_set()
        stop.set()
        errors=[]
        if pipeline:
            try: pipeline.close()
            except Exception as exc: errors.append('pipeline.close: '+repr(exc))
        if dispatcher:
            try:
                summary=dispatcher.finish()
                if summary.get('incomplete') or summary.get('failed') or summary.get('recovery_problems'): errors.append(str(summary))
            except Exception as exc: errors.append('dispatcher.finish: '+repr(exc))
        if source:
            source.join(timeout=2)
            if source.is_alive(): errors.append('input thread did not stop')
        if pipeline: session_status('FAILED' if processing_error or errors else 'COMPLETED', session_id=sid, error=processing_error, problems=errors)
        if errors: status('failed', error='; '.join(errors))
        elif pipeline and not processing_error and not requested:
            status('ready', input='finished', session_id=sid)
            stop.clear()
            while not stop.wait(.25): pass

    if processing_error or errors:
        raise SystemExit(1)

if __name__ == '__main__':
    main()
