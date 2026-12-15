"""Runnable bounded no-motion assembly, persistent producer + isolated app.

No hardware device inputs or motor imports. Stream must be existing HTTP MJPEG.
Explicit same-clock ingress-only packets never claim sensor capture freshness.
"""
import argparse
import os
import fcntl
import hashlib
import json
import multiprocessing as mp
from pathlib import Path
import queue
import time
from urllib.parse import urlparse
from application import launch_app
from observation import Publisher, parse


def require_local_stream(url):
    address = urlparse(url)
    if (address.scheme not in ('http','https') or address.hostname not in ('127.0.0.1','localhost','::1')
            or address.username is not None or address.password is not None):
        raise ValueError('on-device loopback stream only; no remote dependency')


def offer(mailbox, payload):
    try:
        mailbox.put_nowait(payload)
    except queue.Full:
        try: mailbox.get_nowait()
        except queue.Empty: pass
        try: mailbox.put_nowait(payload)
        except queue.Full: pass


def producer(config, mailbox, events):
    """Exactly one Net/SelectedLock lifetime, independent from app process."""
    output = Path(config['output'])
    if any(config.get(key) for key in ('range_route_module','marker_roi_module','calibration')):
        raise ValueError('final box-only runtime: historical fusion/calibration/marker routes disabled')
    count = loads = 0
    stream = cap = raw_source = range_hook = None
    def emit(payload):
        if config['stream']:
            offer(mailbox,payload)  # existing stream remains latest-only
        else:
            # Offline replay/file input is acknowledged, not needlessly dropped.
            events.send(dict(event='packet',payload=payload))
            if not events.poll(3) or events.recv() is not True:
                raise RuntimeError('consumer delivery not acknowledged')
    try:
        with (output/'producer-observations.jsonl').open('x') as wire:
            if config['replay']:
                with Path(config['replay']).open() as records:
                    for line in records:
                        item = parse(line)
                        if item['source']!=config['source'] or item['source_epoch']!=config['epoch']:
                            raise ValueError('replay source/epoch mismatch')
                        wire.write(line.rstrip()+'\n')
                        emit(line.rstrip())
                        count += 1
                        if count == config.get('pause_after_frame',0):
                            time.sleep(config.get('pause_ms',0)/1000)
                        if count >= config['frames']: break
                        time.sleep(config['replay_interval_ms']/1000)
            else:
                import cv2
                from ncnn_adapter import DirectNCNN
                from selected_lock import SelectedLock
                from target_observation import TargetObservation
                geometry = None
                if config.get('range_route_module'):
                    from local_range_hook import LocalRangeHook
                    range_hook=LocalRangeHook(config['range_route_module'],config['local_range_config'])
                if config.get('calibration'):
                    from local_geometry import CalibratedGeometry
                    geometry = CalibratedGeometry(config['calibration'],config['calibration_sha256'],config['calibration_geometry_verified'])
                model = None
                if not config.get('marker_roi_module'):
                    model = DirectNCNN(config['param'],config['weights'],config['input_blob'],config['output_blob'],verified_raw=True,threads=config['threads'])
                    loads = 1
                    events.send(dict(event='model_loaded',loads=loads))
                lock = None
                marker_callback=None
                marker_phase=None
                marker_confirmed=set()
                if config.get('marker_roi_module'):
                    from application import load_module
                    marker_callback=load_module(config['marker_roi_module'],'marker_roi_callback').confirm_roi
                publisher = Publisher(config['source'],config['deadline_ms']*1_000_000,config['epoch'])
                if config['video']:
                    cap = cv2.VideoCapture(config['video'])
                    if not cap.isOpened(): raise ValueError('offline file open failed')
                elif config.get('capture_module'):
                    from owned_raw_source import OwnedRawSource
                    raw_source = OwnedRawSource(config['capture_module'],config['seconds'],0,
                        confirm_exclusive_owner=config['confirm_exclusive_owner'])
                    raw_source.start()
                else:
                    require_local_stream(config['stream'])
                    from live_stream import LatestMJPEG
                    from mjpeg_parts import parts
                    stream = LatestMJPEG(config['stream'],parts)
                    stream.start()
                deadline = time.monotonic()+config['seconds']
                while count < config['frames'] and time.monotonic()<deadline:
                    if config.get('_stop_event') is not None and config['_stop_event'].is_set(): break
                    raw_metadata = None
                    if cap is not None:
                        ok,frame = cap.read()
                        if not ok: break
                        ingress = time.monotonic_ns()
                    elif raw_source is not None:
                        owned = raw_source.take()
                        if owned is None:
                            if not raw_source.thread.is_alive():
                                if raw_source.error: raise RuntimeError(raw_source.error)
                                break
                            time.sleep(.001)
                            continue
                        frame,raw_metadata = owned
                        ingress = raw_metadata['capture_received_monotonic_ns']
                    else:
                        item = stream.take(config['deadline_ms']*1_000_000)
                        if item is None:
                            if stream.disconnected and not stream.thread.is_alive(): break
                            time.sleep(.001)
                            continue
                        frame,ingress = item['frame'],item['receive_time_ns']
                    if marker_callback is not None and raw_metadata is not None:
                        request_path=Path(config['marker_phase_request'])
                        request=json.loads(request_path.read_text()) if request_path.exists() else {}
                        requested=request.get('phase')
                        if requested in ('center','left') and requested not in marker_confirmed:
                            confirmation=marker_callback(frame,phase=requested,
                                frame_sequence=raw_metadata['frame_id'],output=output/('marker-roi-'+requested+'.json'))
                            marker_confirmed.add(requested)
                            marker_phase=requested
                            # Exact transient confirmation frame projection, not a
                            # later substituted frame/detector/person bbox.
                            if range_hook is not None:
                                projection=range_hook.marker_projection(frame,raw_metadata,marker_phase)
                                projection['operator_confirmation']=confirmation
                                with (output/'marker-projections.jsonl').open('a') as log:
                                    log.write(json.dumps(projection,default=str)+'\n')
                        elif marker_phase is not None and range_hook is not None:
                            with (output/'marker-projections.jsonl').open('a') as log:
                                log.write(json.dumps(range_hook.marker_projection(frame,raw_metadata,marker_phase),default=str)+'\n')
                    detections = [] if marker_callback is not None else model.detect(frame)
                    if lock is None:
                        if config['selection_bbox'] is not None:
                            lock = SelectedLock(config['selection_bbox'],config['target_id'],config['generation'])
                        elif (config['sole_person'] and len(detections) == 1
                              and SelectedLock.usable_detection(detections[0], margin=.02)):
                            lock = SelectedLock(detections[0]['bbox_xyxy'],config['target_id'],config['generation'])
                        if lock is not None:
                            (output/'selection.json').write_text(json.dumps(dict(frame=count,bbox=lock.box,target_id=lock.target_id,generation=lock.generation)))
                    selected = lock.associate(detections) if lock is not None else None
                    now_ns = time.monotonic_ns()
                    if lock is not None and (ingress>now_ns or now_ns-ingress>publisher.stale_ns):
                        lock.lost = True
                        lock.stop_reason = 'ingress_stale'
                        selected = None
                    observation_status = ('valid' if selected else
                        'invalid' if lock is None or lock.stop_reason in ('invalid_or_clipped_box','ingress_stale') else 'lost')
                    payload = publisher.publish(count,ingress,selected['bbox_xyxy'] if selected else None,
                        selected['confidence'] if selected else 0.,target_id=lock.target_id if lock else None,
                        lock_generation=lock.generation if lock else 0,status=observation_status)
                    packet = json.loads(payload)
                    packet['capture_clock_id'] = 'producer-local-ingress-only-not-sensor'
                    packet['range_m'] = packet['bearing_rad'] = None
                    if selected is not None and geometry is not None:
                        if raw_metadata is not None:
                            # No actual runtime convention reference has yet been
                            # independently tied to the existing calibration.
                            geometry.verified = False
                        estimate = geometry.estimate(selected['bbox_xyxy'],frame.shape[1],frame.shape[0])
                        packet['bearing_rad'],packet['range_m'] = estimate['bearing_rad'],estimate['range_m']
                        with (output/'geometry-diagnostics.jsonl').open('a') as diagnostics:
                            diagnostics.write(json.dumps(dict(frame=count,**estimate))+'\n')
                    payload = TargetObservation.from_packet(packet).wire
                    if range_hook is not None:
                        estimate=range_hook.observe(frame,raw_metadata,selected,detections,lock.target_id if lock else None)
                        packet['range_m'],packet['bearing_rad']=estimate['range_m'],estimate['bearing_rad']
                        payload=TargetObservation.from_packet(packet).wire
                        with (output/'local-range-diagnostics.jsonl').open('a') as diagnostics:
                            diagnostics.write(json.dumps(dict(frame=count,**estimate),default=str)+'\n')
                    if raw_metadata is not None:
                        with (output/'raw-capture-diagnostics.jsonl').open('a') as diagnostics:
                            diagnostics.write(json.dumps(dict(frame=count,metadata=raw_metadata,
                                detection_count=len(detections),
                                candidate_bbox=detections[0]['bbox_xyxy'] if len(detections) == 1 else None,
                                lock_reason=lock.stop_reason if lock is not None else 'selection_pending',
                                timing=raw_source.diagnostic(raw_metadata,time.monotonic_ns())),default=str)+'\n')
                    wire.write(payload+'\n')
                    emit(payload)
                    count += 1
        events.send(dict(event='producer_done',frames=count,model_loads=loads))
    except Exception as error:
        events.send(dict(event='producer_error',error=repr(error)))
    finally:
        if cap is not None: cap.release()
        if stream is not None:
            stream.close()
            stream.thread.join(timeout=2.5)
        if raw_source is not None: raw_source.close()
        if range_hook is not None: range_hook.close()
        events.close()  # real pipe EOF is authoritative, no terminal packet needed
        mailbox.cancel_join_thread()  # never block process EOF on unconsumed pending slot


def call(channel,action,**fields):
    channel.send(dict(action=action,**fields))
    if not channel.poll(3): raise TimeoutError('application acknowledgment')
    result = channel.recv()
    if not result.get('ok'): raise RuntimeError(result)
    return result


def run(config):
    output = Path(config['output'])
    output.mkdir(parents=True,exist_ok=False)
    # Caller supplies a persistent per-source state file; keep its lock until exit.
    state_path = Path(config['session_state'])
    state_path.parent.mkdir(parents=True,exist_ok=True)
    with state_path.open('a+') as state:
        fcntl.flock(state,fcntl.LOCK_EX|fcntl.LOCK_NB)
        state.seek(0)
        text = state.read()
        previous = json.loads(text) if text else {}
        if config['epoch'] <= previous.get(config['source'],-1):
            raise ValueError('epoch must advance persisted per-source fence')
        previous[config['source']] = config['epoch']
        state.seek(0); state.truncate()
        state.write(json.dumps(previous)); state.flush()
        import os
        os.fsync(state.fileno())
        app,channel = launch_app(config['controller_module'],None,config['deadline_ms']*1_000_000)
        ctx = mp.get_context('spawn')
        mailbox = ctx.Queue(maxsize=1)
        receive_events,send_events = ctx.Pipe(duplex=True)
        process = ctx.Process(target=producer,args=(config,mailbox,send_events))
        process.start(); send_events.close()
        opened = False
        producer_events = []
        submitted = 0
        delivery_ms = []
        session_token = None
        eof_seen = False
        start = time.monotonic()
        try:
            while time.monotonic()-start < config['seconds']+5:
                payload = None
                offline_packet = False
                if receive_events.poll():
                    try:
                        message = receive_events.recv()
                        if message['event']=='packet':
                            payload = message['payload']
                            offline_packet = True
                        else: producer_events.append(message)
                    except EOFError:
                        eof_seen = True
                        break
                if payload is None:
                    try: payload = mailbox.get(timeout=.005)
                    except queue.Empty:
                        if not process.is_alive():
                            eof_seen = True
                            break
                        continue
                packet = parse(payload)
                if packet['status']!='valid' and not opened:
                    if offline_packet: receive_events.send(True)
                    continue
                if not opened:
                    session_token = call(channel,'open',binding=dict(source=config['source'],epoch=config['epoch'],target_id=config['target_id'],generation=config['generation']),**json.loads(Path(os.environ['PFV2_LOCAL_OPEN_CONFIG']).read_text()))['token']
                    opened = True
                # Direct serialized receive: no per-packet process/module init.
                delivery_start = time.monotonic_ns()
                try: call(channel,'receive_v1',payload=payload,token=session_token)
                except RuntimeError:
                    if offline_packet: receive_events.send(False)
                    break  # app retired: no implicit reopen
                delivery_ms.append((time.monotonic_ns()-delivery_start)/1e6)
                if offline_packet: receive_events.send(True)
                submitted += 1
            # EOF/deadline handshake retires before any further submission.
            eof_ack = call(channel,'eof')
            snapshot = call(channel,'snapshot')
            assert snapshot['latest'] is None and snapshot['token'] is None
            assert all(x==[0.,0.] for x in snapshot['outputs'])
            summary = dict(eof_seen=eof_seen,eof_ack=eof_ack,submitted=submitted,
                direct_receive_ack_ms=delivery_ms,
                producer_events=producer_events,final=snapshot,elapsed_s=time.monotonic()-start,
                scope='no-motion; ingress clock only; no sensor mapping or SafetyEvidence')
            (output/'assembly-summary.json').write_text(json.dumps(summary,indent=2))
            print(json.dumps(dict(submitted=submitted,eof_ack=True,latest=None,producer_events=producer_events)),flush=True)
            return summary
        finally:
            if process.is_alive(): process.terminate()
            process.join(2)
            try: call(channel,'shutdown')
            finally:
                app.join(3)
                if app.is_alive(): app.terminate(); app.join(1)
                channel.close(); receive_events.close(); mailbox.close()


def main():
    p = argparse.ArgumentParser()
    source = p.add_mutually_exclusive_group(required=True)
    source.add_argument('--replay',type=str)
    source.add_argument('--video',type=str)
    source.add_argument('--stream',type=str)
    source.add_argument('--capture-module',type=str,help='explicit separately reviewed W2 local_capture.py path')
    p.add_argument('--confirm-exclusive-owner',action='store_true')
    for name in ('controller-module','source','session-state','output'):
        p.add_argument('--'+name,required=True)
    p.add_argument('--epoch',type=int,required=True)
    p.add_argument('--target-id',type=int,required=True)
    p.add_argument('--generation',type=int,required=True)
    p.add_argument('--param'); p.add_argument('--weights')
    p.add_argument('--input-blob',default='in0'); p.add_argument('--output-blob',default='out0')
    p.add_argument('--sole-person',action='store_true')
    p.add_argument('--selection-bbox',type=float,nargs=4)
    p.add_argument('--frames',type=int,default=32)
    p.add_argument('--seconds',type=float,default=10)
    p.add_argument('--deadline-ms',type=int,default=1000)
    p.add_argument('--threads',type=int,default=2)
    p.add_argument('--replay-interval-ms',type=int,default=20)
    p.add_argument('--calibration')
    p.add_argument('--range-route-module',help='explicit W2 range_route.py source path')
    p.add_argument('--local-range-config',help='reviewed local Fusion config/association/manifest JSON')
    p.add_argument('--marker-roi-module',help='W3 marker_roi.py explicit callback path; no person detection in this mode')
    p.add_argument('--marker-phase-request',help='local JSON file with phase center or left, explicit operator request')
    p.add_argument('--calibration-sha256')
    p.add_argument('--calibration-geometry-verified',action='store_true',help='explicit reviewed raw/crop/flip/rectification match')
    p.add_argument('--pause-after-frame',type=int,default=0,help='bounded replay-only CPU fault injection')
    p.add_argument('--pause-ms',type=int,default=0)
    a = p.parse_args()
    if min(a.epoch,a.target_id,a.generation)<0 or a.frames<1 or not 0<a.seconds<=120 or a.deadline_ms<=0:
        p.error('bounded positive limits and nonnegative binding required')
    if a.stream:
        try: require_local_stream(a.stream)
        except ValueError as error: p.error(str(error))
    if not a.replay and (not a.param or not a.weights or not (a.sole_person or a.selection_bbox)):
        p.error('explicit model and selection authorization required')
    if a.video and not Path(a.video).is_file(): p.error('existing offline video only')
    if a.calibration and not a.calibration_sha256: p.error('explicit calibration provenance hash required')
    if a.range_route_module and not a.local_range_config: p.error('local range config required')
    if a.marker_roi_module and not (a.marker_phase_request and a.range_route_module and a.capture_module):
        p.error('marker callback needs owned raw capture, range route and phase request file')
    if a.capture_module and not a.confirm_exclusive_owner: p.error('raw capture requires explicit single-owner takeover assertion')
    open_config = json.loads(Path(os.environ['PFV2_LOCAL_OPEN_CONFIG']).read_text())
    if 'live_profile' in open_config and not a.capture_module:
        p.error('live profile requires the reviewed on-device capture path')
    if not 0<=a.pause_ms<=2000 or (a.pause_after_frame and not a.replay): p.error('pause is bounded replay-only test')
    run(vars(a))


if __name__ == '__main__': main()
