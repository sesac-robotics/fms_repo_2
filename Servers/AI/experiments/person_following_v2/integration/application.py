"""Lane-owned CPU no-motion app. Parent event loop alone owns controller state.

Protocol is local multiprocessing Pipe messages, never a network or robot API.
Inference runs in spawned processes, so its GIL/block cannot own the timer.
Controller module must export Controller and NoMotionSink; inference module infer.
"""
import importlib.util
import json
import multiprocessing as mp
from multiprocessing.connection import wait
from pathlib import Path
import sys
import time
import uuid
from observation import parse


def load_module(path, name):
    spec = importlib.util.spec_from_file_location(name, Path(path).resolve(strict=True))
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def inference_process(connection, module_path, token, job):
    try:
        module = load_module(module_path, 'lane_inference')
        payload = module.infer(job)
        if not isinstance(payload,str) or len(payload)>8192:
            raise ValueError('inference must return bounded v1 JSON string')
        connection.send((token, payload))
    finally:
        connection.close()  # Actual EOF/process death is observed by parent.


def serve(control, controller_path, inference_path, timeout_ns=100_000_000):
    """Blocking application entrypoint. Only this event loop mutates controller.

    open binds explicit source/epoch/selected identity; submit is capacity-one.
    eof retires session before any later worker result can mutate state.
    Timeout uses strict >= deadline, no final producer packet required.
    """
    if type(timeout_ns) is not int or timeout_ns <= 0:
        raise ValueError('positive watchdog bound')
    module = load_module(controller_path,'lane_controller')
    ctx = mp.get_context('spawn')
    controller = None
    token = binding = None
    retired_epoch = {}
    last_delivery = None
    last_sequence = last_frame = -1
    pending = None
    workers = {}  # pipe -> (process, token); each job has immutable session token.
    events = []
    outputs = []
    rejected = 0
    alive = True

    def event(kind, **fields):
        events.append(dict(kind=kind, time_ns=time.monotonic_ns(), **fields))

    def retire(reason):
        nonlocal token, pending
        if controller is not None:
            controller.disconnect()
        if token is not None:
            event('invalidated',reason=reason,token=token)
        token = None
        pending = None

    def watchdog():
        if token is not None and last_delivery is not None and time.monotonic_ns()-last_delivery >= timeout_ns:
            retire('deadline')

    def launch(job, session):
        parent, child = ctx.Pipe(duplex=False)
        process = ctx.Process(target=inference_process,args=(child,inference_path,session,job))
        process.start()
        child.close()
        workers[parent] = (process,session)
        event('worker_started',pid=process.pid,token=session)

    def deliver(payload, session, quality=None):
        nonlocal rejected,last_sequence,last_frame,last_delivery
        watchdog()
        if token is None or session != token:
            rejected += 1
            event('retired_result_rejected',session=session)
            return dict(ok=False,reason='retired_session')
        try:
            if not isinstance(payload,str) or len(payload)>8192:
                raise ValueError('bounded wire payload required')
            item = parse(payload)
            if (item['source'] != binding['source'] or item['source_epoch'] != binding['epoch'] or
                    item['target_id'] != binding['target_id'] or item['lock_generation'] != binding['generation'] or
                    item['sequence'] <= last_sequence or item['frame_sequence'] <= last_frame):
                raise ValueError('binding/order')
            now = time.monotonic_ns()
            accepted = controller.receive_context(item,now,quality) if hasattr(controller,'receive_context') else controller.receive(item,now)
            last_sequence,last_frame = item['sequence'],item['frame_sequence']
            last_delivery = now
            output = module.NoMotionSink().emit(controller.intent(now,safety=None))
            if tuple(output)!=(0.,0.): raise RuntimeError('NoMotionSink protocol violation')
            outputs.append(list(output))
            event('delivered',accepted=accepted,sequence=last_sequence,token=token)
            return dict(ok=True,accepted=accepted,receive_ns=now)
        except (ValueError,TypeError,KeyError):
            rejected += 1
            retire('invalid_result')
            return dict(ok=False,reason='invalid_result')

    try:
        while alive:
            if controller is not None: controller.intent(time.monotonic_ns(),safety=None)
            watchdog()
            ready = wait([control,*workers],timeout=.005)
            # One control command per iteration; callers use sequential ACKs.
            if control in ready:
                try:
                    command = control.recv()
                except EOFError:
                    retire('control_eof')
                    break
                action = command['action']
                if action == 'open':
                    candidate = command['binding']
                    source, epoch, target, generation = (candidate[k] for k in ('source','epoch','target_id','generation'))
                    if not isinstance(source,str) or not source or any(type(v) is not int or v<0 for v in (epoch,target,generation)) or epoch <= retired_epoch.get(source,-1):
                        control.send(dict(ok=False,reason='binding/epoch'))
                        continue
                    retire('rebind')
                    retired_epoch[source] = epoch
                    binding = dict(candidate)
                    token = uuid.uuid4().hex  # internal callback token, never v1 epoch.
                    LocalController = getattr(module,'LocalController',None) or getattr(module,'Controller')
                    controller = LocalController(clock_id='untrusted-no-motion',max_age_ns=timeout_ns,
                        max_safety_age_ns=timeout_ns,stand_off_m=1.,forward_gain=0.,max_forward=0.,max_turn=0.)
                    if hasattr(controller,'configure'):
                        controller.configure(binding,command['settings'],command['safety'])
                    if 'live_profile' in command:
                        try:
                            controller.start_live_scan(command['live_profile'], command['live_profile_sha256'])
                        except (OSError, ValueError, KeyError, ImportError) as error:
                            retire('local_scan_start_failed')
                            control.send(dict(ok=False,reason=str(error)))
                            continue
                    last_delivery = None
                    last_sequence = last_frame = -1
                    event('opened',token=token,epoch=epoch)
                    control.send(dict(ok=True,token=token))
                elif action == 'receive_v1':
                    control.send(deliver(command.get('payload'),command.get('token'),command.get('quality')))
                elif action == 'submit':
                    if token is None:
                        control.send(dict(ok=False,reason='retired'))
                        continue
                    # One active worker per session, one overwriteable pending job.
                    if any(t==token for _,t in workers.values()):
                        pending = (token,command['job'])
                    else:
                        launch(command['job'],token)
                    control.send(dict(ok=True))
                elif action == 'eof':
                    retire('transport_eof')
                    control.send(dict(ok=True))
                elif action == 'kill_worker':
                    for process,session in workers.values():
                        if session==token and process.is_alive():
                            process.kill()
                    control.send(dict(ok=True))
                elif action == 'local_sensors':
                    if token is None or command.get('token')!=token:
                        control.send(dict(ok=False))
                    else:
                        from person_following.sensor_fusion.scan import Scan
                        import numpy as np
                        data=dict(command['scan']);data['base_from_scan']=np.asarray(data['base_from_scan'])
                        controller.core.scan(Scan(**data),time.monotonic_ns())
                        controller.core.feedback(time.monotonic_ns(),command['rpm'],command['watchdog'])
                        control.send(dict(ok=True))
                elif action == 'snapshot':
                    watchdog()
                    control.send(dict(ok=True,latest=controller.latest if controller else None,
                        token=token,rejected=rejected,events=list(events),outputs=list(outputs),
                        active_workers=sum(p.is_alive() for p,_ in workers.values()),diagnostics=controller.diagnostics(time.monotonic_ns()) if controller and hasattr(controller,'diagnostics') else None))
                elif action == 'shutdown':
                    retire('shutdown')
                    control.send(dict(ok=True))
                    alive = False
                else:
                    control.send(dict(ok=False,reason='unknown command'))
            for connection in ready:
                if connection is control:
                    continue
                process, session = workers.pop(connection)
                delivered = False
                try:
                    result_token,payload = connection.recv()
                    result = deliver(payload,result_token if result_token==session else None)
                    delivered = result['ok']
                    if delivered and pending is not None and pending[0]==token:
                        launch(pending[1],token)
                        pending = None
                except (EOFError,OSError):
                    if session==token:
                        retire('worker_eof')
                except (ValueError,TypeError,KeyError):
                    if session==token:
                        retire('invalid_result')
                finally:
                    connection.close()
                    process.join(timeout=.01)
                # A normal one-job worker closes after its result; job completion
                # is distinct from producer transport EOF. Kill before result is EOF.
                if not delivered and pending is not None and token is None:
                    pending = None
    finally:
        retire('app_finally')
        for connection,(process,_) in workers.items():
            if process.is_alive():
                process.terminate()
            process.join(timeout=1)
            connection.close()
        control.close()


def launch_app(controller_path, inference_path, timeout_ns=100_000_000):
    ctx = mp.get_context('spawn')
    client,server = ctx.Pipe()
    process = ctx.Process(target=serve,args=(server,controller_path,inference_path,timeout_ns))
    process.start()
    server.close()
    return process,client
