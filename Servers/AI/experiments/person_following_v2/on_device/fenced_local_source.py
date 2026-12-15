"""W3 --source-module adapter with W1 exclusive persistent session fence.

Camera takeover/rollback remains coordinator-owned external supervisor. Import
opens nothing. Run only inside that approved single-owner window.
"""
import fcntl
import json
import os
from pathlib import Path
import queue
from assembly import producer
from target_observation import TargetObservation


def run(offer,closed,stop_event):
    config=json.loads(Path(os.environ['PFV2_PRODUCER_CONFIG']).read_text())
    if config.get('video') or config.get('replay') or not config.get('capture_module') or not config.get('confirm_exclusive_owner'):
        raise ValueError('approved single-owner actual raw source required')
    state_path=Path(config['session_state'])
    config['_stop_event']=stop_event
    class Mailbox:
        def put_nowait(self,payload):
            if stop_event.is_set(): raise RuntimeError('consumer retired')
            offer(TargetObservation.from_packet(json.loads(payload)))
        def get_nowait(self): raise queue.Empty
        def cancel_join_thread(self): pass
    class Events:
        def send(self,event):
            if event.get('event')=='packet':
                if stop_event.is_set(): raise RuntimeError('consumer retired')
                offer(TargetObservation.from_packet(json.loads(event['payload'])))
            else:
                with (Path(config['output'])/'source-events.jsonl').open('a') as log:
                    log.write(json.dumps(event)+'\n')
        def poll(self,seconds): return not stop_event.is_set()
        def recv(self): return not stop_event.is_set()
        def close(self): pass
    try:
        with state_path.open('a+') as state:
            fcntl.flock(state,fcntl.LOCK_EX|fcntl.LOCK_NB)
            state.seek(0);text=state.read();prior=json.loads(text) if text else {}
            if config['epoch']<=prior.get(config['source'],-1): raise ValueError('persisted epoch replay')
            prior[config['source']]=config['epoch']
            state.seek(0);state.truncate();state.write(json.dumps(prior));state.flush();os.fsync(state.fileno())
            Path(config['output']).mkdir(parents=True,exist_ok=False)
            producer(config,Mailbox(),Events())  # one persistent model/selection lifecycle
    finally:
        stop_event.set()
        closed()  # W3 timer retires/clears its target without final packet
