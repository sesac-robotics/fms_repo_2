"""W1 persistent producer -> same-process ROS owner hook, task config only."""
import json
import os
import queue
from pathlib import Path
import threading


def run(offer, closed, stop_event):
    from assembly import producer
    from target_observation import TargetObservation
    config=json.loads(Path(os.environ['PFV2_PRODUCER_CONFIG']).read_text())
    if config.get('replay') or config.get('video'):
        raise ValueError('Actual simultaneous diagnostic requires live local source')
    # Reuses W1 producer; does not open another capture owner here.
    config['stream']=config.get('stream') or None
    class Mailbox:
        def put_nowait(self,payload):
            if stop_event.is_set():raise RuntimeError('consumer closed')
            offer(TargetObservation(payload))
        def get_nowait(self):raise queue.Empty
    class Events:
        def send(self,event):
            if event.get('event')=='packet':
                offer(TargetObservation(event['payload']))
        def poll(self,seconds):return not stop_event.is_set()
        def recv(self):return not stop_event.is_set()
    try:producer(config,Mailbox(),Events())
    finally:closed()
