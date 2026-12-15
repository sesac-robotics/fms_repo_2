import tempfile
import threading
import time
from pathlib import Path
from dispatcher_v2 import Dispatcher
from durable import Spool

def test_worker_timeout():
    with tempfile.TemporaryDirectory() as d:
        x = Dispatcher.__new__(Dispatcher)
        x.finish_timeout = 0.05
        x.done = False
        x.stop = False
        x.spool = Spool(Path(d), min_free=0)
        x.fatal = None
        x.overload = []
        x.timing = {}
        x.spool.submit({'session_id': 's', 'object_uuid': 'o', 'observation_id': 'v', 'inspection_type': 'disease', 'attempt': 0}, b'x')
        event = threading.Event()
        x.thread = threading.Thread(target=lambda: event.wait(1), daemon=True)
        x.thread.start()
        t = time.monotonic()
        r = x.finish()
        assert r['incomplete'] and r['pending'] == 1 and (time.monotonic() - t < 0.3)
        event.set()
        x.thread.join()
        x.spool.close()
