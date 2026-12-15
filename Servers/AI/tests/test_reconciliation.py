import tempfile
from pathlib import Path
import numpy as np
import cv2
from durable import Spool
from dispatcher_v2 import Dispatcher

def test_reconciliation():
    with tempfile.TemporaryDirectory() as d:
        root = Path(d)
        p = root / 'selected' / 'o'
        p.mkdir(parents=True)
        image = p / 'v.png'
        cv2.imwrite(str(image), np.ones((30, 30, 3), dtype=np.uint8))
        row = {'object_id': 'o', 'track_id': 't', 'session_id': 's', 'source_id': 'video', 'selected_observations': [{'observation_id': 'v', 'quality': {'score': 1}, 'frame_id': 1}]}
        s = Spool(root / 'durable_spool')
        info = {'object_uuid': 'o', 'track_id': 't', 'session_id': 's', 'source_id': 'video', 'observation_id': 'v', 'inspection_type': 'disease', 'attempt': 0}
        try:
            s.submit(info, image.read_bytes(), failpoint='after_image')
        except RuntimeError:
            pass
        s.close()
        s = Spool(root / 'durable_spool')
        assert s.problems
        x = Dispatcher.__new__(Dispatcher)
        x.out = root
        x.spool = s
        x.peak_queue = 0
        x.spooled_bytes = 0
        x.timing = {}
        x.overload = []
        x.submit(row)
        assert s.db.execute('select count(*) from jobs').fetchone()[0] == 2
        s.close()
        s = Spool(root / 'durable_spool')
        assert not s.problems and s.db.execute('select count(*) from jobs').fetchone()[0] == 2
        s.close()
