import os
from pathlib import Path
import signal
import subprocess
import sys

from durable import Spool


def test_spool_crash(tmp_path):
    program = """
import os
import signal
import sys

from durable import Spool

spool = Spool(sys.argv[1], min_free=0)
spool.submit(dict(session_id="s", object_uuid="o", observation_id="v",
                  inspection_type="disease", attempt=0), b"crop")
assert spool.claim()
os.kill(os.getpid(), signal.SIGKILL)
"""
    code_dir = Path(__file__).resolve().parents[1] / 'app' / 'strawberry'
    child = subprocess.run(
        [sys.executable, '-c', program, str(tmp_path)],
        env={**os.environ, 'PYTHONPATH': str(code_dir)},
        timeout=5,
    )
    assert child.returncode == -signal.SIGKILL

    spool = Spool(tmp_path, min_free=0)
    try:
        row = spool.claim()
        assert row and row['object_uuid'] == 'o'
        assert spool.complete(row['key'], 'COMPLETED', {'ok': True})
    finally:
        spool.close()
