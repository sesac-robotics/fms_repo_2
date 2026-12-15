import os
from pathlib import Path
import subprocess
import sys

from durable import Spool


def test_spool_cleanup_crash(tmp_path):
    program = """
import os
import sys

from durable import Spool

spool = Spool(sys.argv[1], min_free=0)
ripeness = dict(session_id="s", object_uuid="o", observation_id="v",
                inspection_type="ripeness", attempt=0)
disease = {**ripeness, "inspection_type": "disease"}
spool.submit_pair([ripeness, disease], b"img")
for _ in range(2):
    job = spool.claim()
    spool.complete(job["key"], "COMPLETED", {})
spool.cleanup = lambda: os._exit(91)
spool.finalize_object("o")
"""
    code_dir = Path(__file__).resolve().parents[1] / 'app' / 'strawberry'
    child = subprocess.run(
        [sys.executable, '-c', program, str(tmp_path)],
        env={**os.environ, 'PYTHONPATH': str(code_dir)},
        timeout=5,
    )
    assert child.returncode == 91

    spool = Spool(tmp_path, min_free=0)
    try:
        assert spool.db.execute('select count(*) from final_results').fetchone()[0] == 1
        assert not list((tmp_path / 'items').glob('*'))
        assert not spool.problems
    finally:
        spool.close()
