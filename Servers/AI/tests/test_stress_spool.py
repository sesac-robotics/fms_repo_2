import tempfile
from pathlib import Path
from durable import Spool

def test_stress_spool():
    with tempfile.TemporaryDirectory() as d:
        s = Spool(d, quota=64000, min_free=0)
        for n in range(100):
            a = {'session_id': 's', 'object_uuid': str(n), 'observation_id': 'v', 'inspection_type': 'ripeness', 'attempt': 0}
            b = {**a, 'inspection_type': 'disease'}
            s.submit_pair([a, b], b'x' * 1000)
            for _ in range(2):
                j = s.claim()
                assert j
                s.complete(j['key'], 'COMPLETED', {})
            assert s.finalize_object(str(n))
            assert not list((Path(d) / 'items').glob('*'))
        assert s.db.execute('select count(*) from final_results').fetchone()[0] == 100
        s.close()
        s = Spool(d, quota=64000, min_free=0)
        assert not s.problems
        s.close()
