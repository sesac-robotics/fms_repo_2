import tempfile
from pathlib import Path
from durable import Spool

def test_spool_lifecycle():
    base = {'session_id': 's', 'object_uuid': 'o', 'observation_id': 'v', 'attempt': 0, 'track_id': 't', 'source_id': 'video', 'frame': 1, 'backups': []}
    a = {**base, 'inspection_type': 'ripeness'}
    b = {**base, 'inspection_type': 'disease'}
    with tempfile.TemporaryDirectory() as d:
        s = Spool(d, min_free=0)
        keys = s.submit_pair([a, b], b'crop')
        assert len(keys) == 2
        for _ in range(2):
            j = s.claim()
            assert j
            s.complete(j['key'], 'COMPLETED', {'attributes': {}})
        assert len(list((Path(d) / 'items').glob('*.png'))) == 2
        assert s.finalize_object('o')
        assert not list((Path(d) / 'items').glob('*'))
        s.close()
        s = Spool(d, min_free=0)
        assert not s.problems
        assert s.db.execute('select count(*) from jobs').fetchone()[0] == 2
        assert s.submit_pair([a, b], b'crop') == keys
        assert not s.claim()
        s.close()
    with tempfile.TemporaryDirectory() as d:
        s = Spool(d, quota=1, min_free=0)
        try:
            s.submit_pair([a, b], b'crop')
            raise AssertionError('quota accepted')
        except OSError:
            pass
        assert s.db.execute('select count(*) from jobs').fetchone()[0] == 0
        s.close()
    with tempfile.TemporaryDirectory() as d:
        s = Spool(d, min_free=0)
        s.submit_pair([a, b], b'crop')
        j = s.claim()
        s.close()
        s = Spool(d, min_free=0)
        assert s.claim()['key'] == j['key']
        s.close()
