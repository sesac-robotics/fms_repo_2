import tempfile
import durable
from durable import Spool

def test_partial_pair():
    with tempfile.TemporaryDirectory() as d:
        s = Spool(d, min_free=0)
        a = {'session_id': 's', 'object_uuid': 'o', 'observation_id': 'v', 'inspection_type': 'ripeness', 'attempt': 0}
        b = {**a, 'inspection_type': 'disease'}
        orig = durable.atomic_write
        calls = [0]

        def fail(path, data):
            calls[0] += 1
            if calls[0] == 3:
                raise OSError('injected second image failure')
            return orig(path, data)
        durable.atomic_write = fail
        try:
            s.submit_pair([a, b], b'img')
            raise AssertionError()
        except OSError:
            pass
        finally:
            durable.atomic_write = orig
        assert s.db.execute('select count(*) from jobs').fetchone()[0] == 0
        s.close()
        s = Spool(d, min_free=0)
        s.submit_pair([a, b], b'img')
        assert s.db.execute('select count(*) from jobs').fetchone()[0] == 2
        s.close()
