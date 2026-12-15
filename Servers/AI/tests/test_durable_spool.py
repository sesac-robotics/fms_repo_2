import tempfile
from durable import Spool

def test_durable_spool():
    info = {'session_id': 's', 'object_uuid': 'o', 'observation_id': 'v', 'inspection_type': 'disease', 'attempt': 0}
    with tempfile.TemporaryDirectory() as d:
        s = Spool(d)
        k = s.submit(info, b'crop')
        assert s.submit(info, b'crop') == k
        try:
            s.submit(info, b'changed')
            assert False
        except ValueError:
            pass
        assert s.claim()['key'] == k
        s.close()
        s = Spool(d)
        assert s.claim()['key'] == k
        assert s.complete(k, 'UNKNOWN', {'reason': 'confidence'})
        assert not s.complete(k, 'COMPLETED', {})
        s.close()
    with tempfile.TemporaryDirectory() as d:
        s = Spool(d)
        try:
            s.submit(info, b'crop', failpoint='after_manifest')
            assert False
        except RuntimeError:
            pass
        s.close()
        s = Spool(d)
        assert s.claim()
        s.close()
    with tempfile.TemporaryDirectory() as d:
        s = Spool(d)
        try:
            s.submit(info, b'crop', failpoint='after_image')
            assert False
        except RuntimeError:
            pass
        s.close()
        s = Spool(d)
        assert s.problems and (not s.claim())
        s.close()
    with tempfile.TemporaryDirectory() as d:
        s = Spool(d, quota=1)
        try:
            s.submit(info, b'crop')
            assert False
        except OSError:
            pass
        s.close()
    with tempfile.TemporaryDirectory() as d:
        s = Spool(d)
        a = s.submit(info, b'crop')
        b = s.submit({**info, 'inspection_type': 'ripeness'}, b'crop')
        assert not s.finalize_object('o')
        assert s.claim()
        assert s.complete(a, 'COMPLETED', {})
        assert not s.finalize_object('o')
        assert s.claim()
        assert s.complete(b, 'UNKNOWN', {'reason': 'confidence'})
        assert s.finalize_object('o')
        assert s.finalize_object('o')
        assert s.db.execute('select count(*) from final_results').fetchone()[0] == 1
        s.close()
    with tempfile.TemporaryDirectory() as d:
        s = Spool(d)
        row = {'object_id': 'u', 'session_id': 's', 'track_id': 't', 'eligible_observations': 0}
        s.finalize_uninspectable(row)
        s.finalize_uninspectable(row)
        value = s.db.execute('select result from final_results').fetchall()
        assert len(value) == 1
        import json
        assert json.loads(value[0][0])['attributes']['disease']['reason'] == 'no_quality_eligible_crop'
        s.close()
