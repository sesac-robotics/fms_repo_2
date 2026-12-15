import importlib.util
from pathlib import Path
import httpx
import pytest
path=Path(__file__).resolve().parents[2]/'FM'/'strawberry_results.py'
spec=importlib.util.spec_from_file_location('strawberry_results_client',path);mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)

def test_completed_results_paged_and_callback_failure_replays():
    rows=[{'object_uuid':str(i),'result':{'object_uuid':str(i)}} for i in range(3)]
    def response(req):
        if req.url.path.endswith('/sessions'):return httpx.Response(200,json={'sessions':[{'session':'run_abc','status':'COMPLETED'}]})
        offset=int(req.url.params['offset']);limit=int(req.url.params['limit']);return httpx.Response(200,json={'results':rows[offset:offset+limit]})
    http=httpx.Client(base_url='http://test',transport=httpx.MockTransport(response));client=mod.StrawberryResultsClient('http://test',client=http);seen=[]
    assert client.collect('run_abc',lambda uid,data:seen.append(uid),page_size=2)==3
    assert seen==['0','1','2']
    def fail(uid,data):raise RuntimeError('storage unavailable')
    with pytest.raises(RuntimeError):client.collect('run_abc',fail,page_size=2)
    seen.clear();assert client.collect('run_abc',lambda uid,data:seen.append(uid),page_size=2)==3 and seen[0]=='0'
