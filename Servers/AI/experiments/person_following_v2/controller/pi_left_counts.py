import pathlib,json,hashlib
r=pathlib.Path('/home/pinky/pf-v2-controller-1207/marker-left-v2');o=r/'raw-trial-1796578222194244903'
ack=json.loads((o/'marker-roi-left.json').read_text());rows=[json.loads(x) for x in (o/'marker-projections.jsonl').read_text().splitlines()];l,t,rr,b=ack['roi']
counts=[sum(l<=p['pixel'][0]<=rr and t<=p['pixel'][1]<=b for p in x['projected_points']) for x in rows]
wire=[json.loads(x) for x in (o/'producer-observations.jsonl').read_text().splitlines()]
print(json.dumps(dict(rows=len(rows),roi_ray_min=min(counts),roi_ray_max=max(counts),roi_rows_with_rays=sum(v>0 for v in counts),invalid=sum(x['status']=='invalid' for x in wire),range_null=all(x['range_m'] is None for x in wire),first_last_frame=[rows[0]['frame_id'],rows[-1]['frame_id']],first_last_ingress=[rows[0]['capture_received_monotonic_ns'],rows[-1]['capture_received_monotonic_ns']]),indent=2))
