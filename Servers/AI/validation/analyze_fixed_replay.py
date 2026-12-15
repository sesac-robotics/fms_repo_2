import json,sqlite3,collections,hashlib,statistics
from pathlib import Path
root=Path('/tmp/farmmate_fixed_validation')
def load(p):
 frames=[json.loads(x) for x in (p/'fixed_frames.jsonl').open()];objects=[json.loads(x) for x in (p/'objects.jsonl').open()];db=sqlite3.connect(p/'durable_spool/spool.sqlite'); results={k:json.loads(v) for k,v in db.execute('select object_uuid,result from final_results')};jobs=dict(db.execute('select state,count(*) from jobs group by state'));db.close();return frames,objects,results,jobs
def attr(q):
 out={}
 for k,v in q.get('attributes',{}).items():
  a=v.get('result',{}).get('attributes',{});out[k]=(v.get('state'),a.get('ripeness',{}).get('label') if k=='ripeness' else a.get('class_name'),a.get('uncertain'))
 return out
def imgs(p,o):
 out=[]
 for x in o.get('selected_observations',[]):
  file=p/'selected'/o['object_id']/(x['observation_id']+'.png');out.append((x['frame_id'],hashlib.sha256(file.read_bytes()).hexdigest() if file.exists() else None))
 return out
for n in ['short','one','two']:
 p=root/(n+'_original');q=root/(n+'_integrated');a,ao,ar,aj=load(p);b,bo,br,bj=load(q)
 print('\n',n,'frames',len(a),len(b),'jobs',aj,bj,'objects',len(ao),len(bo))
 for field in ['frame_id','timestamp','detections','tracks']:
  dif=[(x['frame_id'],x[field],y[field]) for x,y in zip(a,b) if x[field]!=y[field]];print(field,'differences',len(dif),'first',str(dif[:1])[:350])
 k=lambda x:(x['track_id'],x['first_frame'],x['last_frame'],x['end_reason'])
 by=collections.defaultdict(list)
 for o in bo:by[k(o)].append(o)
 matched=[];unmatched=[]
 for o in ao:
  matches=by.get(k(o),[])
  if matches:matched.append((o,matches.pop(0)))
  else:unmatched.append(k(o))
 print('matched',len(matched),'unmatched',len(unmatched),'other',sum(len(z) for z in by.values()),'first unmatched',unmatched[:3])
 cropdiff=[];resultdiff=[]
 for x,y in matched:
  if imgs(p,x)!=imgs(q,y):cropdiff.append((k(x),imgs(p,x),imgs(q,y)))
  if attr(ar.get(x['object_id'],{}))!=attr(br.get(y['object_id'],{})):resultdiff.append((k(x),attr(ar.get(x['object_id'],{})),attr(br.get(y['object_id'],{}))))
 print('crop diff',len(cropdiff),'first',str(cropdiff[:1])[:600]);print('result diff',len(resultdiff),'first',str(resultdiff[:1])[:600])
 for folder,frames in [(p,a),(q,b)]:
  times=[z['process_ms'] for z in frames];gpu=folder/'gpu.csv';vals=[float(line.strip().split(',')[-1]) for line in gpu.open() if len(line.strip().split(','))==3] if gpu.exists() else []
  print(folder.name,'mean_ms',round(statistics.mean(times),2),'gpu_peak',max(vals) if vals else None,'total',round(json.loads((folder/'fixed_summary.json').read_text())['elapsed'],2))
