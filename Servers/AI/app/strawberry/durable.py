"""Separate experimental durable inspection spool, no external dependencies."""
import json,os,sqlite3,threading,time,hashlib,shutil
from pathlib import Path

ATOMIC_TIMINGS={}
def atomic_write(path,data):
 path=Path(path);path.parent.mkdir(parents=True,exist_ok=True);tmp=path.with_suffix(path.suffix+'.tmp')
 with open(tmp,'wb') as f:
  f.write(data);f.flush();start=time.monotonic();os.fsync(f.fileno());ATOMIC_TIMINGS.setdefault('file_fsync_ms',[]).append((time.monotonic()-start)*1000)
 os.replace(tmp,path)
 fd=os.open(path.parent,os.O_RDONLY|os.O_DIRECTORY)
 try:
  start=time.monotonic();os.fsync(fd);ATOMIC_TIMINGS.setdefault('directory_fsync_ms',[]).append((time.monotonic()-start)*1000)
 finally:os.close(fd)

class Spool:
 def __init__(self,path,quota=512*1024*1024,min_free=64*1024*1024):
  self.min_free=min_free;self.timings={}
  self.root=Path(path);self.root.mkdir(parents=True,exist_ok=True);self.quota=quota;self.lock=threading.RLock();self.db=sqlite3.connect(self.root/'spool.sqlite',check_same_thread=False);self.db.execute('pragma journal_mode=WAL');self.db.execute('pragma synchronous=FULL');self.db.execute('create table if not exists jobs (key text primary key, info text not null, state text not null, result text, technical_retries integer not null default 0, created real not null, updated real not null)');self.db.execute('create table if not exists final_results (object_uuid text primary key, result text not null, finalized real not null)');self.db.commit();self.recover()
 def submit(self,info,image,failpoint=None):
  required=('session_id','object_uuid','observation_id','inspection_type','attempt')
  if not all(k in info for k in required):raise ValueError('missing identity fields')
  key=hashlib.sha256(json.dumps([info[x] for x in required],ensure_ascii=False,separators=(',',':')).encode()).hexdigest();image=bytes(image); digest=hashlib.sha256(image).hexdigest();stem=self.root/'items'/key;png=stem.with_suffix('.png');manifest=stem.with_suffix('.json')
  with self.lock:
   existing=self.db.execute('select info from jobs where key=?',(key,)).fetchone()
   if existing:
    if json.loads(existing[0])['sha256']!=digest:raise ValueError('same job key with different image')
    return key
   used=sum(p.stat().st_size for p in (self.root/'items').glob('*') if p.is_file()) if (self.root/'items').exists() else 0
   manifest_data=json.dumps({**info,'key':key,'image':str(png),'sha256':digest},ensure_ascii=False).encode()
   self.cleanup()
   used=sum(p.stat().st_size for p in (self.root/'items').glob('*') if p.is_file()) if (self.root/'items').exists() else 0
   if used+len(image)+len(manifest_data)>self.quota or shutil.disk_usage(self.root).free < self.min_free+len(image)+len(manifest_data):raise OSError('spool capacity or free space exceeded')
   item={**info,'key':key,'image':str(png),'sha256':digest}
   atomic_write(png,image)
   if failpoint=='after_image':raise RuntimeError('injected after image')
   atomic_write(manifest,json.dumps(item,ensure_ascii=False).encode())
   if failpoint=='after_manifest':raise RuntimeError('injected after manifest')
   self._register(item)
   return key
 def submit_pair(self,infos,image):
  started=time.monotonic();image=bytes(image);required=('session_id','object_uuid','observation_id','inspection_type','attempt');items=[]
  for info in infos:
   key=hashlib.sha256(json.dumps([info[x] for x in required],ensure_ascii=False,separators=(',',':')).encode()).hexdigest();png=self.root/'items'/(key+'.png');item={**info,'key':key,'image':str(png),'sha256':hashlib.sha256(image).hexdigest()};items.append(item)
  with self.lock:
   self.cleanup();new=[i for i in items if not self.db.execute('select 1 from jobs where key=?',(i['key'],)).fetchone()]
   size=sum(p.stat().st_size for p in (self.root/'items').glob('*') if p.is_file());needed=sum(len(image)+len(json.dumps(i,ensure_ascii=False).encode()) for i in new)
   if size+needed>self.quota or shutil.disk_usage(self.root).free<self.min_free+needed:raise OSError('spool capacity or free space exceeded')
   for i in new:
    t=time.monotonic();atomic_write(i['image'],image);self.timings.setdefault('spool_png_ms',[]).append((time.monotonic()-t)*1000)
    t=time.monotonic();atomic_write(self.root/'items'/(i['key']+'.json'),json.dumps(i,ensure_ascii=False).encode());self.timings.setdefault('manifest_ms',[]).append((time.monotonic()-t)*1000)
   try:
    self.db.execute('BEGIN IMMEDIATE');now=time.time()
    for i in new:self.db.execute('insert or ignore into jobs(key,info,state,created,updated) values(?,?,?,?,?)',(i['key'],json.dumps(i,ensure_ascii=False),'QUEUED',now,now))
    t=time.monotonic();self.db.commit();self.timings.setdefault('commit_ms',[]).append((time.monotonic()-t)*1000)
   except BaseException:self.db.rollback();raise
  self.timings.setdefault('pair_registration_ms',[]).append((time.monotonic()-started)*1000)
  return [i['key'] for i in items]
 def _register(self,item):
  now=time.time();self.db.execute('insert or ignore into jobs(key,info,state,created,updated) values(?,?,?,?,?)',(item['key'],json.dumps(item,ensure_ascii=False),'QUEUED',now,now));self.db.commit()
 def recover(self):
  with self.lock:
   self.db.execute("update jobs set state='QUEUED',updated=? where state='RUNNING'",(time.time(),));self.db.commit();self.problems=[]; items=self.root/'items';items.mkdir(exist_ok=True)
   for manifest in items.glob('*.json'):
    try:
     item=json.loads(manifest.read_text());p=Path(item['image']);assert p.is_file() and hashlib.sha256(p.read_bytes()).hexdigest()==item['sha256'];self._register(item)
    except Exception as e:self.problems.append((str(manifest),repr(e)))
   for img in items.glob('*.png'):
    if not img.with_suffix('.json').exists():self.problems.append((str(img),'orphan_crop_requires_source_metadata'))
   for key,info in self.db.execute("select key,info from jobs where state in ('QUEUED','RUNNING')").fetchall():
    item=json.loads(info);p=Path(item['image'])
    if not p.is_file() or hashlib.sha256(p.read_bytes()).hexdigest()!=item['sha256']:
     self.db.execute("update jobs set state='FAILED',result=?,updated=? where key=?",(json.dumps({'error':'missing_or_corrupt_crop'}),time.time(),key));self.problems.append((key,'missing_or_corrupt_crop'))
   self.db.commit();self.cleanup()
 def cleanup(self):
  start=time.monotonic();removed=0
  with self.lock:
   rows=self.db.execute("select key,info from jobs where state in ('COMPLETED','UNKNOWN','FAILED')").fetchall()
   for key,info in rows:
    uid=json.loads(info)['object_uuid']
    if not self.db.execute("select 1 from final_results where object_uuid=?",(uid,)).fetchone():continue
    for ext in ('.json','.png'):
     p=self.root/'items'/(key+ext)
     if p.exists():p.unlink();removed+=1
  self.timings.setdefault('cleanup_ms',[]).append((time.monotonic()-start)*1000);return removed
 def claim(self):
  with self.lock:
   row=self.db.execute("select key,info from jobs where state='QUEUED' order by created limit 1").fetchone()
   if not row:return None
   self.db.execute("update jobs set state='RUNNING',updated=? where key=? and state='QUEUED'",(time.time(),row[0]));self.db.commit();return json.loads(row[1])
 def complete(self,key,state,result):
  if state not in ('COMPLETED','UNKNOWN','FAILED'):raise ValueError(state)
  with self.lock:
   cur=self.db.execute("update jobs set state=?,result=?,updated=? where key=? and state='RUNNING'",(state,json.dumps(result,ensure_ascii=False),time.time(),key));self.db.commit();return cur.rowcount==1
 def finalize_uninspectable(self,row):
  uid=row['object_id'];reason='no_quality_eligible_crop' if not row.get('eligible_observations') else 'no_retained_crop';attrs={k:{'state':'UNKNOWN','reason':reason,'inspection_executed':False} for k in ('ripeness','disease')};result=dict(object_uuid=uid,session_id=row['session_id'],track_id=row.get('track_id'),observation_id=None,capture_monotonic=None,attributes=attrs,status='FINALIZED',pose_valid=False,robot_pose=None,coordinate_frame=None)
  with self.lock:
   self.db.execute('insert or ignore into final_results(object_uuid,result,finalized) values(?,?,?)',(uid,json.dumps(result,ensure_ascii=False),time.time()));self.db.commit()
 def finalize_object(self,uid):
  with self.lock:
   rows=self.db.execute('select info,state,result from jobs').fetchall(); matching=[(json.loads(info),state,json.loads(result) if result else None) for info,state,result in rows if json.loads(info)['object_uuid']==uid]
   if {x[0]['inspection_type'] for x in matching} != {'ripeness','disease'} or any(x[1] not in ('COMPLETED','UNKNOWN','FAILED') for x in matching):return False
   matching.sort(key=lambda x:x[0]['attempt']);attrs={x[0]['inspection_type']:{'state':x[1],'result':x[2]} for x in matching}; item=matching[0][0];meta=item.get('frame_metadata',{});result=dict(object_uuid=uid,session_id=item['session_id'],track_id=item.get('track_id'),observation_id=item['observation_id'],capture_monotonic=item.get('capture_monotonic'),robot_id=meta.get('robot_id',item.get('robot_id')),attributes=attrs,status='FINALIZED',pose_valid=meta.get('pose_valid',item.get('pose_valid',False)),robot_pose={k:meta.get(k) for k in ('x','y','yaw','speed')} if meta.get('pose_valid') else None,coordinate_frame=meta.get('coordinate_frame',item.get('coordinate_frame')),frame_id=meta.get('frame_id',item.get('frame')),capture_timestamp=meta.get('capture_timestamp',item.get('capture_timestamp')),pose_timestamp=meta.get('pose_timestamp'),camera_side=meta.get('camera_side'),frame_metadata=meta)
   self.db.execute('insert or ignore into final_results(object_uuid,result,finalized) values(?,?,?)',(uid,json.dumps(result,ensure_ascii=False),time.time()));self.db.commit();self.cleanup();return True
 def close(self):self.db.close()
