"""Retry locally recorded outbox to a mock filesystem receiver only."""
import sys,json,sqlite3,shutil
from pathlib import Path
p=Path(sys.argv[1]);recv=p/'mock_receiver';recv.mkdir(exist_ok=True);db=sqlite3.connect(p/'durable_spool/spool.sqlite')
rows=db.execute("select object_uuid,payload from outbox where state='PENDING'").fetchall()
for uid,payload in rows:
 try:
  r=json.loads(payload);(recv/(uid+'.json')).write_text(payload)
  if r.get('observation_id'):
   crop=p/'selected'/uid/(r['observation_id']+'.png')
   if not crop.is_file():raise FileNotFoundError(crop)
   shutil.copy2(crop,recv/(uid+'.png'))
  db.execute("update outbox set state='DELIVERED',error=null where object_uuid=? and state='PENDING'",(uid,));db.commit()
 except Exception as e:db.execute('update outbox set error=? where object_uuid=?',(repr(e),uid));db.commit()
print('outbox',db.execute('select state,count(*) from outbox group by state').fetchall());db.close()
