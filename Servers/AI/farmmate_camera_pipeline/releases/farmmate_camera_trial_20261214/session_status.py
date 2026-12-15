"""Report conservative session status; do not mark recovered sessions complete."""
import json,os,sys
from pathlib import Path
p=Path(sys.argv[1]);state=json.loads((p/'session_status.json').read_text());status=state.get('status')
if status=='RUNNING':
 pid=int(state['pid'])
 try:
  os.kill(pid,0); proc=Path('/proc')/str(pid)/'stat'; zombie=proc.exists() and proc.read_text().split(') ',1)[1].startswith('Z ');state['interpretation']='INTERRUPTED_OR_STALE' if zombie else 'RUNNING_OR_PID_REUSED'
 except ProcessLookupError:state['interpretation']='INTERRUPTED_OR_STALE'
 except PermissionError:state['interpretation']='RUNNING_OR_UNVERIFIED'
else:state['interpretation']=status
print(json.dumps(state,ensure_ascii=False,indent=2))
