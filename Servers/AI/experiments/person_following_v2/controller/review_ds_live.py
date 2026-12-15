import json,sys
from pathlib import Path
p=Path(sys.argv[1]); sdk=[json.loads(x) for x in (p/'sdk.jsonl').read_text().splitlines()]
v=sorted((x['publish_monotonic_ns']-x['host_receive_monotonic_ns'])/1e6 for x in sdk)
for q in (.5,.95,.99):
 r=(len(v)-1)*q;i=int(r);print(q,v[i]+(v[min(i+1,len(v)-1)]-v[i])*(r-i))
good=bad=0
for line in (p/'native.jsonl').read_text().splitlines():
 try: json.loads(line);good+=1
 except ValueError:bad+=1
print('native_valid',good,'native_bad',bad)
