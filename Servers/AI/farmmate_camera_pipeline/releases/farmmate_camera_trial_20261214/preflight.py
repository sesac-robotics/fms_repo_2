import pathlib,hashlib,json,sys
root=pathlib.Path.cwd();manifest=json.loads((root/'releases/farmmate_rc1_20261214/dependency_hashes.json').read_text());bad=[]
for rel,digest in manifest.items():
 p=root/rel
 if not p.is_file():bad.append(rel+': missing');continue
 h=hashlib.sha256()
 with p.open('rb') as f:
  for chunk in iter(lambda:f.read(1024*1024),b''):h.update(chunk)
 if h.hexdigest()!=digest:bad.append(rel+': SHA256 mismatch')
if bad:
 print('RC1 dependency verification failed:',*bad,sep='\n',file=sys.stderr);sys.exit(1)
print('RC1 dependency SHA256 verified:',len(manifest),'files',flush=True)
