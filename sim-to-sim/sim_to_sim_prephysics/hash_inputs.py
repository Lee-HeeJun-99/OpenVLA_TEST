import os,sys,json,hashlib,xml.etree.ElementTree as ET
from pathlib import Path
root=Path(os.environ['ROOT']); manifest=root/'before.sha256'
def sha(p):
 h=hashlib.sha256()
 with open(p,'rb') as f:
  for b in iter(lambda:f.read(1024*1024),b''): h.update(b)
 return h.hexdigest()
if sys.argv[1]=='model':
 model=Path(os.environ['MODEL']); entries={}
 for e in ET.parse(model).getroot().findall('./asset/*'):
  if 'file' not in e.attrib: continue
  p=Path(e.get('file')); p=p if p.is_absolute() else model.parent/p; assert p.is_file(),str(p); entries[str(p.resolve())]=sha(p)
 assert entries
 (root/'model_assets.sha256.json').write_text(json.dumps(entries,indent=2))
else:
 s=json.loads((root/'isaac_audit'/'isaac_source.json').read_text()); entries={**s['layers'],**s['assets']}; assert entries and s['layers']
 for p,h in entries.items(): assert Path(p).is_file() and sha(p)==h,('Isaac dependency changed',p)
 (root/'isaac_dependencies.sha256.json').write_text(json.dumps(entries,indent=2))
with manifest.open('a') as f:
 for p,h in sorted(entries.items()):
  assert '\n' not in p and '\r' not in p
  f.write(f'{h}  {p}\n')
