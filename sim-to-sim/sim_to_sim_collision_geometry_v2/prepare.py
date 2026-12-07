import sys,tarfile,hashlib,shutil,json,xml.etree.ElementTree as ET
from pathlib import Path
out=Path(sys.argv[1]); arc=Path(sys.argv[2]); h=hashlib.sha256()
with arc.open('rb') as f:
 for b in iter(lambda:f.read(4*1024*1024),b''):h.update(b)
assert h.hexdigest()=='dbabf6fef578d7957850a5edb2ebbe0d79fd20163041aaedc895a4cb67279a9e', 'input contract archive mismatch'
with tarfile.open(arc) as t:
 for n,d in [('reference/fresh/red_pregrasp/state.xml','state.xml'),('contract_summary.json','previous_contract_summary.json')]:
  m=t.getmember('./'+n);assert m.isfile()
  with t.extractfile(m) as f,(out/d).open('wb') as g:shutil.copyfileobj(f,g)
r=ET.parse(out/'state.xml'); files=sorted({e.get('file') for e in r.iter() if e.get('file') and Path(e.get('file')).is_absolute()}); files=[Path(x) for x in files]; assert all(x.is_file() for x in files), [str(x) for x in files if not x.is_file()]
with (out/'assets.sha256').open('w') as f:
 for p in files:
  f.write(f'{hashlib.sha256(p.read_bytes()).hexdigest()}  {p}\n')
print('Archived model and asset hashes prepared:',len(files))
