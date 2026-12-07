import sys,tarfile,json
from pathlib import Path
archive,root=sys.argv[1:]; root=Path(root)
with tarfile.open(archive) as t:
 def save(n):
  n=n.removeprefix('./'); m=t.getmember('./'+n); assert m.isfile() and not Path(n).is_absolute() and '..' not in Path(n).parts
  p=root/n; p.parent.mkdir(parents=True,exist_ok=True); p.write_bytes(t.extractfile(m).read())
 for n in ('exit_code.txt','fresh_capture.json','previous_prephysics_summary.json'): save(n)
 for e in json.loads((root/'fresh_capture.json').read_text()):
  n=e['task']+'_'+e['phase']; save(e['views']['left_Camera']['image']); save('fresh/'+n+'/state.xml'); save('fresh/'+n+'/left_Camera_mj.png')
