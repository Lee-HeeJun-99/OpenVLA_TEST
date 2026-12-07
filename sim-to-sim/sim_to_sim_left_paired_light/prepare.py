import os,sys,json,tarfile
from pathlib import Path
out=Path(os.environ['OUT'])
poses=('red_pregrasp','yellow_pregrasp','blue_pregrasp')
with tarfile.open(sys.argv[1],'r:gz') as t:
 def read(n): return t.extractfile('./'+n).read()
 def copy(n):
  p=out/n; p.parent.mkdir(parents=True,exist_ok=True); p.write_bytes(read(n))
 assert read('exit_code.txt').strip()==b'0'
 rows=json.loads(read('comparison.json'))['rows']; assert len(rows)==9 and all(r['baseline_exact'] for r in rows)
 for n in ('comparison.json','fresh_capture.json','reference/manifest.json','reference/thresholds.json'): copy(n)
 for pose in poses:
  for f in ('mj_hdr.npz','mj_rgb.png','HdrColor.npz','LdrColor.npz'): copy('fresh/'+pose+'/'+f)
  for f in ('state.xml','left_Camera_mj.png'): copy('reference/fresh/'+pose+'/'+f)

rows=json.loads((out/'fresh_capture.json').read_text()); rows=[x for x in rows if x['task']+'_'+x['phase'] in poses]; assert len(rows)==3
(out/'requested.json').write_text(json.dumps([dict(task=x['task'],phase=x['phase'],state=x['state'],archived_stable=x['archived_stable']) for x in rows],indent=2))
(out/'archived_fresh_capture.json').write_text(json.dumps(rows,indent=2))
(out/'fresh_capture.json').unlink()
# Move previous data away from the new Isaac output directory.
(out/'archived_fresh').mkdir()
for pose in poses: (out/'fresh'/pose).rename(out/'archived_fresh'/pose)
