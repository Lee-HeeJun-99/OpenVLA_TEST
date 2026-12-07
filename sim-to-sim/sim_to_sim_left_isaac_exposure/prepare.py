import os,sys,json,tarfile
from pathlib import Path
out=Path(os.environ['OUT']); ref=Path(os.environ['REF']); poses={'red_pregrasp','yellow_pregrasp','blue_pregrasp'}
ref.mkdir(parents=True,exist_ok=True)
with tarfile.open(sys.argv[1],'r:gz') as t:
 def read(n): return t.extractfile('./'+n).read()
 def copy(n):
  p=ref/n;p.parent.mkdir(parents=True,exist_ok=True);p.write_bytes(read(n))
 assert read('exit_code.txt').strip()==b'0'
 sweep=json.loads(read('response.json')); assert len(sweep['rows'])==9 and all(r['rgb_exact_baseline'] and r['hdr_exact_baseline'] for r in sweep['rows'] if r['shutter_seconds']==.02)
 fresh=json.loads(read('fresh_capture.json')); rows=[x for x in fresh if x['task']+'_'+x['phase'] in poses];assert len(rows)==3 and all(x['physics_ticks']==0 and set(x['views'])=={'left_Camera'} for x in rows)
 (out/'requested.json').write_text(json.dumps([dict(task=x['task'],phase=x['phase'],state=x['state'],archived_stable=x['archived_stable']) for x in rows],indent=2))
 (ref/'manifest.json').write_text(json.dumps(rows,indent=2))
 copy('response.json')
 for pose in sorted(poses):
  for f in ('HdrColor.npz','LdrColor.npz'):copy('fresh/'+pose+'/'+f)
