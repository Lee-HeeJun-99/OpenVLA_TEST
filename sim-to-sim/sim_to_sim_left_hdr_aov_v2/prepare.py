import os,sys,json,tarfile
from pathlib import Path
out=Path(os.environ['OUT'])
with tarfile.open(sys.argv[1],'r:gz') as t:
 def read(n): return t.extractfile('./'+n).read()
 def copy(n):
  p=out/n; p.parent.mkdir(parents=True,exist_ok=True); p.write_bytes(read(n))
 for n in ('fresh_capture.json','reference/manifest.json','reference/thresholds.json','aov_attach.json','transform_sync.json','object_bridge.json'): copy(n)
 rows=json.loads(read('fresh_capture.json')); prev=json.loads(read('reference/manifest.json')); assert len(rows)==len(prev)==9
 allowed={'red_pregrasp','red_approach','red_close','red_lift','yellow_pregrasp','yellow_approach','yellow_lift','blue_pregrasp','blue_approach'}
 assert {r['task']+'_'+r['phase'] for r in rows}==allowed
 for r in rows:
  name=r['task']+'_'+r['phase']; assert r['physics_ticks']==0 and set(r['views'])=={'left_Camera'}
  for f in ('left_Camera.png','LdrColor.npz','HdrColor.npz','aov_metrics.json'): copy('fresh/'+name+'/'+f)
  for f in ('left_Camera.png','left_Camera_mj.png','state.xml'): copy('reference/fresh/'+name+'/'+f)
