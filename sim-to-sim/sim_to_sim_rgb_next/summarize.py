import json,sys,statistics as st
from pathlib import Path
p=Path(sys.argv[1]); result={}
for target in ('yellow','blue'):
 d={}; result[target]=d
 for variant in ('combined','cube_a','cube_b'):
  f=p/target/variant/'replay.json'
  if not f.exists(): continue
  r=json.loads(f.read_text()); cams=[c for s in r['samples'] if s['phase']!='settle' and s['capture_quality']['stable_window_pass'] for c in s['cameras'].values()]
  z={'pairs':len(cams),'complete':r['complete'],'mae':st.mean(c['rgb']['mae'] for c in cams) if cams else None,'classes':{}}
  for n in ('table_top','robot','gripper','red','yellow','blue','floor'):
   vals=[c['mask_audit']['classes'][n] for c in cams]; vals=[v for v in vals if v['rgb_mae_overlap'] is not None]; z['classes'][n]={'pairs':len(vals),'iou':st.mean(v['iou'] for v in vals),'mae':st.mean(v['rgb_mae_overlap'] for v in vals)} if vals else None
  d[variant]=z
(p/'summary.json').write_text(json.dumps(result,indent=2)); print(json.dumps(result,indent=2))
