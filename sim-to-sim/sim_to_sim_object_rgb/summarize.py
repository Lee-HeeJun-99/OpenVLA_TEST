import json,sys,statistics as st
from pathlib import Path
p=Path(sys.argv[1]); result={}
for f in p.glob('*/replay.json'):
 r=json.loads(f.read_text()); result[f.parent.name]={}
 for split,phases in [('calibration',('pregrasp','approach','close')),('lift_check',('lift',))]:
  cams=[c for s in r['samples'] if s['phase'] in phases and s['capture_quality']['stable_window_pass'] for c in s['cameras'].values()]; d={'pairs':len(cams),'mae':st.mean(c['rgb']['mae'] for c in cams) if cams else None,'classes':{}}
  for n in ('table_top','robot','gripper','red','floor'):
   vals=[c['mask_audit']['classes'][n] for c in cams]; vals=[v for v in vals if v['rgb_mae_overlap'] is not None]; d['classes'][n]={'iou':st.mean(v['iou'] for v in vals),'mae':st.mean(v['rgb_mae_overlap'] for v in vals)} if vals else None
  result[f.parent.name][split]=d
(p/'summary.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
