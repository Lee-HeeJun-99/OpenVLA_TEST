import json,sys
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw
root=Path(sys.argv[1]); modes=['baseline_a','same_early','separate_early','cycle','baseline_b']; rows={}; errors=[]
for mode in modes:
 p=root/mode
 try:
  rows[mode]=json.loads((p/'frames.json').read_text()); assert len(rows[mode])==9
  assert (p/'exit_code.txt').read_text().strip()=='0'
  assert not (p/'cleanup_error.txt').exists()
  for r in rows[mode]:
   required=mode in ('same_early','separate_early') or mode=='cycle' and r['phase']==1
   if required: assert 'hdr' in r, (mode,r['tag'],r.get('hdr_error'))
 except Exception as e: errors.append(f'{mode}: {e!r}')
summary={'errors':errors,'phases':{},'comparisons':{},'thresholds':{'luma_relative':.05,'camera_translation_m':.002,'camera_rotation_deg':.1,'joint_rad':.005,'object_translation_m':.002}}
for m,rr in rows.items():
 summary['phases'][m]={str(i):float(np.mean([r['luma'] for r in rr if r['phase']==i])) for i in range(3) if any(r['phase']==i for r in rr)}
# Compare like update windows and post-state; reject mismatched states rather than interpreting as photometry.
for m,rr in rows.items():
 if m=='baseline_a' or 'baseline_a' not in rows: continue
 for r in rr:
  candidates=[b for b in rows['baseline_a'] if b['phase']==r['phase'] and b['update']==r['update']]
  if len(candidates)!=1: continue
  b=candidates[0]; s=r['post']; t=b['post']; a=np.array(s['camera_matrix']); c=np.array(t['camera_matrix']); rot=a[:3,:3]@c[:3,:3].T
  trans=float(np.linalg.norm(a[:3,3]-c[:3,3])); angle=float(np.degrees(np.arccos(np.clip((np.trace(rot)-1)/2,-1,1))))
  joint=float(np.max(np.abs(np.array(s['qpos'])-np.array(t['qpos'])))); obj=max(float(np.linalg.norm(np.array(s['objects'][k][0])-np.array(t['objects'][k][0]))) for k in s['objects'])
  x=np.asarray(Image.open(root/m/(r['tag']+'.png')),dtype=float); y=np.asarray(Image.open(root/'baseline_a'/(b['tag']+'.png')),dtype=float)
  summary['comparisons'][m+'/'+r['tag']]={'camera_translation_m':trans,'camera_rotation_deg':angle,'joint_max_abs':joint,'object_translation_m':obj,'state_gate':trans<=.002 and angle<=.1 and joint<=.005 and obj<=.002,'relative_luma':(r['luma']-b['luma'])/max(b['luma'],1e-9),'rgb_mae_255':float(np.abs(x-y).mean()),'settings_equal':r['settings']==b['settings']}
canvas=Image.new('RGB',(5*320,3*205),'white'); draw=ImageDraw.Draw(canvas)
for j,m in enumerate(modes):
 for i in range(3):
  p=root/m/f'p{i}_f0.png'; x=j*320; y=i*205
  draw.text((x+4,y+2),f'{m} / phase {i}',fill='black')
  if p.exists(): canvas.paste(Image.open(p).resize((320,180)),(x,y+22))
canvas.save(root/'comparison.png')
summary['capture_complete']=not errors; summary['approved_for_production']=False
(root/'summary.json').write_text(json.dumps(summary,indent=2)); print(json.dumps(summary,indent=2)); sys.exit(2 if errors else 0)
