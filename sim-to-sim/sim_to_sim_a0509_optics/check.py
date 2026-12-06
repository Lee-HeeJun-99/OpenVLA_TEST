import os,json
from pathlib import Path
import numpy as np
out=Path(os.environ['OUT']); result={'standard':{},'pair':{},'live':{},'physical_unit_equivalence':False,'approved_for_production':False}
for kind in ('key_ref','dome_ref'):
 vals=[]; convergence=[]
 for rep in 'ab':
  d=out/f'standard_{kind}_{rep}'; p=d/f'{kind}_convergence.json'
  if not p.exists() or (d/'exit_code.txt').read_text().strip()!='0': continue
  t=json.loads(p.read_text()); vals.append(np.asarray(t[-1]['panels'])); convergence.append(t[-1]['stable_intervals']>=5 and t[-1]['update']>=320)
 err=float(np.max(abs(vals[0]-vals[1])/np.maximum(np.maximum(abs(vals[0]),abs(vals[1])),1e-4))) if len(vals)==2 else None
 result['standard'][kind]={'converged':convergence,'repeat_max_relative':err,'pass':bool(len(vals)==2 and all(convergence) and err<=.03)}
p=out/'pair_summary.json'; rows=json.loads(p.read_text()) if p.exists() else []
for v in ('baseline','constant','tint','light'):
 r=[x for x in rows if x['variant']==v]; result['pair'][v]={'count':len(r),'rgb_mae':float(np.mean([x['rgb_mae'] for x in r])) if r else None,'hdr_mae':float(np.mean([x['hdr_mae'] for x in r])) if r and all(x['hdr_mae'] is not None for x in r) else None,'max_cam_position_m':max((x['camera_position_error_m'] for x in r),default=None),'max_cam_rotation_deg':max((x['camera_rotation_error_deg'] for x in r),default=None)}
for variant in ('baseline','light'):
 p=out/f'live_{variant}'/'summary.json'; result['live'][variant]=json.loads(p.read_text()) if p.exists() else None
phys={}
for tag in ('hold','moving'):
 try:
  a=json.loads((out/'live_baseline'/f'{tag}.json').read_text())['frames']; b=json.loads((out/'live_light'/f'{tag}.json').read_text())['frames']; assert len(a)==len(b)==100
  phys[tag]=max(float(np.max(np.abs(np.asarray(x[k])-y[k]))) for x,y in zip(a,b) for k in ('qpos','qvel','ctrl','camera_pos','camera_rot'))
 except Exception: phys[tag]=None
result['cross_variant_physics_max_error']=phys
result['diagnostic_collection_pass']=bool(len(rows)==16 and all(x['hdr_mae'] is not None for x in rows) and all(x is not None and all(v['pass'] for v in x.values()) for x in result['live'].values()) and all(v is not None and v<=1e-10 for v in phys.values()))
result['reference_repeat_pass']=all(x['pass'] for x in result['standard'].values())
(out/'diagnostic_check.json').write_text(json.dumps(result,indent=2)); print(json.dumps(result,indent=2)); raise SystemExit(0 if result['diagnostic_collection_pass'] and result['reference_repeat_pass'] else 2)
