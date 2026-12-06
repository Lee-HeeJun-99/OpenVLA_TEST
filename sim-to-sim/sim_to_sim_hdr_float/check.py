import json,os
from pathlib import Path
import numpy as np
from common import *
p=Path(os.environ['OUT']); a=json.loads((p/'aov_metrics.json').read_text()); report={}
for name,rows in a.items():
 report[name]={'isaac_errors':{k:v['error'] for k,v in rows.items() if 'error' in v},'isaac_shapes':{k:v['shape'] for k,v in rows.items() if 'shape' in v}}
 f=p/f'mj_{name}.npz'
 if not f.exists(): continue
 x=np.load(f)['data'][:,:,:3]; panel=[]
 for pos in XS:
  u=round(WIDTH/2+FOCAL*pos/Z); v=HEIGHT//2; panel.append(x[v-12:v+13,u-12:u+13].mean(axis=(0,1)).tolist())
 report[name].update(mj_finite=bool(np.isfinite(x).all()),mj_max=float(np.nanmax(x)),mj_min=float(np.nanmin(x)),mj_panels=panel,isaac_hdr_panels=[r['mean'][:3] for r in rows.get('HdrColor',{}).get('panels',[])])
 def center(n): return float(np.mean(report[n]['mj_panels'][2]))
checks={}
if all(n in report and 'mj_panels' in report[n] for n in ('emission_linear','emission_aces','emission_linear_ev-1','emission_linear_ev+1','dark_linear')):
 b=center('emission_linear'); checks={'dark_near_zero':abs(center('dark_linear'))<1e-4,'positive_emission':b>0,'tone_invariance':abs(center('emission_aces')-b)/max(abs(b),1e-10)<.02,'half_exposure_ratio':center('emission_linear_ev-1')/max(b,1e-10),'double_exposure_ratio':center('emission_linear_ev+1')/max(b,1e-10)}
checks['over_one']=any(v.get('mj_max',0)>1 for v in report.values()); checks['all_isaac_aovs']=len(a)==16 and all(len(v)==10 and all('error' not in x and x.get('finite_fraction')==1 for x in v.values()) for v in a.values()); checks['all_mj_finite']=sum('mj_finite' in v for v in report.values())==15 and all(v.get('mj_finite',True) for v in report.values())
(p/'float_check.json').write_text(json.dumps({'checks':checks,'cases':report},indent=2)); print(json.dumps(checks,indent=2))
assert checks['all_isaac_aovs'] and checks['all_mj_finite'] and checks['over_one'] and checks.get('dark_near_zero') and checks.get('positive_emission') and checks.get('tone_invariance') and abs(checks.get('half_exposure_ratio',0)-.5)<.05 and abs(checks.get('double_exposure_ratio',0)-2)<.1, 'HDR candidate not validated; inspect float_check.json'
