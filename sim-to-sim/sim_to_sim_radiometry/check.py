import json,os,numpy as np
from pathlib import Path
from common import *
p=Path(os.environ['OUT']); a=json.loads((p/'aov_metrics.json').read_text()); report={}
for c in CASES:
 n=c['name']; x=np.load(p/f'mj_{n}.npz')['data'][:,:,:3]; rows=a[n]; panel=[]
 for pos in XS:
  u=round(WIDTH/2+FOCAL*pos/Z); v=HEIGHT//2; panel.append(x[v-12:v+13,u-12:u+13].mean(axis=(0,1)).tolist())
 report[n]={'mj_max':float(x.max()),'mj_finite':bool(np.isfinite(x).all()),'mj_panels':panel,'isaac_hdr_panels':[r['mean'][:3] for r in rows['HdrColor']['panels']],'aov_errors':{k:v['error'] for k,v in rows.items() if 'error' in v},'aov_finite_channels':{k:v.get('finite_by_channel') for k,v in rows.items()},'convergence':json.loads((p/(n+'_convergence.json')).read_text())}
def center(n,k): return float(np.mean(report[n][k][2]))
checks={'mj_over_one':any(r['mj_max']>1 for r in report.values()),'mj_all_finite':all(r['mj_finite'] for r in report.values()),'all_arrays_returned':all(not r['aov_errors'] for r in report.values()),'mj_dark':abs(center('dark','mj_panels'))<1e-4}
for k in ('mj_panels','isaac_hdr_panels'):
 b=center('key_a',k); checks[k+'_key_repeat_relative_range']=(max(center(n,k) for n in ('key_a','key_b','key_c','key_d'))-min(center(n,k) for n in ('key_a','key_b','key_c','key_d')))/max(abs(b),1e-12)
 for n in ('key_half','key_double','key_high','key_higher','key_exp_half','key_exp_double'): checks[k+'_'+n+'_ratio']=center(n,k)/max(abs(b),1e-12)
 for n in ('emission_half','emission_double'): checks[k+'_'+n+'_ratio']=center(n,k)/max(abs(center('emission',k)),1e-12)
(p/'radiometry_check.json').write_text(json.dumps({'checks':checks,'cases':report},indent=2)); print(json.dumps(checks,indent=2))
assert checks['mj_over_one'] and checks['mj_all_finite'] and checks['mj_dark'] and checks['all_arrays_returned'], 'diagnostic gate failed; see report'
