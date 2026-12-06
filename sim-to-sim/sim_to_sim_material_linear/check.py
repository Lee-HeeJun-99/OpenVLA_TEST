import json,os,numpy as np
from pathlib import Path
from common import *
p=Path(os.environ['OUT']); a=json.loads((p/'aov_metrics.json').read_text()); report={}
def panels(x):
 return np.array([x[HEIGHT//2-12:HEIGHT//2+13,round(WIDTH/2+FOCAL*pos/Z)-12:round(WIDTH/2+FOCAL*pos/Z)+13,:3].mean(dtype=np.float64) for pos in XS])
def read(n):
 x=np.load(p/f'mj_{n}.npz')['data']; assert x.shape==(HEIGHT,WIDTH,4) and np.isfinite(x).all(),n
 return panels(x)
for c in CASES:
 n=c['name']; trace=json.loads((p/(n+'_convergence.json')).read_text()); hdr=np.load(p/f'{n}_HdrColor.npz')['data']; assert np.isfinite(hdr).all(),n
 isa=panels(hdr); raw=read(n+'_raw'); variant='mult1' if c.get('emission') else 'encoded'; corrected=read(n+'_'+variant)
 # Check final saved HDR against last checkpoint too.
 drift=float(np.max(np.abs(isa-trace[-1]['panels'])/np.maximum(np.maximum(np.abs(isa),np.abs(trace[-1]['panels'])),1e-4)))
 converged=trace[-1]['stable_intervals']>=4 and trace[-1]['update']>=200 and drift<=.01
 row={'isaac_panels':isa.tolist(),'mj_raw':raw.tolist(),'mj_'+variant:corrected.tolist(),'isaac_converged':bool(converged),'final_drift':drift,'updates':trace[-1]['update'],'aov_errors':{k:v['error'] for k,v in a[n].items() if 'error' in v}}
 if converged and n!='dark':
  row['isaac_over_raw']=(isa/np.maximum(raw,1e-12)).tolist(); row['isaac_over_'+variant]=(isa/np.maximum(corrected,1e-12)).tolist()
  row['raw_mae']=float(np.mean(abs(isa-raw))); row['corrected_mae']=float(np.mean(abs(isa-corrected)))
 report[n]=row
checks={'all_isaac_converged':all(r['isaac_converged'] for r in report.values()),'dark':max(abs(v) for k in ('isaac_panels','mj_raw','mj_encoded') for v in report['dark'][k])<1e-4,'all_aovs_returned':all(not r['aov_errors'] for r in report.values()),'emission_multiplier_ratio':(np.array(report['emission_+0']['mj_mult1'])/np.maximum(report['emission_+0']['mj_raw'],1e-12)).tolist(),'emission_mult1_matches_nominal':bool(np.allclose(report['emission_+0']['mj_mult1'],LEVELS,rtol=.01,atol=1e-4))}
for k in ('isaac_panels','mj_raw','mj_encoded'):
 x=np.array(report['key'][k]); y=np.array(report['key_repeat'][k]); checks[k+'_repeat_max_relative']=float(np.max(abs(x-y)/np.maximum(abs(x),1e-8)))
(p/'material_linear_check.json').write_text(json.dumps({'checks':checks,'cases':report},indent=2)); print(json.dumps(checks,indent=2)); assert checks['dark'] and checks['all_aovs_returned'], 'basic capture gate failed'
