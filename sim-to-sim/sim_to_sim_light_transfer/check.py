import json,os,numpy as np
from pathlib import Path
from common import *
p=Path(os.environ['OUT']); report={}
def panels(x):
 assert x.shape==(HEIGHT,WIDTH,4) and np.isfinite(x).all()
 return np.array([x[HEIGHT//2-12:HEIGHT//2+13,round(WIDTH/2+FOCAL*pos/Z)-12:round(WIDTH/2+FOCAL*pos/Z)+13,:3].mean(axis=(0,1),dtype=np.float64) for pos in XS])
def read(n): return panels(np.load(p/f'mj_{n}.npz')['data'])
for c in CASES:
 n=c['name']; trace=json.loads((p/(n+'_convergence.json')).read_text()); isa=panels(np.load(p/f'{n}_HdrColor.npz')['data']); base=read(n+'_encoded'); candidate=read(n+'_hypothesis')
 mean=isa.mean(axis=1); last=np.array(trace[-1]['panels']); drift=float(np.max(abs(mean-last)/np.maximum(np.maximum(abs(mean),abs(last)),1e-4)))
 converged=trace[-1]['stable_intervals']>=5 and trace[-1]['update']>=320 and drift<=.005
 row={'isaac':isa.tolist(),'encoded':base.tolist(),'hypothesis':candidate.tolist(),'converged':bool(converged),'final_drift':drift,'updates':trace[-1]['update']}
 if n!='dark' and converged:
  row['ratio']= (mean/np.maximum(base.mean(axis=1),1e-10)).tolist(); row['candidate_max_relative']=float(np.max(abs(isa-candidate)/np.maximum(abs(isa),1e-4)));row['candidate_mae']=float(np.mean(abs(isa-candidate))); row['encoded_mae']=float(np.mean(abs(isa-base)))
 report[n]=row
repeat={}
for k in ('key','dome'):
 a=np.array(report[k+'_ref']['isaac']); b=np.array(report[k+'_repeat']['isaac']); repeat[k]=float(np.max(abs(a-b)/np.maximum(abs(a),1e-4)))
dark=max(np.max(np.abs(report['dark'][k])) for k in ('isaac','encoded','hypothesis'))<1e-4
all_conv=all(r['converged'] for r in report.values()); errors=[r['candidate_max_relative'] for n,r in report.items() if n!='dark' and 'candidate_max_relative' in r]
checks={'dark':bool(dark),'all_converged':all_conv,'repeat_max_relative':repeat,'candidate_max_relative':max(errors) if errors else None,'holdout_gate':bool(dark and all_conv and max(repeat.values())<=.03 and len(errors)==len(CASES)-1 and max(errors)<=.10),'physical_unit_equivalence':False,'source_model_changed':False}
(p/'light_transfer_check.json').write_text(json.dumps({'coefficients_fixed_before_test':{'key':KEY_SCALE,'dome':DOME_SCALE},'checks':checks,'cases':report},indent=2)); print(json.dumps(checks,indent=2)); assert dark,'dark control failed'
