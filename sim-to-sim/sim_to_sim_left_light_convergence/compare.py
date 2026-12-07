import os,json
from pathlib import Path
import numpy as np
from PIL import Image
out=Path(os.environ['OUT']); load=lambda p:json.loads(p.read_text()); poses=('red_pregrasp','yellow_pregrasp','blue_pregrasp'); cases=('base','direct_off','dome_off','base_repeat','dome_off_repeat','direct_off_repeat','base_final')
old={x['task']+'_'+x['phase']:x for x in load(out/'prior_fresh_capture.json')}; new={x['task']+'_'+x['phase']:x for x in load(out/'fresh_capture.json')}
assert set(old)==set(new)==set(poses)
def arr(p):
 a=np.load(p)['data'][:,:,:3].astype(np.float32); assert a.shape==(720,1280,3) and np.isfinite(a).all(); return a
def mae(a,b): return float(np.abs(a-b).mean(dtype=np.float64))
def rel(a,b): return mae(a,b)/max(float(np.abs(b).mean(dtype=np.float64)),1e-12)
rows=[]
for pose in poses:
 x,y=old[pose],new[pose]; assert x['physics_ticks']==y['physics_ticks']==0
 assert np.allclose(x['state']['qpos'],y['state']['qpos'],atol=1e-5,rtol=0)
 for n,v in x['state']['matrices'].items(): assert np.allclose(v,y['state']['matrices'][n],atol=1e-5,rtol=0),(pose,n)
 for n,v in x['state']['objects'].items():
  w=y['state']['objects'][n]; assert np.allclose(v[0],w[0],atol=1e-5,rtol=0) and abs(np.dot(v[1],w[1]))>=1-1e-5
 assert np.allclose(x['views']['left_Camera']['K'],y['views']['left_Camera']['K'],atol=1e-5,rtol=0)
 f=out/'fresh'/pose; prior=out/'prior'/pose; sweep=load(f/'light_sweep.json'); assert [r['case'] for r in sweep]==list(cases)
 h={k:arr(f/(k+'_HdrColor.npz')) for k in cases}; l={k:arr(f/(k+'_LdrColor.npz'))/255 for k in cases}; m={k:arr(prior/('mj_'+k+'.npz')) for k in cases[:3]}
 repeats={k:dict(hdr_relative_mae=rel(h[k],h[b]),ldr_mae=mae(l[k],l[b])) for k,b in [('base_repeat','base'),('base_final','base'),('dome_off_repeat','dome_off'),('direct_off_repeat','direct_off')]}
 gate=all(r['converged'] for r in sweep) and all(v['hdr_relative_mae']<=.02 and v['ldr_mae']<=.02 for v in repeats.values())
 # Old archive drift retained separately; new converged diagnostic is not an exact recreation of short capture.
 rec=dict(pose=pose,convergence={r['case']:dict(converged=r['converged'],render_calls=r['checkpoints'][-1]['render_calls']) for r in sweep},repeats=repeats,repeat_gate=gate,archive_base_relative_mae=rel(h['base'],arr(prior/'base_HdrColor.npz')),cases={})
 for k in cases[:3]: rec['cases'][k]=dict(isaac_hdr_mean=float(h[k].mean(dtype=np.float64)),mj_hdr_mean=float(m[k].mean(dtype=np.float64)),hdr_relative_mae=rel(m[k],h[k]))
 for label,a in [('isaac',h),('mujoco',m)]:
  b=a['base']; den=float(np.abs(b).mean(dtype=np.float64)); rec[label+'_contributions']=dict(direct_removed_fraction=float((b-a['direct_off']).mean(dtype=np.float64)/den),dome_removed_fraction=float((b-a['dome_off']).mean(dtype=np.float64)/den),nonadditivity_relative_mae=rel(a['direct_off']+a['dome_off'],b))
 rows.append(rec); (out/'convergence_summary.json').write_text(json.dumps(dict(rows=rows,all_repeat_gates_pass=len(rows)==3 and all(r['repeat_gate'] for r in rows),physical_hdr_equivalence=False,approved_for_physics_alignment=False),indent=2,allow_nan=False)); print(rec,flush=True)
