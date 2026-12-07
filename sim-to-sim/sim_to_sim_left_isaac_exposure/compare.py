import os,json
from pathlib import Path
import numpy as np
out=Path(os.environ['OUT']);ref=Path(os.environ['REF']); load=lambda p:json.loads(p.read_text())
prev=load(ref/'manifest.json');fresh=load(out/'fresh_capture.json'); assert len(prev)==len(fresh)==3
mj={(r['pose'],r['shutter_seconds']):r for r in load(ref/'response.json')['rows']}
rows=[]
def image(folder,name):
 a=np.load(folder/(name+'.npz'),allow_pickle=False)['data'];assert a.ndim==3 and a.shape[:2]==(720,1280) and a.shape[2]>=3
 a=a[:,:,:3].astype(np.float64);assert np.isfinite(a).all();return a
for p,x in zip(prev,fresh):
 name=p['task']+'_'+p['phase']; assert name==x['task']+'_'+x['phase'] and x['physics_ticks']==0
 for n in ('qpos','qvel'):assert np.allclose(x['state'][n],p['state'][n],atol=1e-5,rtol=0)
 for n,m in x['state']['matrices'].items():assert np.allclose(m,p['state']['matrices'][n],atol=1e-5,rtol=0),(name,n)
 for n,(pos,q) in x['state']['objects'].items():
  pp,qq=p['state']['objects'][n];assert np.linalg.norm(np.asarray(pos)-pp)<=1e-5 and abs(np.dot(q,qq))>=1-1e-5
 assert np.allclose(x['views']['left_Camera']['K'],p['views']['left_Camera']['K'],atol=1e-5,rtol=0)
 d=out/'fresh'/name;r=ref/'fresh'/name;settings=load(d/'exposure_settings.json');assert len(settings['cases'])==5
 oh=image(r,'HdrColor');ol=image(r,'LdrColor');nh=image(d,'native_HdrColor');nl=image(d,'native_LdrColor');bh=image(d,'base_HdrColor');bl=image(d,'base_LdrColor')
 native_mae=float(np.abs(nl-ol).mean()/255);base_mae=float(np.abs(bl-ol).mean()/255)
 rec=dict(pose=name,native_ldr_mae=native_mae,native_ldr_reference_pass=native_mae<=.02,explicit_base_ldr_mae=base_mae,explicit_base_ldr_reference_pass=base_mae<=.02,native_hdr_reference_mae=float(np.abs(nh-oh).mean()),native_settings=settings['native'],cases=[])
 for c in settings['cases']:
  n=c['case'];h=image(d,n+'_HdrColor');l=image(d,n+'_LdrColor');a=image(d,n+'_rgb_annotator');sec=c['requested_exposure_seconds'];m=mj.get((name,sec))
  rec['cases'].append(dict(case=n,settings_readback=c.get('requested_readback_match'),isaac_hdr_mean=float(h.mean()),isaac_hdr_ratio_to_base=float(h.mean()/max(bh.mean(),1e-12)),isaac_ldr_mean_ratio_to_base=float(l.mean()/max(bl.mean(),1e-12)),isaac_ldr_mae_to_base=float(np.abs(l-bl).mean()/255),rgb_annotator_mae_to_ldr=float(np.abs(a-l).mean()/255),hdr_last_repeat_mae=c['checkpoints'][-1]['HdrColor']['repeat_mae'],ldr_last_repeat_mae=c['checkpoints'][-1]['LdrColor']['repeat_mae'],mj_hdr_ratio_to_base=m['hdr_mean_ratio_to_baseline'] if m else None,mj_rgb_ratio_to_base=m['rgb_mean_ratio_to_baseline'] if m else None))
 rows.append(rec);(out/'isaac_exposure_comparison.json').write_text(json.dumps(dict(rows=rows,physical_hdr_equivalence=False,approved_for_physics_alignment=False,scope='diagnostic; no setting selection; native and explicit base reference gates separate'),indent=2,allow_nan=False))
 print(name,native_mae,base_mae,flush=True)
