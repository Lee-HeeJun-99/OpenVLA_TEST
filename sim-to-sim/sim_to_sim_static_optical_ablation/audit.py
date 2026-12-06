import sys, os, json, hashlib, subprocess, re
from pathlib import Path
import numpy as np
from PIL import Image
ref,out=map(Path,sys.argv[1:]); binary=os.environ['RENDER']
assert (ref/'exit_code.txt').read_text().strip()=='0'
manifest=json.loads((ref/'fresh_capture.json').read_text()); assert len(manifest)==9
th=json.loads((ref/'previous_prephysics_summary.json').read_text())['thresholds']
variants=[('both_on',1,1),('both_off',0,0),('exposure_only',1,0),('cg_only',0,1)]
rows=[]; lum=np.array([.2126,.7152,.0722]); sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
def render(xml,cam,dest,ex,cg,hdr):
 env=dict(os.environ,S2S_CAMERA_SOURCE_EXPOSURE=str(ex),S2S_CG_FIX=str(cg)); env.pop('S2S_FLOAT_TARGET',None)
 if hdr: env['S2S_FLOAT_TARGET']='1'
 log=Path(str(dest)+'.log')
 with log.open('w') as f: subprocess.run([binary,str(xml),str(dest),'--backend=filament','--camera='+cam,'--width=1280','--height=720','--key=home','--steps=0','--geomgroup=111000'],env=env,stdout=f,stderr=subprocess.STDOUT,check=True,timeout=180)
 s=log.read_text(errors='replace'); assert 'S2S_DITHER_EFFECTIVE=0 TAA=0' in s and 'missing required attributes' not in s
 assert re.search(r'S2S_CG .*use_new='+str(cg)+r'\b',s), 'CG effect not logged'
 camera=re.findall(r'S2S_CAMERA aperture=([^\s]+) shutter=([^\s]+) iso=([^\s]+)',s); assert camera
 if ex: assert all(np.allclose(list(map(float,c)),[5,.02,100]) for c in camera)
 assert dest.is_file()
 return camera
for e in manifest:
 assert e['physics_ticks']==0 and len(e['views'])==2
 name=e['task']+'_'+e['phase']; folder=ref/'fresh'/name; xml=folder/'state.xml'; before=sha(xml)
 for cam,v in e['views'].items():
  a=np.asarray(Image.open(ref/v['image']).convert('RGB')); assert hashlib.sha256(a.tobytes()).hexdigest()==v['sha256']; old=np.asarray(Image.open(folder/(cam+'_mj.png')).convert('RGB')); assert a.shape==old.shape==(720,1280,3)
  af=a.astype(np.float32)/255; al=float((af@lum).mean()); case=out/name/cam; case.mkdir(parents=True,exist_ok=True)
  rays=np.load(folder/(cam+'_depth_rays.npz')); xy=rays['pixels']; ids=rays['geom_id']; err=np.abs(rays['isaac_depth']-rays['mujoco_ray_depth']); mask=np.isfinite(err)&(err<=.002)&(ids>=0)
  for label,ex,cg in variants:
   dest=case/(label+'.png'); camera=render(xml,cam,dest,ex,cg,False); b=np.asarray(Image.open(dest).convert('RGB')); assert b.shape==a.shape
   if label=='both_on': assert np.array_equal(b,old),'Baseline RGB not reproduced; ablation blocked'
   bf=b.astype(np.float32)/255; bl=float((bf@lum).mean()); mae=float(np.abs(af-bf).mean()); rel=(bl-al)/max(al,1e-9)
   rec=dict(pose=name,camera=cam,variant=label,effective_camera=camera,rgb_mae=mae,relative_luma_error=rel,rgb_pass=mae<=th['diagnostic_rgb_mae'] and abs(rel)<=th['diagnostic_rgb_relative_luma'],image_sha256=sha(dest),depth_filtered_samples=int(mask.sum()),depth_filtered_rgb_mae=float(np.abs(af[xy[mask,1],xy[mask,0]]-bf[xy[mask,1],xy[mask,0]]).mean()) if mask.any() else None)
   raw=case/(label+'.raw'); rec['hdr_camera']=render(xml,cam,raw,ex,cg,True); h=np.fromfile(raw,np.float32); assert h.size==720*1280*4; h=h.reshape(720,1280,4); rgb=h[:,:,:3]; assert np.isfinite(rgb).all(); rec['mj_float']=dict(mean=float(rgb.mean()),min=float(rgb.min()),max=float(rgb.max()),quantiles=np.quantile(rgb,[.01,.5,.95,.99]).tolist(),fraction_above_1=float((rgb>1).mean()),fraction_below_0=float((rgb<0).mean())); raw.unlink()
   rows.append(rec); (out/'optical_rows.json').write_text(json.dumps(rows,indent=2,allow_nan=False)); print(name,cam,label,mae,flush=True)
 assert sha(xml)==before
assert len(rows)==72
summary={}
for label,_,_ in variants:
 r=[x for x in rows if x['variant']==label]; summary[label]=dict(n=len(r),rgb_mae_mean=float(np.mean([x['rgb_mae'] for x in r])),rgb_pass_count=sum(x['rgb_pass'] for x in r),float_mean=float(np.mean([x['mj_float']['mean'] for x in r])))
(out/'optical_summary.json').write_text(json.dumps(dict(variants=summary,approved_for_physics_alignment=False,scope='RGB versus archived Isaac fixed frames; MuJoCo float target statistics only, no matched Isaac HDR; depth-filtered grid not semantic mask; no offset or variant selected'),indent=2))
