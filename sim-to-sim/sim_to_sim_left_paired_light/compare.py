import os,json,subprocess,re,copy,hashlib
from pathlib import Path
import numpy as np
from PIL import Image
import xml.etree.ElementTree as ET
out=Path(os.environ['OUT']); poses=('red_pregrasp','yellow_pregrasp','blue_pregrasp'); cases=('base','direct_off','dome_off','base_repeat')
load=lambda p:json.loads(p.read_text())
old={x['task']+'_'+x['phase']:x for x in load(out/'archived_fresh_capture.json')}; fresh={x['task']+'_'+x['phase']:x for x in load(out/'fresh_capture.json')}
assert set(old)==set(fresh)==set(poses)
def arr(p):
 a=np.load(p)['data']; assert a.ndim==3 and a.shape[:2]==(720,1280) and a.shape[2]>=3; a=a[:,:,:3].astype(np.float32); assert np.isfinite(a).all(); return a
def rgb(p):return np.asarray(Image.open(p).convert('RGB'))
def mae(a,b):return float(np.abs(a.astype(np.float64)-b).mean())
def rel(a,b):return mae(a,b)/max(float(np.abs(b).mean()),1e-12)
def render(xml,dest,fl):
 env=dict(os.environ); env.pop('S2S_FLOAT_TARGET',None); env.pop('S2S_PERSIST_DIR',None);env.pop('S2S_SHUTTER_SECONDS',None)
 if fl:env['S2S_FLOAT_TARGET']='1'
 log=Path(str(dest)+'.log')
 with log.open('w') as f:subprocess.run([os.environ['RENDER'],str(xml),str(dest),'--backend=filament','--camera=left_Camera','--width=1280','--height=720','--key=home','--steps=0','--geomgroup=111000'],env=env,stdout=f,stderr=subprocess.STDOUT,check=True,timeout=180)
 s=log.read_text(errors='replace');assert 'S2S_CAMERA aperture=5 shutter=0.02 iso=100' in s and 'S2S_DITHER_EFFECTIVE=0 TAA=0' in s and 'missing required attributes' not in s
rows=[]
def save(): (out/'paired_light_summary.json').write_text(json.dumps(dict(rows=rows,diagnostic_only=True,physical_hdr_equivalence=False,approved_for_physics_alignment=False),indent=2,allow_nan=False))
for pose in poses:
 x,y=old[pose],fresh[pose]; assert x['physics_ticks']==y['physics_ticks']==0
 assert np.allclose(x['state']['qpos'],y['state']['qpos'],atol=1e-5,rtol=0)
 for n,v in x['state']['matrices'].items(): assert np.allclose(v,y['state']['matrices'][n],atol=1e-5,rtol=0),(pose,n)
 for n,v in x['state']['objects'].items():
  w=y['state']['objects'][n]; assert np.allclose(v[0],w[0],atol=1e-5,rtol=0) and abs(np.dot(v[1],w[1]))>=1-1e-5
 assert np.allclose(x['views']['left_Camera']['K'],y['views']['left_Camera']['K'],atol=1e-5,rtol=0)
 folder=out/'fresh'/pose; archive=out/'archived_fresh'/pose; xml=out/'reference'/'fresh'/pose/'state.xml'; initial=hashlib.sha256(xml.read_bytes()).hexdigest(); tree=ET.parse(xml)
 lights=tree.findall('.//light'); direct=[i for i,l in enumerate(lights) if l.get('directional')=='true']; dome=[i for i,l in enumerate(lights) if l.get('type')=='image']; assert len(lights)==2 and len(direct)==len(dome)==1
 di,ei=direct[0],dome[0]; assert all(float(l.get('intensity'))>0 for l in lights)
 si=load(folder/'light_sweep.json'); assert [r['case'] for r in si]==list(cases)
 ih={k:arr(folder/(k+'_HdrColor.npz')) for k in cases}; il={k:arr(folder/(k+'_LdrColor.npz')) for k in cases}; prior_i=arr(archive/'HdrColor.npz'); prior_l=arr(archive/'LdrColor.npz'); prior_m=arr(archive/'mj_hdr.npz'); prior_rgb=rgb(archive/'mj_rgb.png')
 # 2% HDR normalized pixel MAE and 0.02 LDR MAE are provisional diagnostic repeat gates, not optical equivalence.
 r=dict(pose=pose,isaac_ldr_archive_mae=mae(il['base'],prior_l)/255,isaac_hdr_archive_relative_mae=rel(ih['base'],prior_i),isaac_ldr_repeat_mae=mae(il['base_repeat'],il['base'])/255,isaac_hdr_repeat_relative_mae=rel(ih['base_repeat'],ih['base']),cases={}); rows.append(r);save()
 stable=True
 for q in si:
  tail=q['checkpoints'][-3:]; stable &= all(z['HdrColor']['repeat_mae']/max(abs(z['HdrColor']['mean']),1e-12)<=.02 and z['LdrColor']['repeat_mae']/255<=.01 for z in tail)
 r['isaac_stable']=bool(stable); r['isaac_reference_gate']=bool(stable and r['isaac_ldr_archive_mae']<=.02 and r['isaac_hdr_archive_relative_mae']<=.02 and r['isaac_ldr_repeat_mae']<=.02 and r['isaac_hdr_repeat_relative_mae']<=.02);save()
 mh={}; ml={}
 for k in cases:
  t=copy.deepcopy(tree); ls=t.findall('.//light'); idx=di if k=='direct_off' else ei if k=='dome_off' else None; destxml=xml
  if idx is not None:
   oldval=ls[idx].get('intensity');ls[idx].set('intensity','0'); destxml=folder/('mj_'+k+'.xml'); t.write(destxml,encoding='utf-8');ls[idx].set('intensity',oldval);assert ET.tostring(t.getroot())==ET.tostring(tree.getroot())
  png=folder/('mj_'+k+'.png'); raw=folder/('mj_'+k+'.raw'); render(destxml,png,False);render(destxml,raw,True)
  assert raw.stat().st_size==720*1280*4*4 and raw.open('rb').read(8)!=b'\x89PNG\r\n\x1a\n'
  h=np.fromfile(raw,np.float32).reshape(720,1280,4);assert np.isfinite(h).all();np.savez_compressed(raw.with_suffix('.npz'),data=h);raw.unlink();mh[k]=h[:,:,:3];ml[k]=rgb(png)
  if k in ('base','base_repeat'):assert np.array_equal(mh[k],prior_m) and np.array_equal(ml[k],prior_rgb),'MuJoCo baseline changed'
  r['cases'][k]=dict(isaac_hdr_mean=float(ih[k].mean()),mj_hdr_mean=float(mh[k].mean()),isaac_ldr_mean=float(il[k].mean()/255),mj_rgb_mean=float(ml[k].mean()/255),rgb_mae=mae(il[k],ml[k])/255,hdr_relative_mae=rel(mh[k],ih[k]));save()
 assert hashlib.sha256(xml.read_bytes()).hexdigest()==initial
 for label,h in [('isaac',ih),('mujoco',mh)]:
  b=h['base']; direct=b-h['direct_off'];dome=b-h['dome_off'];den=max(float(np.abs(b).mean()),1e-12)
  r[label+'_contributions']=dict(direct_removed_fraction=float(direct.mean()/den),dome_removed_fraction=float(dome.mean()/den),nonadditivity_relative_mae=float(np.abs(b-h['direct_off']-h['dome_off']).mean()/den),direct_negative_fraction=float((direct<0).mean()),dome_negative_fraction=float((dome<0).mean()))
 r['paired_interpretation_eligible']=r['isaac_reference_gate'];save();print(pose,r,flush=True)
assert len(rows)==3
