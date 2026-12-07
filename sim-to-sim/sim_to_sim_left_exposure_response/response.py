import os,json,subprocess,re
from pathlib import Path
import numpy as np
from PIL import Image
out=Path(os.environ['OUT']); rows=[]
poses=('red_pregrasp','yellow_pregrasp','blue_pregrasp')
def rgb(p):
 a=np.asarray(Image.open(p).convert('RGB')); assert a.shape==(720,1280,3); return a

def render(xml,dest,shutter,float_mode):
 env=dict(os.environ); env.pop('S2S_PERSIST_DIR',None); env.pop('S2S_FLOAT_TARGET',None); env['S2S_SHUTTER_SECONDS']=str(shutter)
 if float_mode: env['S2S_FLOAT_TARGET']='1'
 log=Path(str(dest)+'.log')
 with log.open('w') as f: subprocess.run([os.environ['RENDER'],str(xml),str(dest),'--backend=filament','--camera=left_Camera','--width=1280','--height=720','--key=home','--steps=0','--geomgroup=111000'],env=env,stdout=f,stderr=subprocess.STDOUT,check=True,timeout=180)
 s=log.read_text(errors='replace'); m=re.search(r'S2S_CAMERA aperture=([\d.]+) shutter=([\d.]+) iso=([\d.]+)',s); assert m and np.allclose([float(x) for x in m.groups()],[5,shutter,100],rtol=1e-6,atol=1e-8),str(log)
 assert 'S2S_DITHER_EFFECTIVE=0 TAA=0' in s and 'missing required attributes' not in s

def mae(a,b):return float(np.abs(a.astype(np.float64)-b).mean())
def load(p):return np.load(p)['data'][:,:,:3].astype(np.float32)
for pose in poses:
 folder=out/'fresh'/pose; xml=out/'reference'/'fresh'/pose/'state.xml'; ref=rgb(folder/'mj_rgb.png'); h0=load(folder/'mj_hdr.npz'); isaac=load(folder/'HdrColor.npz'); ldr=load(folder/'LdrColor.npz')
 for shutter in (.02,.01,.04):
  stem=folder/f'shutter_{shutter:.3f}'; png=Path(str(stem)+'.png'); raw=Path(str(stem)+'.raw'); render(xml,png,shutter,False); render(xml,raw,shutter,True)
  assert raw.stat().st_size==720*1280*4*4 and raw.open('rb').read(8)!=b'\x89PNG\r\n\x1a\n'
  h=np.fromfile(raw,np.float32).reshape(720,1280,4); assert np.isfinite(h).all(); np.savez_compressed(Path(str(stem)+'.npz'),data=h); raw.unlink(); h=h[:,:,:3]; b=rgb(png)
  r=dict(pose=pose,shutter_seconds=shutter,rgb_exact_baseline=bool(np.array_equal(b,ref)),hdr_exact_baseline=bool(np.array_equal(h,h0)),hdr_baseline_mae=mae(h,h0),hdr_mean=float(h.mean()),hdr_max=float(h.max()),hdr_above_one=float((h>1).mean()),hdr_mean_ratio_to_baseline=float(h.mean()/h0.mean()),rgb_mean=float(b.mean()/255),rgb_mean_ratio_to_baseline=float(b.mean()/ref.mean()),rgb_mae_to_baseline=mae(b,ref)/255,rgb_mae_to_isaac_ldr=mae(b,ldr)/255,hdr_mae_to_isaac_diagnostic=mae(h,isaac))
  rows.append(r); (out/'response.json').write_text(json.dumps(dict(rows=rows,physical_hdr_equivalence=False,approved_for_physics_alignment=False,scope='diagnostic shutter response; no parameter selection'),indent=2,allow_nan=False)); print(r,flush=True)
  if shutter==.02: assert r['rgb_exact_baseline'] and r['hdr_exact_baseline'],'baseline replay differs; stop response sweep'
assert len(rows)==9
